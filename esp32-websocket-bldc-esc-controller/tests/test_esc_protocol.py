"""ESC seri haberleşme protokolü ve sanal ESC simülatörü birim testleri."""

from __future__ import annotations

from pathlib import Path
import sys
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))

from esc_protocol import (  # noqa: E402
    PWM_NEUTRAL,
    SanalArduinoESC,
    komut_olustur,
    pwm_sinirla,
    pwm_yuzde_hesapla,
    satiri_ayristir,
)


def _tum_satirlari_oku(sim: SanalArduinoESC) -> list[str]:
    satirlar: list[str] = []
    while True:
        ham = sim.readline()
        if not ham:
            break
        satirlar.append(ham.decode("utf-8").strip())
    return satirlar


class TestEscProtokol(unittest.TestCase):
    def test_pwm_sinirla_tek_ve_cift_yon(self) -> None:
        self.assertEqual(pwm_sinirla(1200, cift_yon=False), 1500)
        self.assertEqual(pwm_sinirla(2500, cift_yon=False), 2000)
        self.assertEqual(pwm_sinirla(1200, cift_yon=True), 1200)
        self.assertEqual(pwm_sinirla(800, cift_yon=True), 1000)

    def test_pwm_yuzde_hesapla(self) -> None:
        self.assertEqual(pwm_yuzde_hesapla(1500), 0)
        self.assertEqual(pwm_yuzde_hesapla(2000), 100)
        self.assertEqual(pwm_yuzde_hesapla(1000), -100)
        self.assertEqual(pwm_yuzde_hesapla(1750), 50)

    def test_komut_olustur(self) -> None:
        self.assertEqual(komut_olustur("arm"), b"ARM\n")
        self.assertEqual(komut_olustur("spd", 1640), b"SPD:1640\n")
        self.assertEqual(komut_olustur("mode", "BIDIR"), b"MODE:BIDIR\n")

    def test_satiri_ayristir(self) -> None:
        m_pwm = satiri_ayristir("PWM:1620\r\n")
        self.assertEqual(m_pwm.tip, "PWM")
        self.assertEqual(m_pwm.pwm, 1620)

        m_durum = satiri_ayristir("DURUM:ARM_OK")
        self.assertEqual(m_durum.tip, "DURUM")
        self.assertEqual(m_durum.deger, "ARM_OK")

        m_hata = satiri_ayristir("HATA:ARM_GEREKLI")
        self.assertEqual(m_hata.tip, "HATA")
        self.assertEqual(m_hata.deger, "ARM_GEREKLI")

        m_stat = satiri_ayristir("STAT:ARM=1,CUR=1580,TGT=1600,RAMP=15,MODE=UNI")
        self.assertEqual(m_stat.tip, "STAT")
        self.assertEqual(m_stat.pwm, 1580)
        assert m_stat.detay is not None
        self.assertEqual(m_stat.detay["MODE"], "UNI")

    def test_sanal_arduino_yasam_dongusu(self) -> None:
        sim = SanalArduinoESC()
        try:
            baslangic = _tum_satirlari_oku(sim)
            self.assertIn("DURUM:READY", baslangic)

            # ARM olmadan hız komutu reddedilmeli
            sim.write(komut_olustur("SPD", 1600))
            self.assertIn("HATA:ARM_GEREKLI", _tum_satirlari_oku(sim))

            # ARM ve hızlanma testi
            sim.write(komut_olustur("RAMP", 5))
            sim.write(komut_olustur("ARM"))
            yanitlar = _tum_satirlari_oku(sim)
            self.assertIn("DURUM:ARM_OK", yanitlar)

            sim.write(komut_olustur("SPD", 1510))
            time.sleep(0.08)
            rampa_yanitlari = _tum_satirlari_oku(sim)
            self.assertIn("PWM:1510", rampa_yanitlari)
            self.assertEqual(sim.mevcut_pwm, 1510)

            # Hareket halindeyken mod değişimi engellenmeli
            sim.write(komut_olustur("MODE", "BIDIR"))
            self.assertIn("HATA:MOD_DEGISIMI_ICIN_MOTOR_DURMALI", _tum_satirlari_oku(sim))

            # Acil durdurma ve çift yön testi
            sim.write(komut_olustur("STOP"))
            stop_yanitlari = _tum_satirlari_oku(sim)
            self.assertIn("DURUM:STOPPED", stop_yanitlari)
            self.assertEqual(sim.mevcut_pwm, PWM_NEUTRAL)

            sim.write(komut_olustur("MODE", "BIDIR"))
            self.assertIn("DURUM:MODE_BIDIR", _tum_satirlari_oku(sim))

            sim.write(komut_olustur("SPD", 1490))
            time.sleep(0.08)
            geri_yanitlar = _tum_satirlari_oku(sim)
            self.assertIn("PWM:1490", geri_yanitlar)

            # DISARM testi
            sim.write(komut_olustur("DISARM"))
            disarm_yanitlar = _tum_satirlari_oku(sim)
            self.assertIn("DURUM:DISARMED", disarm_yanitlar)
            self.assertFalse(sim.armed)
            self.assertEqual(sim.mevcut_pwm, PWM_NEUTRAL)
        finally:
            sim.close()


if __name__ == "__main__":
    unittest.main()
