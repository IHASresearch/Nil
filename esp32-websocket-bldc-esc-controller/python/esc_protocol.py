"""ESC seri haberleşme protokolü, durum yönetimi ve donanımsız simülatör modülü."""

from __future__ import annotations

from dataclasses import dataclass
import queue
import threading
import time
from typing import Optional

PWM_NEUTRAL = 1500
PWM_MIN_BIDIR = 1000
PWM_MAX = 2000
RAMP_MIN_MS = 5
RAMP_MAX_MS = 100
DEFAULT_RAMP_MS = 15
BAUD_RATE = 115200


def pwm_sinirla(pwm: int, cift_yon: bool = False) -> int:
    """PWM değerini seçili moda göre güvenli aralığa sınırlar."""
    alt_limit = PWM_MIN_BIDIR if cift_yon else PWM_NEUTRAL
    return max(alt_limit, min(PWM_MAX, int(pwm)))


def pwm_yuzde_hesapla(pwm: int) -> int:
    """1000-2000 µs aralığını -%100 .. +%100 yüzdesine dönüştürür."""
    return int(round((int(pwm) - PWM_NEUTRAL) / 5.0))


def komut_olustur(komut: str, deger: Optional[int | str] = None) -> bytes:
    """Arduino seri protokolüne uygun satır sonlandırmalı komut üretir."""
    temiz = komut.strip().upper()
    if deger is None:
        return f"{temiz}\n".encode("utf-8")
    return f"{temiz}:{deger}\n".encode("utf-8")


@dataclass
class TelemetriMesaji:
    """Arduino'dan gelen tek satırlık yanıtın ayrıştırılmış temsili."""

    ham: str
    tip: str  # "DURUM", "PWM", "STAT", "HATA", "BILINMEYEN"
    deger: str
    pwm: Optional[int] = None
    detay: Optional[dict[str, str]] = None


def satiri_ayristir(satir: str) -> TelemetriMesaji:
    """Arduino'dan okunan tek bir satırı yapılandırılmış TelemetriMesaji'na çevirir."""
    temiz = satir.strip()
    if temiz.startswith("PWM:"):
        parca = temiz[4:].strip()
        try:
            pwm_deger = int(parca)
            return TelemetriMesaji(ham=temiz, tip="PWM", deger=parca, pwm=pwm_deger)
        except ValueError:
            return TelemetriMesaji(ham=temiz, tip="HATA", deger=f"GECERSIZ_PWM_VERISI:{parca}")

    if temiz.startswith("DURUM:"):
        return TelemetriMesaji(ham=temiz, tip="DURUM", deger=temiz[6:].strip())

    if temiz.startswith("HATA:"):
        return TelemetriMesaji(ham=temiz, tip="HATA", deger=temiz[5:].strip())

    if temiz.startswith("STAT:"):
        govde = temiz[5:].strip()
        detay: dict[str, str] = {}
        for cift in govde.split(","):
            if "=" in cift:
                anahtar, val = cift.split("=", 1)
                detay[anahtar.strip()] = val.strip()
        cur_pwm = int(detay["CUR"]) if "CUR" in detay and detay["CUR"].isdigit() else None
        return TelemetriMesaji(ham=temiz, tip="STAT", deger=govde, pwm=cur_pwm, detay=detay)

    return TelemetriMesaji(ham=temiz, tip="BILINMEYEN", deger=temiz)


class SanalArduinoESC:
    """Donanım bağlı değilken arayüzü ve protokolü test etmek için sanal seri port."""

    def __init__(self) -> None:
        self.is_open = True
        self.armed = False
        self.cift_yon = False
        self.mevcut_pwm = PWM_NEUTRAL
        self.hedef_pwm = PWM_NEUTRAL
        self.rampa_ms = DEFAULT_RAMP_MS
        self._rx_kuyruk: queue.Queue[bytes] = queue.Queue()
        self._kilit = threading.Lock()
        self._durdur = threading.Event()
        self._rx_kuyruk.put(b"DURUM:READY\n")
        self._thread = threading.Thread(target=self._rampa_dongusu, daemon=True)
        self._thread.start()

    @property
    def in_waiting(self) -> int:
        return self._rx_kuyruk.qsize()

    def _yanit_ekle(self, metin: str) -> None:
        self._rx_kuyruk.put(f"{metin}\n".encode("utf-8"))

    def write(self, veri: bytes) -> int:
        metin = veri.decode("utf-8", errors="ignore")
        for satir in metin.splitlines():
            self._komut_isle(satir.strip())
        return len(veri)

    def _komut_isle(self, komut: str) -> None:
        if not komut:
            return
        with self._kilit:
            if komut == "ARM":
                self.mevcut_pwm = PWM_NEUTRAL
                self.hedef_pwm = PWM_NEUTRAL
                self.armed = True
                self._yanit_ekle("DURUM:ARM_OK")
                self._yanit_ekle(f"PWM:{self.mevcut_pwm}")
            elif komut == "DISARM":
                self.mevcut_pwm = PWM_NEUTRAL
                self.hedef_pwm = PWM_NEUTRAL
                self.armed = False
                self._yanit_ekle("DURUM:DISARMED")
                self._yanit_ekle(f"PWM:{self.mevcut_pwm}")
            elif komut == "STOP":
                self.mevcut_pwm = PWM_NEUTRAL
                self.hedef_pwm = PWM_NEUTRAL
                self._yanit_ekle("DURUM:STOPPED")
                self._yanit_ekle(f"PWM:{self.mevcut_pwm}")
            elif komut == "PING":
                self._yanit_ekle("DURUM:PONG")
            elif komut == "STATUS":
                mod = "BIDIR" if self.cift_yon else "UNI"
                arm_bit = 1 if self.armed else 0
                self._yanit_ekle(
                    f"STAT:ARM={arm_bit},CUR={self.mevcut_pwm},TGT={self.hedef_pwm},RAMP={self.rampa_ms},MODE={mod}"
                )
            elif komut in ("WD:ON", "WD:OFF"):
                self._yanit_ekle(f"DURUM:{komut.replace(':', '_')}")
            elif komut.startswith("MODE:"):
                mod = komut[5:].strip()
                if self.mevcut_pwm != PWM_NEUTRAL or self.hedef_pwm != PWM_NEUTRAL:
                    self._yanit_ekle("HATA:MOD_DEGISIMI_ICIN_MOTOR_DURMALI")
                elif mod == "BIDIR":
                    self.cift_yon = True
                    self._yanit_ekle("DURUM:MODE_BIDIR")
                elif mod == "UNI":
                    self.cift_yon = False
                    self._yanit_ekle("DURUM:MODE_UNI")
                else:
                    self._yanit_ekle("HATA:GECERSIZ_MOD")
            elif komut.startswith("RAMP:"):
                try:
                    yeni = int(komut[5:].strip())
                except ValueError:
                    self._yanit_ekle("HATA:GECERSIZ_RAMPA")
                    return
                if RAMP_MIN_MS <= yeni <= RAMP_MAX_MS:
                    self.rampa_ms = yeni
                    self._yanit_ekle(f"DURUM:RAMP_OK:{yeni}")
                else:
                    self._yanit_ekle("HATA:GECERSIZ_RAMPA")
            elif komut.startswith("SPD:"):
                if not self.armed:
                    self._yanit_ekle("HATA:ARM_GEREKLI")
                    return
                deger = komut[4:].strip()
                if not deger.isdigit():
                    self._yanit_ekle("HATA:GECERSIZ_PWM")
                    return
                self.hedef_pwm = pwm_sinirla(int(deger), cift_yon=self.cift_yon)
            else:
                self._yanit_ekle("HATA:BILINMEYEN_KOMUT")

    def _rampa_dongusu(self) -> None:
        while not self._durdur.is_set():
            bekleme = DEFAULT_RAMP_MS / 1000.0
            with self._kilit:
                bekleme = max(0.005, self.rampa_ms / 1000.0)
                if self.armed and self.mevcut_pwm != self.hedef_pwm:
                    if self.mevcut_pwm < self.hedef_pwm:
                        self.mevcut_pwm = min(self.hedef_pwm, self.mevcut_pwm + 2)
                    else:
                        self.mevcut_pwm = max(self.hedef_pwm, self.mevcut_pwm - 2)
                    self._yanit_ekle(f"PWM:{self.mevcut_pwm}")
            time.sleep(bekleme)

    def readline(self) -> bytes:
        try:
            return self._rx_kuyruk.get(timeout=0.05)
        except queue.Empty:
            return b""

    def close(self) -> None:
        self._durdur.set()
        self.is_open = False
