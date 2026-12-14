"""ESC Motor Kontrol Paneli - Tkinter Masaüstü Arayüzü."""

from __future__ import annotations

import queue
import threading
import time
import tkinter as tk
from tkinter import messagebox, scrolledtext, ttk
from typing import Any, Optional

try:
    import serial
    import serial.tools.list_ports

    PYSERIAL_MEVCUT = True
except ImportError:
    serial = None  # type: ignore[assignment]
    PYSERIAL_MEVCUT = False

from esc_protocol import (
    BAUD_RATE,
    DEFAULT_RAMP_MS,
    PWM_MAX,
    PWM_MIN_BIDIR,
    PWM_NEUTRAL,
    SanalArduinoESC,
    TelemetriMesaji,
    komut_olustur,
    pwm_sinirla,
    pwm_yuzde_hesapla,
    satiri_ayristir,
)

SIMULATOR_PORT_ETIKETI = "SIMULATOR (Sanal ESC)"


class MotorArayuz:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("ESC Motor Kontrol Paneli (Arduino Uno + 80A Bidirectional ESC)")
        self.root.geometry("500x610")
        self.root.resizable(False, False)
        self.root.protocol("WM_DELETE_WINDOW", self.guvenli_kapat)

        self.ser: Optional[Any] = None
        self.bagli = False
        self.armed = False
        self.cift_yon = tk.BooleanVar(value=False)
        self.rampa_ms = tk.IntVar(value=DEFAULT_RAMP_MS)
        self.mevcut_pwm = PWM_NEUTRAL
        self.hedef_pwm = PWM_NEUTRAL

        self._telemetri_kuyruk: queue.Queue[TelemetriMesaji] = queue.Queue()
        self._okuma_aktif = threading.Event()
        self._okuma_thread: Optional[threading.Thread] = None

        self._arayuz_olustur()
        self._kisayollari_bagla()
        self._telemetri_guncelle()
        self._watchdog_dongusu()

    def _arayuz_olustur(self) -> None:
        # 1. Bağlantı Bölümü
        frame_baglanti = tk.LabelFrame(self.root, text="1. Arduino Bağlantısı", padx=10, pady=8)
        frame_baglanti.pack(fill="x", padx=14, pady=6)

        self.port_combo = ttk.Combobox(
            frame_baglanti, values=self.portlari_bul(), width=24, state="readonly"
        )
        if self.port_combo["values"]:
            self.port_combo.current(0)
        self.port_combo.pack(side="left", padx=4)

        self.btn_yenile = tk.Button(frame_baglanti, text="Yenile", command=self.port_yenile)
        self.btn_yenile.pack(side="left", padx=4)

        self.btn_baglan = tk.Button(
            frame_baglanti,
            text="Bağlan",
            bg="#2196F3",
            fg="white",
            width=14,
            command=self.baglanti_degistir,
        )
        self.btn_baglan.pack(side="right", padx=4)

        # 2. Güvenli Başlatma (ARM / DISARM) ve Mod Seçimi
        frame_arm = tk.LabelFrame(self.root, text="2. Güvenli Başlatma & Mod", padx=10, pady=8)
        frame_arm.pack(fill="x", padx=14, pady=6)

        ust_arm = tk.Frame(frame_arm)
        ust_arm.pack(fill="x", pady=(0, 6))

        self.chk_cift_yon = tk.Checkbutton(
            ust_arm,
            text="Çift Yönlü Mod (1000–2000 µs | İleri / Geri)",
            variable=self.cift_yon,
            state="disabled",
            command=self.mod_degistir,
        )
        self.chk_cift_yon.pack(side="left")

        rampa_frame = tk.Frame(ust_arm)
        rampa_frame.pack(side="right")
        tk.Label(rampa_frame, text="Rampa (ms):").pack(side="left")
        self.spin_rampa = tk.Spinbox(
            rampa_frame,
            from_=5,
            to=100,
            increment=5,
            width=5,
            textvariable=self.rampa_ms,
            state="disabled",
            command=self.rampa_guncelle,
        )
        self.spin_rampa.pack(side="left", padx=3)
        self.spin_rampa.bind("<Return>", lambda _e: self.rampa_guncelle())

        alt_arm = tk.Frame(frame_arm)
        alt_arm.pack(fill="x")

        self.btn_arm = tk.Button(
            alt_arm,
            text="MOTORU ARM ET (1500 µs)",
            bg="#FF9800",
            fg="white",
            font=("Arial", 10, "bold"),
            state="disabled",
            command=self.arm_et,
        )
        self.btn_arm.pack(side="left", fill="x", expand=True, padx=(0, 4))

        self.btn_disarm = tk.Button(
            alt_arm,
            text="DISARM (Kilit)",
            bg="#607D8B",
            fg="white",
            font=("Arial", 10, "bold"),
            width=14,
            state="disabled",
            command=self.disarm_et,
        )
        self.btn_disarm.pack(side="right", padx=(4, 0))

        # 3. Hızlanma / Yavaşlama Kontrolü ve Canlı Telemetri
        frame_hiz = tk.LabelFrame(
            self.root, text="3. Hız Kontrolü & Canlı Telemetri", padx=10, pady=8
        )
        frame_hiz.pack(fill="x", padx=14, pady=6)

        self.lbl_hedef = tk.Label(
            frame_hiz, text="Hedef PWM: 1500 µs (%0)", font=("Arial", 11, "bold")
        )
        self.lbl_hedef.pack()

        self.lbl_gercek = tk.Label(
            frame_hiz,
            text="Anlık (ESC) PWM: 1500 µs (%0)",
            font=("Arial", 10),
            fg="#1565C0",
        )
        self.lbl_gercek.pack(pady=(2, 4))

        self.progress_pwm = ttk.Progressbar(
            frame_hiz, orient="horizontal", length=430, mode="determinate", maximum=100
        )
        self.progress_pwm.pack(pady=2)

        self.slider = tk.Scale(
            frame_hiz,
            from_=PWM_NEUTRAL,
            to=PWM_MAX,
            orient="horizontal",
            length=430,
            state="disabled",
            command=self.slider_degisti,
        )
        self.slider.set(PWM_NEUTRAL)
        self.slider.pack(pady=4)

        btn_frame = tk.Frame(frame_hiz)
        btn_frame.pack(pady=4)

        self.btn_yavasla = tk.Button(
            btn_frame,
            text="◀ Yavaşla (-20 µs)",
            width=16,
            state="disabled",
            command=lambda: self.hiz_adim(-20),
        )
        self.btn_yavasla.pack(side="left", padx=6)

        self.btn_notr = tk.Button(
            btn_frame,
            text="Nötr (1500 µs)",
            width=13,
            state="disabled",
            command=lambda: self.slider.set(PWM_NEUTRAL),
        )
        self.btn_notr.pack(side="left", padx=6)

        self.btn_hizlan = tk.Button(
            btn_frame,
            text="Hızlan (+20 µs) ▶",
            width=16,
            state="disabled",
            command=lambda: self.hiz_adim(20),
        )
        self.btn_hizlan.pack(side="left", padx=6)

        # 4. Acil Durdurma
        self.btn_stop = tk.Button(
            self.root,
            text="ACİL DURDUR (1500 µs)  [SPACE / ESC]",
            bg="#D32F2F",
            fg="white",
            font=("Arial", 11, "bold"),
            height=2,
            state="disabled",
            command=self.acil_durdur,
        )
        self.btn_stop.pack(fill="x", padx=14, pady=6)

        # 5. Durum ve Telemetri Günlüğü
        frame_log = tk.LabelFrame(self.root, text="4. Seri Port & Durum Günlüğü", padx=8, pady=6)
        frame_log.pack(fill="both", expand=True, padx=14, pady=(2, 10))

        self.txt_log = scrolledtext.ScrolledText(
            frame_log, height=7, font=("Consolas", 9), state="disabled"
        )
        self.txt_log.pack(fill="both", expand=True)

    def _kisayollari_bagla(self) -> None:
        self.root.bind("<space>", lambda _e: self.acil_durdur())
        self.root.bind("<Escape>", lambda _e: self.acil_durdur())
        self.root.bind("<Up>", lambda _e: self.hiz_adim(10) if self.armed else None)
        self.root.bind("<Down>", lambda _e: self.hiz_adim(-10) if self.armed else None)

    def log_yaz(self, mesaj: str) -> None:
        zaman = time.strftime("%H:%M:%S")
        self.txt_log.config(state="normal")
        self.txt_log.insert("end", f"[{zaman}] {mesaj}\n")
        self.txt_log.see("end")
        self.txt_log.config(state="disabled")

    def portlari_bul(self) -> list[str]:
        portlar: list[str] = []
        if PYSERIAL_MEVCUT and serial is not None:
            portlar = [port.device for port in serial.tools.list_ports.comports()]
        portlar.append(SIMULATOR_PORT_ETIKETI)
        return portlar

    def port_yenile(self) -> None:
        mevcut = self.port_combo.get()
        portlar = self.portlari_bul()
        self.port_combo["values"] = portlar
        if mevcut in portlar:
            self.port_combo.set(mevcut)
        elif portlar:
            self.port_combo.current(0)

    def _komut_gonder(self, komut: str, deger: Optional[int | str] = None) -> bool:
        if not self.bagli or self.ser is None:
            return False
        try:
            veri = komut_olustur(komut, deger)
            self.ser.write(veri)
            return True
        except Exception as exc:
            self.log_yaz(f"Gönderim hatası ({komut}): {exc}")
            self.baglantiyi_kes(sessiz=True)
            messagebox.showerror("İletişim Hatası", f"Seri port bağlantısı koptu:\n{exc}")
            return False

    def baglanti_degistir(self) -> None:
        if self.bagli:
            self.baglantiyi_kes()
        else:
            self.baglan()

    def baglan(self) -> None:
        secim = self.port_combo.get()
        if not secim:
            messagebox.showwarning("Uyarı", "Lütfen bir COM portu seçin.")
            return

        try:
            if secim == SIMULATOR_PORT_ETIKETI:
                self.ser = SanalArduinoESC()
                self.log_yaz("Sanal Arduino ESC simülatörüne bağlanıldı.")
            else:
                if not PYSERIAL_MEVCUT or serial is None:
                    messagebox.showerror(
                        "Eksik Bağımlılık",
                        "Gerçek COM port bağlantısı için 'pyserial' kurulu olmalıdır.\n"
                        "Kurulum: pip install -r requirements.txt",
                    )
                    return
                self.ser = serial.Serial(secim, BAUD_RATE, timeout=0.1)
                self.log_yaz(f"{secim} portuna bağlanıldı ({BAUD_RATE} baud). Arduino başlatılıyor...")
        except Exception as exc:
            messagebox.showerror("Bağlantı Hatası", str(exc))
            return

        self.bagli = True
        self.port_combo.config(state="disabled")
        self.btn_yenile.config(state="disabled")
        self.btn_baglan.config(text="Bağlantıyı Kes", bg="#607D8B")
        self.btn_arm.config(state="normal")
        self.chk_cift_yon.config(state="normal")
        self.spin_rampa.config(state="normal")

        self._okuma_aktif.set()
        self._okuma_thread = threading.Thread(target=self._seri_okuma_dongusu, daemon=True)
        self._okuma_thread.start()

    def baglantiyi_kes(self, sessiz: bool = False) -> None:
        if self.bagli and self.ser is not None:
            try:
                if self.armed:
                    self.ser.write(komut_olustur("DISARM"))
                    time.sleep(0.05)
            except Exception:
                pass

        self._okuma_aktif.clear()
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None

        self.bagli = False
        self.armed = False
        self.mevcut_pwm = PWM_NEUTRAL
        self.hedef_pwm = PWM_NEUTRAL

        self.port_combo.config(state="readonly")
        self.btn_yenile.config(state="normal")
        self.btn_baglan.config(text="Bağlan", bg="#2196F3")
        self.btn_arm.config(text="MOTORU ARM ET (1500 µs)", bg="#FF9800", state="disabled")
        self.btn_disarm.config(state="disabled")
        self.chk_cift_yon.config(state="disabled")
        self.spin_rampa.config(state="disabled")
        self._kontrol_bilesenlerini_ayarla(aktif=False)
        self._etiketleri_guncelle()

        if not sessiz:
            self.log_yaz("Bağlantı güvenli şekilde kapatıldı.")

    def _kontrol_bilesenlerini_ayarla(self, aktif: bool) -> None:
        durum = "normal" if aktif else "disabled"
        self.slider.config(state="normal")
        self.slider.set(PWM_NEUTRAL)
        self.slider.config(state=durum)
        self.btn_hizlan.config(state=durum)
        self.btn_yavasla.config(state=durum)
        self.btn_notr.config(state=durum)
        self.btn_stop.config(state=durum)

    def mod_degistir(self) -> None:
        if self.mevcut_pwm != PWM_NEUTRAL or self.hedef_pwm != PWM_NEUTRAL:
            self.cift_yon.set(not self.cift_yon.get())
            messagebox.showwarning(
                "Güvenlik Kilidi",
                "Yön modunu değiştirmeden önce motoru 1500 µs (Nötr/Dur) konumuna getirin.",
            )
            return

        mod = "BIDIR" if self.cift_yon.get() else "UNI"
        if self._komut_gonder("MODE", mod):
            alt_limit = PWM_MIN_BIDIR if self.cift_yon.get() else PWM_NEUTRAL
            mevcut_durum = str(self.slider.cget("state"))
            self.slider.config(state="normal", from_=alt_limit, to=PWM_MAX)
            self.slider.set(PWM_NEUTRAL)
            self.slider.config(state=mevcut_durum)
            self.log_yaz(
                f"Mod değiştirildi: {'Çift Yönlü (1000-2000 µs)' if self.cift_yon.get() else 'Tek Yönlü (1500-2000 µs)'}"
            )

    def rampa_guncelle(self) -> None:
        try:
            deger = max(5, min(100, int(self.rampa_ms.get())))
        except (tk.TclError, ValueError):
            deger = DEFAULT_RAMP_MS
        self.rampa_ms.set(deger)
        if self._komut_gonder("RAMP", deger):
            self.log_yaz(f"Rampa gecikmesi {deger} ms olarak ayarlandı.")

    def arm_et(self) -> None:
        if self._komut_gonder("ARM"):
            self.armed = True
            self.hedef_pwm = PWM_NEUTRAL
            self.btn_arm.config(text="ARM EDİLDİ (HAZIR)", bg="#4CAF50", state="disabled")
            self.btn_disarm.config(state="normal")
            self._kontrol_bilesenlerini_ayarla(aktif=True)
            self.rampa_guncelle()

    def disarm_et(self) -> None:
        if self._komut_gonder("DISARM"):
            self.armed = False
            self.hedef_pwm = PWM_NEUTRAL
            self.btn_arm.config(text="MOTORU ARM ET (1500 µs)", bg="#FF9800", state="normal")
            self.btn_disarm.config(state="disabled")
            self._kontrol_bilesenlerini_ayarla(aktif=False)
            self._etiketleri_guncelle()

    def slider_degisti(self, val: str) -> None:
        if not self.armed or not self.bagli:
            return
        pwm = pwm_sinirla(int(float(val)), cift_yon=self.cift_yon.get())
        self.hedef_pwm = pwm
        self._etiketleri_guncelle()
        self._komut_gonder("SPD", pwm)

    def hiz_adim(self, fark: int) -> None:
        if not self.armed:
            return
        yeni = pwm_sinirla(self.slider.get() + fark, cift_yon=self.cift_yon.get())
        self.slider.set(yeni)

    def acil_durdur(self) -> None:
        if not self.bagli:
            return
        self._komut_gonder("STOP")
        self.hedef_pwm = PWM_NEUTRAL
        if self.armed:
            self.slider.set(PWM_NEUTRAL)
        self.lbl_hedef.config(text="Hedef PWM: 1500 µs (%0) — ACİL DURDURULDU")

    def _etiketleri_guncelle(self) -> None:
        hedef_yuzde = pwm_yuzde_hesapla(self.hedef_pwm)
        gercek_yuzde = pwm_yuzde_hesapla(self.mevcut_pwm)
        self.lbl_hedef.config(text=f"Hedef PWM: {self.hedef_pwm} µs (%{hedef_yuzde:+d})" if self.cift_yon.get() else f"Hedef PWM: {self.hedef_pwm} µs (%{hedef_yuzde})")
        self.lbl_gercek.config(text=f"Anlık (ESC) PWM: {self.mevcut_pwm} µs (%{gercek_yuzde:+d})" if self.cift_yon.get() else f"Anlık (ESC) PWM: {self.mevcut_pwm} µs (%{gercek_yuzde})")
        self.progress_pwm["value"] = abs(gercek_yuzde)

    def _seri_okuma_dongusu(self) -> None:
        while self._okuma_aktif.is_set() and self.ser is not None:
            try:
                ham_satir = self.ser.readline()
                if ham_satir:
                    satir = ham_satir.decode("utf-8", errors="ignore").strip()
                    if satir:
                        self._telemetri_kuyruk.put(satiri_ayristir(satir))
            except Exception:
                if self._okuma_aktif.is_set():
                    self._telemetri_kuyruk.put(
                        TelemetriMesaji(ham="HATA:PORT_KOPTU", tip="HATA", deger="PORT_KOPTU")
                    )
                break

    def _telemetri_guncelle(self) -> None:
        try:
            while True:
                mesaj = self._telemetri_kuyruk.get_nowait()
                self._telemetri_isle(mesaj)
        except queue.Empty:
            pass
        self.root.after(40, self._telemetri_guncelle)

    def _telemetri_isle(self, mesaj: TelemetriMesaji) -> None:
        if mesaj.tip == "PWM" and mesaj.pwm is not None:
            self.mevcut_pwm = mesaj.pwm
            self._etiketleri_guncelle()
        elif mesaj.tip == "DURUM":
            if mesaj.deger != "PONG":
                self.log_yaz(f"Arduino Durum: {mesaj.deger}")
            if mesaj.deger == "WATCHDOG_STOP":
                self.hedef_pwm = PWM_NEUTRAL
                if self.armed:
                    self.slider.set(PWM_NEUTRAL)
                self._etiketleri_guncelle()
        elif mesaj.tip == "HATA":
            if mesaj.deger == "PORT_KOPTU":
                self.baglantiyi_kes(sessiz=True)
                self.log_yaz("HATA: Seri port bağlantısı kesildi!")
            else:
                self.log_yaz(f"Arduino Hatası: {mesaj.deger}")
        elif mesaj.tip == "STAT" and mesaj.pwm is not None:
            self.mevcut_pwm = mesaj.pwm
            self._etiketleri_guncelle()

    def _watchdog_dongusu(self) -> None:
        if self.bagli and self.armed and (self.mevcut_pwm != PWM_NEUTRAL or self.hedef_pwm != PWM_NEUTRAL):
            self._komut_gonder("PING")
        self.root.after(1000, self._watchdog_dongusu)

    def guvenli_kapat(self) -> None:
        if self.bagli:
            self.baglantiyi_kes(sessiz=True)
        self.root.destroy()


if __name__ == "__main__":
    ana_pencere = tk.Tk()
    uygulama = MotorArayuz(ana_pencere)
    ana_pencere.mainloop()
