# BLDC ESC PWM & Telemetry Controller (`bldc-esc-pwm-telemetry-controller`)

![Arduino](https://img.shields.io/badge/Arduino-Uno-00979D)
![Python](https://img.shields.io/badge/Python-3.10%2B-3776AB)
![Tests](https://img.shields.io/badge/unittest-5%20passed-brightgreen)
![License](https://img.shields.io/badge/License-MIT-green)

**EN:** Embedded PWM propulsion controller and real-time desktop telemetry GUI for **80A Bidirectional BLDC Electronic Speed Controllers (ESC, 5V/5A UBEC, 2S–6S LiPo)** on **Arduino Uno**, featuring non-blocking serial framing, configurable slew-rate PWM ramping, 3 s communication-loss watchdog failsafe, and a hardware-free virtual ESC simulator.

**TR:** **80A Çift Yönlü (Bidirectional) ESC (5V 5A UBEC, 2S–6S LiPo)** ve **Arduino Uno** kullanarak fırçasız (BLDC) motorları kademeli PWM rampa kontrolü (slew-rate limiting), canlı telemetri ve iletişim kopması koruması (watchdog failsafe) ile süren gömülü kontrol yazılımı ve masaüstü telemetri arayüzü.

## Özellikler
- **Güvenli Başlatma & Kilit (`ARM` / `DISARM`):** Başlangıçta `1500 µs` nötr sinyali ile güvenli kurulum ve tek tuşla tekrar kilitleme.
- **Tek Yönlü & Çift Yönlü (Bidirectional) Mod:** Varsayılan güvenli tek yön (`1500–2000 µs`) veya çift yönlü ileri/geri (`1000–2000 µs`) çalışma modu (yalnızca nötr konumda değiştirilebilir güvenlik kilidiyle).
- **Ayarlanabilir Yumuşak Hızlanma / Yavaşlama (PWM Ramping):** `5–100 ms` arasında dinamik ayarlanabilen adım gecikmesi (`±2 µs/adım`) ile ani akım darbelerini önler.
- **İletişim Kopması Koruması (Failsafe Watchdog):** Motor aktifken PC bağlantısı veya kalp atışı (`PING`) 3 saniye boyunca kesilirse Arduino motoru otomatik olarak `1500 µs` nötr konumuna alır.
- **Canlı Telemetri & Tkinter Arayüzü:** Arka plan okuma iş parçacığı ile Arduino'dan gelen gerçek zamanlı `PWM:<değer>` verisini izleme, durum günlüğü, `Space` / `Esc` klavye acil durdurma kısayolu ve donanımsız test için dahili **Sanal ESC Simülatörü**.

## Donanım ve Bağlantı Şeması

| ESC Kablosu | Bağlanacağı Yer | Not |
| :--- | :--- | :--- |
| **Kalın Kırmızı / Siyah** | 2S–6S LiPo Batarya (`+` / `-`) | Arduino'ya bağlanmaz |
| **İnce Siyah (veya Kahverengi)** | Arduino Uno `GND` | Ortak toprak hattı (zorunlu) |
| **İnce Beyaz / Sarı / Turuncu** | Arduino Uno `D9` | PWM sinyal pini |
| **İnce Kırmızı (`+5V` UBEC)** | **Bağlanmaz (boşta bırakılır)** | Arduino PC'den USB ile beslendiği için izole edin |

> **Güvenlik Uyarısı:** Masaüstü testleri sırasında motorda pervane veya mekanik yük takılı olmamasına dikkat edin.

## Klasör Yapısı

```text
bldc-esc-pwm-telemetry-controller/
├── arduino/
│   └── esc_pwm_controller/
│       └── esc_pwm_controller.ino   # Bloklamasız seri okuma, PWM ramping & watchdog içeren Arduino firmware
├── python/
│   ├── esc_protocol.py              # Seri protokol ayrıştırıcı ve donanımsız Sanal Arduino ESC simülatörü
│   └── esc_telemetry_gui.py         # Tkinter masaüstü kontrol ve canlı telemetri arayüzü
├── tests/
│   └── test_esc_protocol.py         # Protokol ve sanal ESC birim testleri
├── requirements.txt                 # Python bağımlılıkları (pyserial)
├── LICENSE                          # MIT Lisansı
├── .gitignore
└── README.md
```

## Kurulum ve Çalıştırma

### 1. Arduino Uno Kurulumu
1. `arduino/esc_pwm_controller/esc_pwm_controller.ino` dosyasını **Arduino IDE** ile açın.
2. Kart olarak **Arduino Uno** ve ilgili COM portunu seçip kodu yükleyin.
3. Yükleme bittikten sonra portu serbest bırakmak için Arduino IDE'deki **Seri Port Ekranı**nın kapalı olduğundan emin olun.

### 2. Python Arayüzünü Çalıştırma
```bash
pip install -r requirements.txt
python python/esc_telemetry_gui.py
```
> Fiziksel Arduino bağlı değilken arayüzü test etmek için port listesinden **`SIMULATOR (Sanal ESC)`** seçeneğini seçip **Bağlan** butonuna basabilirsiniz.

### 3. Birim Testlerini Çalıştırma
```bash
python -m unittest discover -s tests -v
```

### 4. Kullanım Sırası
1. LiPo pili ESC'ye bağlayın.
2. Arayüzden Arduino'nun COM portunu seçip **Bağlan** butonuna basın.
3. Gerekirse yön modunu (**Tek Yönlü** / **Çift Yönlü**) ve **Rampa (ms)** süresini seçin.
4. **MOTORU ARM ET (1500 µs)** butonuna basın.
5. Kaydırıcıyı, **Hızlan / Yavaşla** butonlarını veya `↑` / `↓` yön tuşlarını kullanarak motoru kontrol edin.
6. Anında durdurmak için **ACİL DURDUR** butonunu veya klavyeden **`SPACE` / `ESC`** tuşunu kullanın.

## Seri Haberleşme Protokolü (`115200 baud`, `\n` sonlandırmalı)

| Yön | Komut / Mesaj | Açıklama |
| :--- | :--- | :--- |
| PC → Arduino | `ARM` | ESC'yi `1500 µs` nötr sinyali ile aktif (arm) eder |
| PC → Arduino | `DISARM` | Motoru `1500 µs` konumuna alır ve hız komutlarını kilitler |
| PC → Arduino | `STOP` | Motoru rampa beklemeden anında `1500 µs` konumuna alır |
| PC → Arduino | `SPD:<1000-2000>` | Hedef PWM değerini ayarlar (moda göre sınırlandırılır) |
| PC → Arduino | `RAMP:<5-100>` | Rampa adım gecikmesini (`ms`) günceller |
| PC → Arduino | `MODE:<UNI\|BIDIR>` | Tek yönlü (`1500–2000 µs`) veya çift yönlü (`1000–2000 µs`) mod seçer |
| PC → Arduino | `PING` / `STATUS` | Watchdog zamanlayıcısını besler (`PONG`) / tam durum satırı (`STAT:...`) ister |
| Arduino → PC | `DURUM:<kod>` | `READY`, `ARM_OK`, `DISARMED`, `STOPPED`, `WATCHDOG_STOP`, `MODE_UNI`, `MODE_BIDIR` |
| Arduino → PC | `PWM:<deger>` | Rampa geçişi sırasındaki anlık gerçek ESC PWM değeri (`µs`) |
| Arduino → PC | `HATA:<mesaj>` | Geçersiz komut, ARM eksikliği veya hareket halinde mod değişimi uyarısı |

## ESP32 WebSocket Kablosuz Kontrol (Alıcı & Verici)

Proje iki ESP32 arasında Wi-Fi Access Point + WebSocket üzerinden kablosuz motor kontrolünü de içerir:

- **Alıcı (AP + WebSocket Sunucusu + ESC PWM):** `esp32/esc_ws_receiver/esc_ws_receiver.ino`
  - **Kütüphaneler:** `WebSockets` (Markus Sattler), `ESP32Servo`
  - **Bağlantı:** ESC Sinyal → `D18`, ESC GND → `GND`, ESC `+5V` UBEC → Boşta
  - **Wi-Fi AP:** SSID `ESC_CONTROL_AP`, Şifre `12345678`, WebSocket `ws://192.168.4.1:81`
- **Verici (Wi-Fi Client + WebSocket Client):** `esp32/esc_ws_sender/esc_ws_sender.ino`
  - **Kütüphane:** `WebSockets` (Markus Sattler)
  - Seri Port Ekranı (`115200 baud`) üzerinden `ARM`, `SPD:1650`, `STOP`, `DISARM`, `MODE:UNI|BIDIR`, `RAMP:15`, `STATUS` komutlarını gönderir ve watchdog için 1.5 sn'de bir otomatik `PING` yollar.

## Lisans
Bu proje [MIT Lisansı](LICENSE) altında lisanslanmıştır.
