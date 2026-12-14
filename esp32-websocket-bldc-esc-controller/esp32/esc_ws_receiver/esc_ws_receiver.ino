/*
 * ESP32 WebSocket Alıcı & 80A Bidirectional ESC Motor Kontrolcü
 * -------------------------------------------------------------
 * Rol: Wi-Fi Access Point (AP) + WebSocket Sunucusu (Port 81)
 *      Karşıdaki ESP32 (Verici/Client) bu Wi-Fi ağına bağlanır ve
 *      ws://192.168.4.1:81 adresine komut gönderir.
 *
 * Gerekli Kütüphaneler (Arduino IDE -> Library Manager):
 *   1) WebSockets (by Markus Sattler / Links2004)
 *   2) ESP32Servo (by Kevin Harrington)
 *
 * Donanım Bağlantısı:
 *   - ESC İnce Sinyal (Beyaz/Sarı/Turuncu) -> ESP32 GPIO 18
 *   - ESC İnce GND (Siyah/Kahverengi)      -> ESP32 GND
 *   - ESC İnce +5V (Kırmızı UBEC)          -> BOŞTA (Bağlanmaz!)
 *
 * Karşı Taraftan Beklenen WebSocket Mesajları (Text):
 *   ARM              -> ESC'yi 1500 us nötr ile aktif eder
 *   DISARM           -> Motoru 1500 us nötr yapıp kilitler
 *   STOP             -> Acil durdurma (anında 1500 us)
 *   SPD:<1000-2000>  -> Hedef PWM hızı (us). Örn: SPD:1650
 *   MODE:UNI         -> Tek yönlü mod (1500-2000 us)
 *   MODE:BIDIR       -> Çift yönlü mod (1000-2000 us)
 *   RAMP:<5-100>     -> Rampa adım gecikmesi (ms, varsayılan 15)
 *   PING             -> Bağlantı canlılık sinyali (watchdog sıfırlar)
 *   STATUS           -> Anlık durum ister
 */

#include <WiFi.h>
#include <WebSocketsServer.h>
#include <ESP32Servo.h>

// ===================== WI-FI AP AYARLARI =====================
// Karşı tarafa vereceğiniz Wi-Fi bilgileri:
const char* AP_SSID = "ESC_CONTROL_AP";
const char* AP_PASS = "12345678"; // En az 8 karakter olmalı
const uint16_t WS_PORT = 81;

// ===================== ESC & PWM AYARLARI ====================
const int ESC_PIN = 18;           // PWM sinyal pini (GPIO 18)
const int PWM_NEUTRAL = 1500;
const int PWM_MIN_BIDIR = 1000;
const int PWM_MAX = 2000;
const int RAMP_STEP_US = 2;
const unsigned long WATCHDOG_TIMEOUT_MS = 3000; // 3 sn mesaj gelmezse durdur

WebSocketsServer webSocket = WebSocketsServer(WS_PORT);
Servo esc;

int mevcutPWM = PWM_NEUTRAL;
int hedefPWM = PWM_NEUTRAL;
int rampaHiziMs = 15;
bool armEdildi = false;
bool ciftYonModu = false;

unsigned long sonAdimZamani = 0;
unsigned long sonKomutZamani = 0;

void acilNoktayaAl() {
  hedefPWM = PWM_NEUTRAL;
  mevcutPWM = PWM_NEUTRAL;
  esc.writeMicroseconds(PWM_NEUTRAL);
}

void tumIstemcilereGonder(const String& mesaj) {
  Serial.println("[TX] " + mesaj);
  String kopya = mesaj;
  webSocket.broadcastTXT(kopya);
}

String durumSatiriOlustur() {
  return "STAT:ARM=" + String(armEdildi ? 1 : 0) +
         ",CUR=" + String(mevcutPWM) +
         ",TGT=" + String(hedefPWM) +
         ",RAMP=" + String(rampaHiziMs) +
         ",MODE=" + String(ciftYonModu ? "BIDIR" : "UNI");
}

void komutIsle(uint8_t clientNum, String komut) {
  komut.trim();
  if (komut.length() == 0) return;

  Serial.printf("[RX #%u] %s\n", clientNum, komut.c_str());
  sonKomutZamani = millis();

  if (komut == "ARM") {
    acilNoktayaAl();
    armEdildi = true;
    tumIstemcilereGonder("DURUM:ARM_OK");
    tumIstemcilereGonder("PWM:" + String(mevcutPWM));
  }
  else if (komut == "DISARM") {
    acilNoktayaAl();
    armEdildi = false;
    tumIstemcilereGonder("DURUM:DISARMED");
    tumIstemcilereGonder("PWM:" + String(mevcutPWM));
  }
  else if (komut == "STOP") {
    acilNoktayaAl();
    tumIstemcilereGonder("DURUM:STOPPED");
    tumIstemcilereGonder("PWM:" + String(mevcutPWM));
  }
  else if (komut == "PING") {
    String pong = "DURUM:PONG";
    webSocket.sendTXT(clientNum, pong);
  }
  else if (komut == "STATUS") {
    String stat = durumSatiriOlustur();
    webSocket.sendTXT(clientNum, stat);
  }
  else if (komut.startsWith("MODE:")) {
    String mod = komut.substring(5);
    mod.trim();
    if (mevcutPWM != PWM_NEUTRAL || hedefPWM != PWM_NEUTRAL) {
      tumIstemcilereGonder("HATA:MOD_DEGISIMI_ICIN_MOTOR_DURMALI");
      return;
    }
    if (mod == "BIDIR") {
      ciftYonModu = true;
      tumIstemcilereGonder("DURUM:MODE_BIDIR");
    } else if (mod == "UNI") {
      ciftYonModu = false;
      tumIstemcilereGonder("DURUM:MODE_UNI");
    } else {
      tumIstemcilereGonder("HATA:GECERSIZ_MOD");
    }
  }
  else if (komut.startsWith("RAMP:")) {
    int yeniRampa = komut.substring(5).toInt();
    if (yeniRampa < 5 || yeniRampa > 100) {
      tumIstemcilereGonder("HATA:GECERSIZ_RAMPA");
      return;
    }
    rampaHiziMs = yeniRampa;
    tumIstemcilereGonder("DURUM:RAMP_OK:" + String(rampaHiziMs));
  }
  else if (komut.startsWith("SPD:")) {
    if (!armEdildi) {
      tumIstemcilereGonder("HATA:ARM_GEREKLI");
      return;
    }
    int yeniHedef = komut.substring(4).toInt();
    int altLimit = ciftYonModu ? PWM_MIN_BIDIR : PWM_NEUTRAL;
    hedefPWM = constrain(yeniHedef, altLimit, PWM_MAX);
  }
  else {
    tumIstemcilereGonder("HATA:BILINMEYEN_KOMUT");
  }
}

void webSocketEvent(uint8_t num, WStype_t type, uint8_t* payload, size_t length) {
  switch (type) {
    case WStype_CONNECTED: {
      IPAddress ip = webSocket.remoteIP(num);
      Serial.printf("[WS] Istemci #%u baglandi: %s\n", num, ip.toString().c_str());
      String ready = "DURUM:READY";
      webSocket.sendTXT(num, ready);
      break;
    }
    case WStype_DISCONNECTED: {
      Serial.printf("[WS] Istemci #%u baglantisi koptu! Guvenlik durdurmasi.\n", num);
      acilNoktayaAl();
      armEdildi = false;
      break;
    }
    case WStype_TEXT: {
      String mesaj = String((char*)payload).substring(0, length);
      komutIsle(num, mesaj);
      break;
    }
    default:
      break;
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);

  // ESC PWM kurulumu (50 Hz standart RC PWM)
  esc.setPeriodHertz(50);
  esc.attach(ESC_PIN, PWM_MIN_BIDIR, PWM_MAX);
  esc.writeMicroseconds(PWM_NEUTRAL);

  // Wi-Fi Access Point başlat
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  IPAddress apIP = WiFi.softAPIP();

  Serial.println("========================================");
  Serial.println("ESP32 WebSocket ESC Alici Baslatildi");
  Serial.print("Wi-Fi SSID : "); Serial.println(AP_SSID);
  Serial.print("Wi-Fi Sifre: "); Serial.println(AP_PASS);
  Serial.print("WebSocket  : ws://"); Serial.print(apIP); Serial.print(":"); Serial.println(WS_PORT);
  Serial.println("========================================");

  webSocket.begin();
  webSocket.onEvent(webSocketEvent);
  sonKomutZamani = millis();
}

void loop() {
  webSocket.loop();

  unsigned long simdi = millis();

  // Watchdog: Aktif harekette 3 sn boyunca komut/PING gelmezse durdur
  if (armEdildi && (mevcutPWM != PWM_NEUTRAL || hedefPWM != PWM_NEUTRAL)) {
    if (simdi - sonKomutZamani > WATCHDOG_TIMEOUT_MS) {
      acilNoktayaAl();
      tumIstemcilereGonder("DURUM:WATCHDOG_STOP");
      tumIstemcilereGonder("PWM:" + String(mevcutPWM));
    }
  }

  // Yumuşak hızlanma / yavaşlama (Ramping)
  if (armEdildi && (simdi - sonAdimZamani >= (unsigned long)rampaHiziMs)) {
    sonAdimZamani = simdi;
    if (mevcutPWM < hedefPWM) {
      mevcutPWM = min(mevcutPWM + RAMP_STEP_US, hedefPWM);
      esc.writeMicroseconds(mevcutPWM);
      tumIstemcilereGonder("PWM:" + String(mevcutPWM));
    }
    else if (mevcutPWM > hedefPWM) {
      mevcutPWM = max(mevcutPWM - RAMP_STEP_US, hedefPWM);
      esc.writeMicroseconds(mevcutPWM);
      tumIstemcilereGonder("PWM:" + String(mevcutPWM));
    }
  }
}
