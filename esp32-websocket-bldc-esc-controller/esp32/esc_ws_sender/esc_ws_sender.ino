/*
 * ESP32 WebSocket Verici (Client) - ESC Uzaktan Kontrolcü
 * -------------------------------------------------------
 * Alıcı ESP32'nin açtığı Wi-Fi ağına (ESC_CONTROL_AP) bağlanır ve
 * ws://192.168.4.1:81 adresine motor kontrol komutları gönderir.
 *
 * Gerekli Kütüphane (Arduino IDE -> Library Manager):
 *   - WebSockets (by Markus Sattler / Links2004)
 *
 * Kullanım:
 *   1) Kodu karşıdaki ESP32'ye yükleyin.
 *   2) Seri Port Ekranını (115200 baud, "Newline" / Yeni Satır) açın.
 *   3) Aşağıdaki komutları yazıp Enter'a basın:
 *        ARM              -> Motoru aktif eder
 *        SPD:1650         -> Hızı 1650 us yapar (1500 nötr, 1000-2000 arası)
 *        STOP             -> Acil durdurma
 *        DISARM           -> Motoru kilitler
 *        MODE:BIDIR       -> Çift yönlü mod (motor dururken)
 *        MODE:UNI         -> Tek yönlü mod (motor dururken)
 *        RAMP:15          -> Rampa hızı (5-100 ms)
 *        STATUS           -> Anlık durum ister
 */

#include <WiFi.h>
#include <WebSocketsClient.h>

const char* WIFI_SSID = "ESC_CONTROL_AP";
const char* WIFI_PASS = "12345678";
const char* WS_HOST   = "192.168.4.1";
const uint16_t WS_PORT = 81;

const unsigned long PING_INTERVAL_MS = 1500; // Watchdog için 1.5 sn'de bir PING

WebSocketsClient webSocket;
bool wsBagli = false;
unsigned long sonPingZamani = 0;

void webSocketEvent(WStype_t type, uint8_t* payload, size_t length) {
  switch (type) {
    case WStype_CONNECTED:
      wsBagli = true;
      Serial.println("[WS] Aliciya baglandi! Komut gondermeye hazir.");
      break;

    case WStype_DISCONNECTED:
      wsBagli = false;
      Serial.println("[WS] Baglanti koptu, yeniden baglaniliyor...");
      break;

    case WStype_TEXT:
      Serial.printf("[ALICI] %.*s\n", length, payload);
      break;

    default:
      break;
  }
}

void komutGonder(const String& komut) {
  if (!wsBagli) {
    Serial.println("[HATA] WebSocket bagli degil!");
    return;
  }
  String kopya = komut;
  webSocket.sendTXT(kopya);
  Serial.println("[GONDERILDI] " + komut);
}

void setup() {
  Serial.begin(115200);
  delay(200);

  Serial.print("Wi-Fi agina baglaniliyor: ");
  Serial.println(WIFI_SSID);

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  while (WiFi.status() != WL_CONNECTED) {
    delay(300);
    Serial.print(".");
  }

  Serial.println("\nWi-Fi baglandi!");
  Serial.print("IP Adresi: ");
  Serial.println(WiFi.localIP());

  webSocket.begin(WS_HOST, WS_PORT, "/");
  webSocket.onEvent(webSocketEvent);
  webSocket.setReconnectInterval(2000);
}

void loop() {
  webSocket.loop();

  // 1) Seri Port Ekranından girilen komutları alıcıya ilet
  if (Serial.available() > 0) {
    String satir = Serial.readStringUntil('\n');
    satir.trim();
    if (satir.length() > 0) {
      komutGonder(satir);
    }
  }

  // 2) Watchdog'u beslemek için düzenli PING gönder
  unsigned long simdi = millis();
  if (wsBagli && (simdi - sonPingZamani >= PING_INTERVAL_MS)) {
    sonPingZamani = simdi;
    String ping = "PING";
    webSocket.sendTXT(ping);
  }
}
