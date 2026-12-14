/*
 * ESC Motor Kontrol Yazılımı (Arduino Uno)
 * Donanım: 80A Bidirectional ESC (5V/5A UBEC, 2S-6S LiPo)
 * Bağlantı: ESC Sinyal -> D9 (PWM / Timer1), ESC GND -> GND (ESC +5V UBEC boşta)
 *
 * Seri Haberleşme Protokolü (115200 baud, '\n' sonlandırmalı):
 *   PC -> Arduino:
 *     ARM              : 1500 µs nötr sinyali ile ESC'yi aktif eder
 *     DISARM           : Motoru 1500 µs nötr konumuna alır ve kilitler
 *     STOP             : Acil durdurma (anında 1500 µs nötr sinyali)
 *     SPD:<1000-2000>  : Hedef PWM darbe genişliğini (µs) ayarlar (rampa ile geçiş)
 *     RAMP:<5-100>     : Rampa adım gecikmesini (ms) ayarlar (varsayılan: 15 ms)
 *     MODE:<UNI|BIDIR> : Tek yönlü (1500-2000 µs) veya çift yönlü (1000-2000 µs) mod
 *     PING             : Watchdog zamanlayıcısını sıfırlar ve PONG yanıtı döner
 *     STATUS           : Anlık durum raporu ister
 *
 *   Arduino -> PC:
 *     DURUM:READY / DURUM:ARM_OK / DURUM:DISARMED / DURUM:STOPPED / DURUM:WATCHDOG_STOP
 *     DURUM:MODE_UNI / DURUM:MODE_BIDIR / DURUM:RAMP_OK:<ms> / DURUM:PONG
 *     PWM:<mevcut_us>
 *     STAT:ARM=<0|1>,CUR=<us>,TGT=<us>,RAMP=<ms>,MODE=<UNI|BIDIR>
 *     HATA:<mesaj>
 */

#include <Servo.h>

Servo esc;

const int ESC_PIN = 9;
const int PWM_NEUTRAL = 1500;
const int PWM_MIN_BIDIR = 1000;
const int PWM_MAX = 2000;
const int RAMP_STEP_US = 2;
const unsigned long WATCHDOG_TIMEOUT_MS = 3000; // Aktif harekette 3 sn iletişim kesilirse durdur

int mevcutPWM = PWM_NEUTRAL;
int hedefPWM = PWM_NEUTRAL;
int rampaHiziMs = 15;
bool armEdildi = false;
bool ciftYonModu = false; // Varsayılan: güvenli tek yön (1500-2000 µs)
bool watchdogAktif = true;

unsigned long sonAdimZamani = 0;
unsigned long sonKomutZamani = 0;
char komutTamponu[48];
uint8_t tamponIndeks = 0;

void acilNoktayaAl() {
  hedefPWM = PWM_NEUTRAL;
  mevcutPWM = PWM_NEUTRAL;
  esc.writeMicroseconds(PWM_NEUTRAL);
}

void durumYazdir() {
  Serial.print(F("STAT:ARM="));
  Serial.print(armEdildi ? 1 : 0);
  Serial.print(F(",CUR="));
  Serial.print(mevcutPWM);
  Serial.print(F(",TGT="));
  Serial.print(hedefPWM);
  Serial.print(F(",RAMP="));
  Serial.print(rampaHiziMs);
  Serial.print(F(",MODE="));
  Serial.println(ciftYonModu ? F("BIDIR") : F("UNI"));
}

void komutIsle(String komut) {
  komut.trim();
  if (komut.length() == 0) {
    return;
  }

  sonKomutZamani = millis();

  if (komut == "ARM") {
    acilNoktayaAl();
    armEdildi = true;
    Serial.println(F("DURUM:ARM_OK"));
    Serial.print(F("PWM:"));
    Serial.println(mevcutPWM);
  }
  else if (komut == "DISARM") {
    acilNoktayaAl();
    armEdildi = false;
    Serial.println(F("DURUM:DISARMED"));
    Serial.print(F("PWM:"));
    Serial.println(mevcutPWM);
  }
  else if (komut == "STOP") {
    acilNoktayaAl();
    Serial.println(F("DURUM:STOPPED"));
    Serial.print(F("PWM:"));
    Serial.println(mevcutPWM);
  }
  else if (komut == "PING") {
    Serial.println(F("DURUM:PONG"));
  }
  else if (komut == "STATUS") {
    durumYazdir();
  }
  else if (komut == "WD:ON") {
    watchdogAktif = true;
    Serial.println(F("DURUM:WD_ON"));
  }
  else if (komut == "WD:OFF") {
    watchdogAktif = false;
    Serial.println(F("DURUM:WD_OFF"));
  }
  else if (komut.startsWith("MODE:")) {
    String mod = komut.substring(5);
    mod.trim();
    if (mevcutPWM != PWM_NEUTRAL || hedefPWM != PWM_NEUTRAL) {
      Serial.println(F("HATA:MOD_DEGISIMI_ICIN_MOTOR_DURMALI"));
      return;
    }
    if (mod == "BIDIR") {
      ciftYonModu = true;
      Serial.println(F("DURUM:MODE_BIDIR"));
    } else if (mod == "UNI") {
      ciftYonModu = false;
      Serial.println(F("DURUM:MODE_UNI"));
    } else {
      Serial.println(F("HATA:GECERSIZ_MOD"));
    }
  }
  else if (komut.startsWith("RAMP:")) {
    int yeniRampa = komut.substring(5).toInt();
    if (yeniRampa < 5 || yeniRampa > 100) {
      Serial.println(F("HATA:GECERSIZ_RAMPA"));
      return;
    }
    rampaHiziMs = yeniRampa;
    Serial.print(F("DURUM:RAMP_OK:"));
    Serial.println(rampaHiziMs);
  }
  else if (komut.startsWith("SPD:")) {
    if (!armEdildi) {
      Serial.println(F("HATA:ARM_GEREKLI"));
      return;
    }
    String degerStr = komut.substring(4);
    degerStr.trim();
    bool sayisal = degerStr.length() > 0;
    for (unsigned int i = 0; i < degerStr.length(); i++) {
      if (!isDigit(degerStr.charAt(i))) {
        sayisal = false;
        break;
      }
    }
    if (!sayisal) {
      Serial.println(F("HATA:GECERSIZ_PWM"));
      return;
    }
    int yeniHedef = degerStr.toInt();
    int altLimit = ciftYonModu ? PWM_MIN_BIDIR : PWM_NEUTRAL;
    hedefPWM = constrain(yeniHedef, altLimit, PWM_MAX);
  }
  else {
    Serial.println(F("HATA:BILINMEYEN_KOMUT"));
  }
}

void setup() {
  Serial.begin(115200);
  esc.attach(ESC_PIN, PWM_MIN_BIDIR, PWM_MAX);
  esc.writeMicroseconds(PWM_NEUTRAL);
  sonKomutZamani = millis();
  Serial.println(F("DURUM:READY"));
}

void loop() {
  // Bloklamasız (non-blocking) seri port okuma
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (tamponIndeks > 0) {
        komutTamponu[tamponIndeks] = '\0';
        komutIsle(String(komutTamponu));
        tamponIndeks = 0;
      }
    } else if (tamponIndeks < sizeof(komutTamponu) - 1) {
      komutTamponu[tamponIndeks++] = c;
    }
  }

  unsigned long simdi = millis();

  // İletişim kopması koruması (Failsafe Watchdog)
  if (watchdogAktif && armEdildi && (mevcutPWM != PWM_NEUTRAL || hedefPWM != PWM_NEUTRAL)) {
    if (simdi - sonKomutZamani > WATCHDOG_TIMEOUT_MS) {
      acilNoktayaAl();
      Serial.println(F("DURUM:WATCHDOG_STOP"));
      Serial.print(F("PWM:"));
      Serial.println(mevcutPWM);
    }
  }

  // Yumuşak hızlanma ve yavaşlama (Ramping)
  if (armEdildi && (simdi - sonAdimZamani >= (unsigned long)rampaHiziMs)) {
    sonAdimZamani = simdi;
    if (mevcutPWM < hedefPWM) {
      mevcutPWM += RAMP_STEP_US;
      if (mevcutPWM > hedefPWM) {
        mevcutPWM = hedefPWM;
      }
      esc.writeMicroseconds(mevcutPWM);
      Serial.print(F("PWM:"));
      Serial.println(mevcutPWM);
    }
    else if (mevcutPWM > hedefPWM) {
      mevcutPWM -= RAMP_STEP_US;
      if (mevcutPWM < hedefPWM) {
        mevcutPWM = hedefPWM;
      }
      esc.writeMicroseconds(mevcutPWM);
      Serial.print(F("PWM:"));
      Serial.println(mevcutPWM);
    }
  }
}
