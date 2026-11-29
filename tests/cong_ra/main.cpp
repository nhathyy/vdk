#include <Arduino.h>
#include <ESP32Servo.h>
#include <MFRC522.h>
#include <Preferences.h>
#include <SPI.h>

#include "../du_lieu_the.h"

constexpr int SERVO_PIN = 1;
constexpr int RFID_SS = 2;
constexpr int RFID_SCK = 42;
constexpr int RFID_MOSI = 41;
constexpr int RFID_MISO = 40;
constexpr int RFID_RST = 39;
constexpr int HC_TRIG = 38;
constexpr int HC_ECHO = 47;

constexpr int GOC_MO = 0;
constexpr int GOC_DONG = 90;
constexpr float KHOANG_CACH_MIN_CM = 2.0f;
constexpr float KHOANG_CACH_MAX_CM = 9.0f;
constexpr unsigned long THOI_GIAN_TRONG_MS = 1500;

Servo barie;
MFRC522 rfid(RFID_SS, RFID_RST);
Preferences db;

bool dbSanSang = false;
bool barieDangMo = false;
bool dangDemCongTrong = false;
unsigned long batDauTrong = 0;
unsigned long lanInCuoi = 0;

float doKhoangCachCm() {
  digitalWrite(HC_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(HC_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(HC_TRIG, LOW);

  const unsigned long echoUs = pulseIn(HC_ECHO, HIGH, 25000);
  return echoUs == 0 ? -1.0f : echoUs * 0.0343f / 2.0f;
}

void xuLyTheRa(const String& uid) {
  Serial.printf("[RFID RA] UID = %s\n", uid.c_str());
  if (!dbSanSang) {
    Serial.println("[DB] LOI MO BO NHO | BARIE VAN DONG");
    return;
  }

  for (int i = 0; i < SO_CHO_DO; ++i) {
    const String khoa = khoaThe(i);
    if (!db.isKey(khoa.c_str())) {
      continue;
    }
    const String uidDaLuu = db.getString(khoa.c_str());
    if (uidDaLuu.isEmpty()) {
      Serial.println("[DB] LOI DOC THE | BARIE VAN DONG");
      return;
    }
    if (uidDaLuu != uid) {
      continue;
    }
    if (!db.remove(khoa.c_str())) {
      Serial.println("[DB] LOI GHI NHAN LUOT RA | BARIE VAN DONG");
      return;
    }

    barie.write(GOC_MO);
    barieDangMo = true;
    Serial.println("[CONG RA] DA GHI NHAN LUOT RA | MO BARIE");
    return;
  }

  Serial.println("[CONG RA] THE CHUA VAO HOAC DA RA | BARIE VAN DONG");
}

void setup() {
  Serial.begin(115200);
  delay(300);

  dbSanSang = db.begin(NVS_DANH_SACH_THE, false);
  Serial.println(dbSanSang ? "[DB] NVS SAN SANG" : "[DB] LOI MO BO NHO");

  pinMode(HC_TRIG, OUTPUT);
  digitalWrite(HC_TRIG, LOW);
  pinMode(HC_ECHO, INPUT);

  SPI.begin(RFID_SCK, RFID_MISO, RFID_MOSI, RFID_SS);
  rfid.PCD_Init();
  delay(50);
  rfid.PCD_DumpVersionToSerial();

  barie.setPeriodHertz(50);
  barie.attach(SERVO_PIN, 500, 2400);
  barie.write(GOC_DONG);

  Serial.println("TEST CONG RA | Dua vat vao 2-9 cm roi quet the");
}

void loop() {
  const float cm = doKhoangCachCm();
  const bool coXe = cm >= KHOANG_CACH_MIN_CM && cm <= KHOANG_CACH_MAX_CM;
  const unsigned long bayGio = millis();

  if (bayGio - lanInCuoi >= 500) {
    lanInCuoi = bayGio;
    if (cm < 0) {
      Serial.println("HC-SR04: KHONG CO ECHO");
    } else {
      Serial.printf("HC-SR04: %.1f cm | %s\n",
                    cm, coXe ? "CO XE" : "NGOAI VUNG QUET");
    }
  }

  if (barieDangMo) {
    // Trong bai test, khong co echo duoc tinh la vung do trong.
    const bool congTrong = cm < 0 || cm > KHOANG_CACH_MAX_CM;

    if (!congTrong) {
      dangDemCongTrong = false;
    } else if (!dangDemCongTrong) {
      batDauTrong = bayGio;
      dangDemCongTrong = true;
    } else if (bayGio - batDauTrong >= THOI_GIAN_TRONG_MS) {
      barie.write(GOC_DONG);
      barieDangMo = false;
      dangDemCongTrong = false;
      Serial.println("DONG BARIE");
    }
  } else if (coXe) {
    const String uid = docUid(rfid);
    if (!uid.isEmpty()) {
      xuLyTheRa(uid);
    }
  }

  delay(80);
}
