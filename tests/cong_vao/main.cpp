#include <Arduino.h>
#include <ESP32Servo.h>
#include <MFRC522.h>
#include <Preferences.h>
#include <SPI.h>

#include "../du_lieu_the.h"

constexpr int SERVO_PIN = 4;
constexpr int TRIG_PIN = 18;
constexpr int ECHO_PIN = 17;
constexpr int RFID_SS = 5;
constexpr int RFID_SCK = 6;
constexpr int RFID_MOSI = 7;
constexpr int RFID_MISO = 15;
constexpr int RFID_RST = 16;
constexpr bool DUNG_DAU_DOC_RA = false;
constexpr int RFID_RA_SS = 39;
constexpr int RFID_RA_RST = 40;

constexpr int GOC_MO = 0;
constexpr int GOC_DONG = 90;
constexpr float KHOANG_CACH_TOI_THIEU_CM = 2.0f;
constexpr float NGUONG_CO_XE_CM = 9.0f;
constexpr unsigned long CHU_KY_DO_MS = 250;
constexpr unsigned long ECHO_TIMEOUT_US = 30000;
constexpr unsigned long THOI_GIAN_CONG_TRONG_MS = 1500;
// Mo hinh co the khong co be mat phan xa sau khi xe roi di.
constexpr bool COI_MAT_ECHO_LA_CONG_TRONG = true;

Servo barie;
MFRC522 dauDoc(RFID_SS, RFID_RST);
MFRC522 dauDocRa(RFID_RA_SS, RFID_RA_RST);
Preferences db;
String danhSachTheTrongBai[SO_CHO_DO];
bool dbSanSang = false;
bool moPhongLuotRa = false;
bool dangMo = false;
bool coXe = false;
unsigned long lanDoGanNhat = 0;

void capNhatDongBarie(bool vungTruocCongTrong) {
  static unsigned long batDauTrong = 0;
  if (!dangMo || !vungTruocCongTrong) {
    batDauTrong = 0;
    return;
  }

  const unsigned long hienTai = millis();
  if (batDauTrong == 0) {
    batDauTrong = hienTai;
  } else if (hienTai - batDauTrong >= THOI_GIAN_CONG_TRONG_MS) {
    barie.write(GOC_DONG);
    dangMo = false;
    batDauTrong = 0;
    Serial.println("[CONG VAO] XE DA ROI | DONG BARIE");
  }
}

void doKhoangCach() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  const unsigned long echoUs = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);
  const float khoangCachCm = echoUs * 0.0343f / 2.0f;
  coXe = khoangCachCm >= KHOANG_CACH_TOI_THIEU_CM && khoangCachCm <= NGUONG_CO_XE_CM;
  const bool vungTruocCongTrong = echoUs == 0 ? COI_MAT_ECHO_LA_CONG_TRONG
                                              : khoangCachCm > NGUONG_CO_XE_CM && khoangCachCm <= 400.0f;
  capNhatDongBarie(vungTruocCongTrong);

  if (echoUs == 0) {
    Serial.printf("[HC] MAT XUNG ECHO | BARIE %s\n", dangMo ? "MO" : "DONG");
    return;
  }
  Serial.printf("[HC] %.1f cm | %s | BARIE %s\n", khoangCachCm,
                coXe ? "CO XE" : "CHUA CO XE", dangMo ? "MO" : "DONG");
}

bool napDanhSachThe() {
  if (!db.begin(NVS_DANH_SACH_THE, false)) {
    return false;
  }
  for (int i = 0; i < SO_CHO_DO; ++i) {
    const String khoa = khoaThe(i);
    if (db.isKey(khoa.c_str())) {
      danhSachTheTrongBai[i] = db.getString(khoa.c_str());
      if (danhSachTheTrongBai[i].isEmpty()) {
        return false;
      }
    }
  }
  return true;
}

int timThe(const String& uid) {
  for (int i = 0; i < SO_CHO_DO; ++i) {
    if (danhSachTheTrongBai[i] == uid) {
      return i;
    }
  }
  return -1;
}

void xuLyTheVao(const String& uid) {
  Serial.printf("[RFID VAO] UID = %s\n", uid.c_str());
  if (!dbSanSang) {
    Serial.println("[DB] LOI MO BO NHO | CHUA MO BARIE");
    return;
  }
  if (timThe(uid) >= 0) {
    Serial.println("[CONG VAO] THE DA O TRONG BAI");
    return;
  }
  if (!coXe) {
    Serial.printf("[CONG VAO] CHUA CO XE TRONG NGUONG %.1f-%.1f CM\n",
                  KHOANG_CACH_TOI_THIEU_CM, NGUONG_CO_XE_CM);
    return;
  }
  if (dangMo) {
    Serial.println("[CONG VAO] DOI BARIE DONG ROI QUET LAI");
    return;
  }

  const int viTriTrong = timThe("");
  if (viTriTrong < 0) {
    Serial.println("[CONG VAO] BAI XE DA DAY");
    return;
  }
  const String khoa = khoaThe(viTriTrong);
  if (db.putString(khoa.c_str(), uid) != uid.length()) {
    Serial.println("[DB] LOI LUU THE VAO | CHUA MO BARIE");
    return;
  }
  danhSachTheTrongBai[viTriTrong] = uid;
  barie.write(GOC_MO);
  dangMo = true;
  Serial.println("[CONG VAO] DA LUU THE VAO | MO BARIE");
}

void xuLyTheRa(const String& uid) {
  Serial.printf("[RFID RA] UID = %s\n", uid.c_str());
  if (!dbSanSang) {
    Serial.println("[DB] LOI MO BO NHO | CHUA GHI NHAN XE RA");
    return;
  }
  const int viTriThe = timThe(uid);
  if (viTriThe < 0) {
    Serial.println("[CONG RA] THE CHUA O TRONG BAI");
    return;
  }
  const String khoa = khoaThe(viTriThe);
  if (!db.remove(khoa.c_str())) {
    Serial.println("[DB] LOI GHI NHAN XE RA");
    return;
  }
  danhSachTheTrongBai[viTriThe] = "";
  Serial.println("[CONG RA] DA GHI NHAN XE RA");
}

void setup() {
  Serial.begin(115200);
  dbSanSang = napDanhSachThe();
  Serial.println(dbSanSang ? "[DB] NVS SAN SANG" : "[DB] LOI NAP DANH SACH THE");
  pinMode(TRIG_PIN, OUTPUT);
  digitalWrite(TRIG_PIN, LOW);
  pinMode(ECHO_PIN, INPUT);
  barie.attach(SERVO_PIN, 500, 2400);
  barie.write(GOC_DONG);

  pinMode(RFID_SS, OUTPUT);
  digitalWrite(RFID_SS, HIGH);
  pinMode(RFID_RA_SS, OUTPUT);
  digitalWrite(RFID_RA_SS, HIGH);
  SPI.begin(RFID_SCK, RFID_MISO, RFID_MOSI, -1);
  dauDoc.PCD_Init();
  delay(50);
  const unsigned int version = dauDoc.PCD_ReadRegister(MFRC522::VersionReg);
  Serial.printf("[RFID] RC522 version = 0x%02X\n", version);
  if (DUNG_DAU_DOC_RA) {
    dauDocRa.PCD_Init();
  } else {
    Serial.println("[TEST] Gui R qua Serial de cho mot luot quet ra mo phong");
  }
}

void loop() {
  if (millis() - lanDoGanNhat >= CHU_KY_DO_MS) {
    lanDoGanNhat = millis();
    doKhoangCach();
  }
  if (!DUNG_DAU_DOC_RA && Serial.available() > 0) {
    const int lenh = Serial.read();
    if (lenh == 'R' || lenh == 'r') {
      moPhongLuotRa = true;
      Serial.println("[TEST] QUET THE DE MO PHONG LUOT RA");
    }
  }

  const String uid = docUid(dauDoc);
  if (!uid.isEmpty()) {
    if (moPhongLuotRa) {
      moPhongLuotRa = false;
      xuLyTheRa(uid);
    } else {
      xuLyTheVao(uid);
    }
  }
  if (DUNG_DAU_DOC_RA) {
    const String uidRa = docUid(dauDocRa);
    if (!uidRa.isEmpty()) {
      xuLyTheRa(uidRa);
    }
  }
  delay(20);
}
