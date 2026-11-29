#include <Arduino.h>
#include <MFRC522DriverPinSimple.h>
#include <MFRC522DriverSPI.h>
#include <MFRC522v2.h>
#include <Preferences.h>
#include <SPI.h>
#include <esp_system.h>

#include "../chan_o_do.h"
#include "../du_lieu_the.h"

constexpr int GOC_MO = 0;
constexpr int GOC_DONG = 90;
constexpr uint32_t TAN_SO_SERVO_HZ = 50;
constexpr uint8_t SO_BIT_PWM = 14;
constexpr uint32_t CHU_KY_SERVO_US = 1000000 / TAN_SO_SERVO_HZ;
constexpr uint32_t XUNG_NHO_NHAT_US = 500;
constexpr uint32_t XUNG_LON_NHAT_US = 2400;
constexpr float KHOANG_CACH_MIN_CM = 2.0f;
constexpr float KHOANG_CACH_MAX_CM = 9.0f;
constexpr unsigned long BUOC_DO_MS = 75;
constexpr uint8_t SO_MAU_XAC_NHAN_CO_XE = 3;
constexpr unsigned long THOI_GIAN_TRONG_MS = 1500;
constexpr unsigned long THOI_GIAN_SERVO_DONG_MS = 600;
constexpr unsigned long THOI_GIAN_THU_RFID_MS = 15000;
constexpr unsigned long LUOT_QUET_RFID_MS = 150;
constexpr uint8_t CHAN_COI = 9;
constexpr unsigned long THOI_GIAN_BIP_MS = 150;
constexpr unsigned long KHOANG_NGHI_BIP_MS = 70;
constexpr uint32_t TAN_SO_COI_HZ = 2200;
constexpr uint32_t TAN_SO_TIN_HIEU_BAO_CHAY_HZ = 1000;
constexpr uint8_t SO_BIT_PWM_COI = 10;
constexpr uint32_t MUC_PWM_COI = 1U << (SO_BIT_PWM_COI - 1);
constexpr uint8_t CHAN_CAM_BIEN_LUA = 21;
constexpr int MUC_PHAT_HIEN_LUA = LOW;
constexpr unsigned long THOI_GIAN_LOC_LUA_MS = 100;
constexpr char KHOA_BAO_CHAY[] = "bao_chay";

struct Cong {
  const char* ten;
  int chanServo;
  int trig;
  int echo;
  int rst;
  bool rfidSanSang = false;
  bool servoSanSang = false;
  bool coXe = false;
  uint8_t soMauCoXe = 0;
  bool dangMo = false;
  bool dangDemTrong = false;
  unsigned long batDauTrong = 0;
  unsigned long lanInCuoi = 0;
};

Cong congVao{"VAO", 4, 18, 17, 16};
Cong congRa{"RA", 1, 38, 47, 39};

SPIClass spiRa(HSPI);
MFRC522DriverPinSimple ssVao(5);
MFRC522DriverPinSimple ssRa(2);
const SPISettings cauHinhRfid(1000000, MSBFIRST, SPI_MODE0);
MFRC522DriverSPI driverVao(ssVao, SPI, cauHinhRfid);
MFRC522DriverSPI driverRa(ssRa, spiRa, cauHinhRfid);
MFRC522 rfidVao(driverVao);
MFRC522 rfidRa(driverRa);

Preferences db;
bool dbSanSang = false;
bool coiSanSang = false;
unsigned int soTiengBipChoPhat = 0;
bool baoChayDangBat = false;
char lenhThuRfid = 0;
bool dangChoBarieDongHet = false;
unsigned long lanRaLenhDong = 0;

void capNhatCoi() {
  if (!coiSanSang) {
    return;
  }
  static bool dangBip = false;
  static bool dangHu = false;
  static unsigned long lanDoiMuc = 0;
  const unsigned long bayGio = millis();
  if (baoChayDangBat != dangHu) {
    dangHu = baoChayDangBat;
    dangBip = false;
    soTiengBipChoPhat = 0;
    lanDoiMuc = bayGio;
    ledcWrite(CHAN_COI, 0);
    const uint32_t tanSo = dangHu ? TAN_SO_TIN_HIEU_BAO_CHAY_HZ : TAN_SO_COI_HZ;
    if (ledcChangeFrequency(CHAN_COI, tanSo, SO_BIT_PWM_COI) == 0) {
      Serial.println("[COI] LOI DOI TAN SO GPIO9");
    } else if (dangHu && ledcWrite(CHAN_COI, MUC_PWM_COI)) {
      Serial.println("[COI] DA PHAT LENH HU TREN GPIO9");
    } else if (dangHu) {
      Serial.println("[COI] LOI PHAT LENH HU TREN GPIO9");
    }
  }
  if (dangHu) {
    return;
  }

  const unsigned long daQua = bayGio - lanDoiMuc;
  if (dangBip && daQua >= THOI_GIAN_BIP_MS) {
    ledcWrite(CHAN_COI, 0);
    dangBip = false;
    lanDoiMuc = bayGio;
  } else if (!dangBip && soTiengBipChoPhat > 0 && daQua >= KHOANG_NGHI_BIP_MS) {
    --soTiengBipChoPhat;
    ledcWrite(CHAN_COI, MUC_PWM_COI);
    dangBip = true;
    lanDoiMuc = bayGio;
  }
}

void khoiTaoRfid(Cong& cong, MFRC522& rfid, MFRC522DriverSPI& driver, bool spiSanSang) {
  pinMode(cong.trig, OUTPUT);
  digitalWrite(cong.trig, LOW);
  pinMode(cong.echo, INPUT);

  if (!spiSanSang) {
    Serial.printf("[%s] LOI KHOI TAO BUS SPI\n", cong.ten);
    return;
  }

  Serial.printf("[%s] KHOI TAO RC522\n", cong.ten);
  Serial.flush();
  pinMode(cong.rst, OUTPUT);
  digitalWrite(cong.rst, LOW);
  delay(2);
  digitalWrite(cong.rst, HIGH);
  delay(50);
  const bool nhanDienPhienBan = rfid.PCD_Init();
  using ThanhGhi = MFRC522::PCD_Register;
  const unsigned int version = driver.PCD_ReadRegister(ThanhGhi::VersionReg);
  // Kiem tra cac gia tri da ghi khi khoi tao, ke ca voi RC522 co ma phien ban la.
  const byte modWidth = driver.PCD_ReadRegister(ThanhGhi::ModWidthReg);
  const byte tPrescaler = driver.PCD_ReadRegister(ThanhGhi::TPrescalerReg);
  const byte txControl = driver.PCD_ReadRegister(ThanhGhi::TxControlReg);
  cong.rfidSanSang = modWidth == 0x26 && tPrescaler == 0xA9 && (txControl & 0x03) == 0x03;
  Serial.printf("[%s] RC522 = 0x%02X | %s\n", cong.ten, version,
                cong.rfidSanSang ? "SPI VA ANTEN SAN SANG" : "LOI SPI HOAC ANTEN | KIEM TRA DAY VA 3V3");
  if (cong.rfidSanSang && !nhanDienPhienBan) {
    Serial.printf("[%s] MA PHIEN BAN LA | VAN THU DOC THE\n", cong.ten);
  }
  rfid.PCD_AntennaOff();
}

bool ghiGocBarie(const Cong& cong, int goc) {
  const uint32_t xungUs = map(goc, 0, 180, XUNG_NHO_NHAT_US, XUNG_LON_NHAT_US);
  const uint32_t duty = (xungUs * (1UL << SO_BIT_PWM) + CHU_KY_SERVO_US / 2) / CHU_KY_SERVO_US;
  return ledcWrite(cong.chanServo, duty);
}

void khoiTaoServo(Cong& cong) {
  Serial.printf("[%s] CAU HINH PWM GPIO%d\n", cong.ten, cong.chanServo);
  Serial.flush();
  if (!ledcAttach(cong.chanServo, TAN_SO_SERVO_HZ, SO_BIT_PWM)) {
    Serial.printf("[%s] LOI CAU HINH PWM\n", cong.ten);
    return;
  }

  Serial.printf("[%s] PHAT XUNG %s BARIE\n", cong.ten, baoChayDangBat ? "MO" : "DONG");
  Serial.flush();
  cong.servoSanSang = ghiGocBarie(cong, baoChayDangBat ? GOC_MO : GOC_DONG);
  cong.dangMo = cong.servoSanSang && baoChayDangBat;
  if (cong.servoSanSang) {
    delay(500);
  }
  Serial.printf("[%s] SERVO %s\n", cong.ten, cong.servoSanSang ? "SAN SANG" : "LOI KHOI TAO");
}

void doVaCapNhatCong(Cong& cong) {
  digitalWrite(cong.trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(cong.trig, LOW);
  const unsigned long echoUs = pulseIn(cong.echo, HIGH, 25000);
  const float cm = echoUs * 0.0343f / 2.0f;
  const bool trongVung = cm >= KHOANG_CACH_MIN_CM && cm <= KHOANG_CACH_MAX_CM;
  if (!trongVung) {
    cong.soMauCoXe = 0;
  } else if (cong.soMauCoXe < SO_MAU_XAC_NHAN_CO_XE) {
    ++cong.soMauCoXe;
  }
  cong.coXe = cong.soMauCoXe >= SO_MAU_XAC_NHAN_CO_XE;
  const unsigned long bayGio = millis();

  if (bayGio - cong.lanInCuoi >= 500) {
    cong.lanInCuoi = bayGio;
    if (echoUs == 0) {
      Serial.printf("[%s] KHONG CO ECHO\n", cong.ten);
    } else {
      const char* trangThai = trongVung ? "DANG XAC NHAN CO XE" : "NGOAI VUNG QUET";
      if (cong.coXe) {
        trangThai = cong.rfidSanSang ? "CO XE | RFID SAN SANG" : "CO XE | RFID LOI KHOI TAO";
      }
      Serial.printf("[%s] %.1f cm | %s\n", cong.ten, cm, trangThai);
    }
  }

  // Trong mo hinh test, khi xe roi di co the khong con mat phan xa.
  const bool vungTrong = echoUs == 0 || cm > KHOANG_CACH_MAX_CM;
  if (!cong.dangMo || !vungTrong) {
    cong.dangDemTrong = false;
  } else if (!cong.dangDemTrong) {
    cong.dangDemTrong = true;
    cong.batDauTrong = bayGio;
  } else if (bayGio - cong.batDauTrong >= THOI_GIAN_TRONG_MS) {
    if (!ghiGocBarie(cong, GOC_DONG)) {
      Serial.printf("[%s] LOI PWM KHI DONG BARIE\n", cong.ten);
      cong.dangDemTrong = false;
      return;
    }
    cong.dangMo = false;
    cong.dangDemTrong = false;
    lanRaLenhDong = millis();
    dangChoBarieDongHet = true;
    Serial.printf("[%s] DONG BARIE\n", cong.ten);
  }
}

void xuLyThe(Cong& cong, MFRC522& rfid, bool luotVao) {
  const String uid = docUid(rfid);
  if (uid.isEmpty()) {
    return;
  }
  Serial.printf("[%s] UID %s\n", cong.ten, uid.c_str());
  if (!cong.servoSanSang) {
    Serial.printf("[%s] SERVO CHUA SAN SANG | CHUA GHI NHAN LUOT XE\n", cong.ten);
    return;
  }
  if (!dbSanSang) {
    Serial.println("[DB] LOI MO BO NHO | BARIE VAN DONG");
    return;
  }

  int viTriTrong = -1;
  int viTriThe = -1;
  for (int i = 0; i < SO_CHO_DO; ++i) {
    const String khoa = khoaThe(i);
    if (!db.isKey(khoa.c_str())) {
      if (viTriTrong < 0) {
        viTriTrong = i;
      }
      continue;
    }
    const String uidDaLuu = db.getString(khoa.c_str());
    if (uidDaLuu.isEmpty()) {
      Serial.println("[DB] LOI DOC THE | BARIE VAN DONG");
      return;
    }
    if (uidDaLuu == uid) {
      viTriThe = i;
      break;
    }
  }

  if (luotVao) {
    if (viTriThe >= 0) {
      Serial.println("[VAO] THE DA O TRONG BAI");
      return;
    }
    if (viTriTrong < 0) {
      Serial.println("[VAO] BAI XE DA DAY");
      return;
    }
    const String khoa = khoaThe(viTriTrong);
    if (db.putString(khoa.c_str(), uid) != uid.length()) {
      Serial.println("[DB] LOI LUU LUOT VAO | BARIE VAN DONG");
      return;
    }
  } else {
    if (viTriThe < 0) {
      Serial.println("[RA] THE CHUA VAO HOAC DA RA");
      return;
    }
    const String khoa = khoaThe(viTriThe);
    if (!db.remove(khoa.c_str())) {
      Serial.println("[DB] LOI LUU LUOT RA | BARIE VAN DONG");
      return;
    }
  }

  if (!ghiGocBarie(cong, GOC_MO)) {
    Serial.printf("[%s] DA LUU LUOT XE | LOI PWM KHI MO BARIE\n", cong.ten);
    return;
  }
  cong.dangMo = true;
  if (coiSanSang) {
    ++soTiengBipChoPhat;
  }
  Serial.printf("[%s] DA GHI NHAN | MO BARIE\n", cong.ten);
}

void chonAntenRfid(MFRC522* dauDoc) {
  static MFRC522* dangBat = nullptr;
  if (dauDoc == dangBat) {
    return;
  }
  if (dangBat != nullptr) {
    dangBat->PCD_AntennaOff();
  }
  dangBat = dauDoc;
  if (dangBat != nullptr) {
    dangBat->PCD_AntennaOn();
    delay(8);
  }
}

void moBarieKhanCap(Cong& cong) {
  cong.dangDemTrong = false;
  cong.soMauCoXe = 0;
  cong.coXe = false;
  if (!cong.servoSanSang || !ghiGocBarie(cong, GOC_MO)) {
    Serial.printf("[BAO CHAY] LOI MO BARIE %s\n", cong.ten);
    return;
  }
  cong.dangMo = true;
}

bool luuTrangThaiBaoChay(bool dangBat) {
  return dbSanSang && db.putBool(KHOA_BAO_CHAY, dangBat) > 0;
}

void inTinHieuCamBien() {
  Serial.print("[CHAN DOAN] ");
  for (size_t i = 0; i < sizeof(CHAN_CAM_BIEN_O_DO) / sizeof(CHAN_CAM_BIEN_O_DO[0]); ++i) {
    const uint8_t chan = CHAN_CAM_BIEN_O_DO[i];
    const int muc = digitalRead(chan);
    Serial.printf("P%u GPIO%d=%d [%s] | ", static_cast<unsigned int>(i + 1),
                  chan, muc, muc == MUC_O_DO_CO_XE ? "CO XE" : "TRONG");
  }
  Serial.printf("LUA GPIO%d=%d | BAO DONG=%s\n", CHAN_CAM_BIEN_LUA, digitalRead(CHAN_CAM_BIEN_LUA),
                baoChayDangBat ? "DANG BAT" : "TAT");
}

void capNhatBaoChay(unsigned long bayGio, int lenh) {
  const bool phatHienLua = digitalRead(CHAN_CAM_BIEN_LUA) == MUC_PHAT_HIEN_LUA;
  static bool mauLuaCu = phatHienLua;
  static unsigned long lucDoiMucLua = bayGio;

  if (phatHienLua != mauLuaCu) {
    mauLuaCu = phatHienLua;
    lucDoiMucLua = bayGio;
  }
  if (!baoChayDangBat && phatHienLua && bayGio - lucDoiMucLua >= THOI_GIAN_LOC_LUA_MS) {
    baoChayDangBat = true;
    lenhThuRfid = 0;
    capNhatCoi();
    chonAntenRfid(nullptr);
    if (!luuTrangThaiBaoChay(true)) {
      Serial.println("[BAO CHAY] LOI LUU TRANG THAI VAO FLASH");
    }
    moBarieKhanCap(congVao);
    moBarieKhanCap(congRa);
    Serial.println("[BAO CHAY] KHAN CAP | MO HAI BARIE | GUI T KHI HET BAO LUA");
    inTinHieuCamBien();
  }

  if (!baoChayDangBat || (lenh != 'T' && lenh != 't')) {
    return;
  }
  if (phatHienLua || bayGio - lucDoiMucLua < THOI_GIAN_LOC_LUA_MS) {
    Serial.println("[BAO CHAY] CAM BIEN CHUA ON DINH | GUI LAI T KHI HET BAO LUA");
    inTinHieuCamBien();
    return;
  }
  if (!luuTrangThaiBaoChay(false)) {
    Serial.println("[BAO CHAY] LOI LUU XAC NHAN | GIU BAO DONG");
    return;
  }

  baoChayDangBat = false;
  Serial.println("[BAO CHAY] ADMIN DA TAT | BARIE DONG KHI VUNG DO TRONG");
}

bool thuDocRfidQuaSerial(unsigned long bayGio, int lenh) {
  static unsigned long batDauThu = 0;
  if (lenh == 'V' || lenh == 'v' || lenh == 'R' || lenh == 'r') {
    lenhThuRfid = (lenh == 'V' || lenh == 'v') ? 'V' : 'R';
    const Cong& cong = lenhThuRfid == 'V' ? congVao : congRa;
    if (!cong.rfidSanSang) {
      Serial.printf("[TEST %s] RFID LOI KHOI TAO\n", cong.ten);
      lenhThuRfid = 0;
      return true;
    }
    batDauThu = bayGio;
    Serial.printf("[TEST %s] BAT RIENG ANTEN | AP THE TRONG 15 GIAY\n", cong.ten);
  }
  if (lenhThuRfid == 0) {
    return false;
  }

  const Cong& cong = lenhThuRfid == 'V' ? congVao : congRa;
  if (bayGio - batDauThu >= THOI_GIAN_THU_RFID_MS) {
    Serial.printf("[TEST %s] HET GIO | CHUA DOC DUOC UID\n", cong.ten);
    lenhThuRfid = 0;
    chonAntenRfid(nullptr);
    return true;
  }

  // Chi doc UID, khong thay doi du lieu the hay dieu khien barie.
  MFRC522& rfid = lenhThuRfid == 'V' ? rfidVao : rfidRa;
  chonAntenRfid(&rfid);
  const String uid = docUid(rfid);
  if (!uid.isEmpty()) {
    Serial.printf("[TEST %s] UID %s\n", cong.ten, uid.c_str());
    lenhThuRfid = 0;
    chonAntenRfid(nullptr);
  }
  return true;
}

void quetTheHaiCong(unsigned long bayGio) {
  static unsigned long batDauLuot = 0;
  static bool uuTienCongVao = true;
  if (dangChoBarieDongHet && bayGio - lanRaLenhDong >= THOI_GIAN_SERVO_DONG_MS) {
    dangChoBarieDongHet = false;
  }
  // Chi mot barie duoc mo. Cho servo ha xong truoc khi cap luot moi.
  if (congVao.dangMo || congRa.dangMo || dangChoBarieDongHet) {
    chonAntenRfid(nullptr);
    return;
  }
  const bool choVao = congVao.coXe && congVao.rfidSanSang;
  const bool choRa = congRa.coXe && congRa.rfidSanSang;
  if (choVao && choRa && bayGio - batDauLuot >= LUOT_QUET_RFID_MS) {
    batDauLuot = bayGio;
    uuTienCongVao = !uuTienCongVao;
  }
  if (choVao && (!choRa || uuTienCongVao)) {
    chonAntenRfid(&rfidVao);
    xuLyThe(congVao, rfidVao, true);
  } else if (choRa) {
    chonAntenRfid(&rfidRa);
    xuLyThe(congRa, rfidRa, false);
  } else {
    chonAntenRfid(nullptr);
  }
}

void setup() {
  pinMode(CHAN_CAM_BIEN_LUA, INPUT_PULLUP);
  for (uint8_t chan : CHAN_CAM_BIEN_O_DO) {
    pinMode(chan, INPUT_PULLUP);
  }
  Serial.begin(115200);
  delay(250);
  Serial.printf("[BOOT] ESP RESET REASON = %d\n", static_cast<int>(esp_reset_reason()));
  dbSanSang = db.begin(NVS_DANH_SACH_THE, false);
  Serial.println(dbSanSang ? "[DB] NVS SAN SANG" : "[DB] LOI MO BO NHO");
  baoChayDangBat = dbSanSang && db.getBool(KHOA_BAO_CHAY, false);
  if (baoChayDangBat) {
    Serial.println("[BAO CHAY] KHOI PHUC BAO DONG DA LUU TU LAN TRUOC");
  }
  if (!baoChayDangBat && digitalRead(CHAN_CAM_BIEN_LUA) == MUC_PHAT_HIEN_LUA) {
    delay(THOI_GIAN_LOC_LUA_MS);
    if (digitalRead(CHAN_CAM_BIEN_LUA) == MUC_PHAT_HIEN_LUA) {
      baoChayDangBat = true;
      if (!luuTrangThaiBaoChay(true)) {
        Serial.println("[BAO CHAY] LOI LUU TRANG THAI VAO FLASH");
      }
    }
  }
  coiSanSang = ledcAttach(CHAN_COI, TAN_SO_COI_HZ, SO_BIT_PWM_COI);
  if (coiSanSang) {
    ledcWrite(CHAN_COI, 0);
    capNhatCoi();
  } else {
    Serial.println("[COI] LOI CAU HINH PWM");
  }

  // begin(sck, miso, mosi, ss)
  khoiTaoRfid(congVao, rfidVao, driverVao, SPI.begin(6, 15, 7, 5));
  khoiTaoRfid(congRa, rfidRa, driverRa, spiRa.begin(42, 40, 41, 2));
  khoiTaoServo(congVao);
  khoiTaoServo(congRa);
  if (baoChayDangBat) {
    Serial.println("[BAO CHAY] DANG BAO DONG | GUI T KHI HET BAO LUA");
  }
  inTinHieuCamBien();
  Serial.println("TEST HAI CONG | Dua xe vao 2-9 cm roi quet the");
  Serial.println("[TEST RFID] Gui V de doc the cong vao, R de doc the cong ra");
  Serial.println("[CHAN DOAN] Gui D de xem tin hieu 4 o do va cam bien lua");
}

void loop() {
  static unsigned long lanDoCuoi = 0;
  static bool doCongVao = true;
  const unsigned long bayGio = millis();
  const int lenh = Serial.available() > 0 ? Serial.read() : -1;
  capNhatBaoChay(bayGio, lenh);
  if (lenh == 'D' || lenh == 'd') {
    inTinHieuCamBien();
  }
  if (baoChayDangBat) {
    delay(10);
    return;
  }
  // Hai cam bien phat luan phien de han che nhan nham xung cua nhau.
  if (bayGio - lanDoCuoi >= BUOC_DO_MS) {
    lanDoCuoi = bayGio;
    doVaCapNhatCong(doCongVao ? congVao : congRa);
    doCongVao = !doCongVao;
  }
  if (!thuDocRfidQuaSerial(bayGio, lenh)) {
    quetTheHaiCong(millis());
  }
  capNhatCoi();
  delay(10);
}
