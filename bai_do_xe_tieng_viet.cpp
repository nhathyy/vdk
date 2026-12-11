#include <Arduino.h>
#include <Adafruit_ILI9341.h>
#include <MFRC522DriverPinSimple.h>
#include <MFRC522DriverSPI.h>
#include <MFRC522v2.h>
#include <Preferences.h>
#include <SPI.h>

#include "tests/chan_o_do.h"
#include "phi_gui_xe.h"
#include <limits.h>

constexpr int CHAN_CAM_BIEN_LUA = 21;
constexpr int CHAN_LENH_COI = 9;
constexpr int SO_O_DO = 4;
constexpr int SO_MAU_XAC_NHAN_XE = 3;
constexpr unsigned long CHU_KY_DO_SIEU_AM_MS = 75;
constexpr unsigned long THOI_GIAN_CHO_XE_QUA_MS = 1500;
constexpr unsigned long THOI_GIAN_ON_DINH_BARIE_MS = 600;
constexpr unsigned long THOI_LUONG_LUOT_ANTEN_MS = 150;
constexpr unsigned long CHU_KY_DOC_THE_MS = 25;
constexpr unsigned long THOI_GIAN_NHAC_THE_MS = 500;
constexpr unsigned long CHU_KY_KIEM_TRA_RFID_MS = 3000;
constexpr unsigned long THOI_GIAN_THU_THE_MS = 15000;

Adafruit_ILI9341 manHinh(10, 11, 12, 13, -1);
SPIClass spiCongRa(HSPI);
const SPISettings cauHinhRfid(1000000, MSBFIRST, SPI_MODE0);

struct DauDocThe {
  DauDocThe(const char* ten, SPIClass& duongSpi, int chanSck, int chanMiso, int chanMosi, int chanCs, int chanReset)
      : ten(ten), duongSpi(duongSpi), chanSck(chanSck), chanMiso(chanMiso), chanMosi(chanMosi), chanCs(chanCs), chanReset(chanReset),
        chanChon(chanCs), giaoTiepSpi(chanChon, duongSpi, cauHinhRfid), chipRfid(giaoTiepSpi) {}

  const char* ten;
  SPIClass& duongSpi;
  int chanSck, chanMiso, chanMosi, chanCs, chanReset;
  MFRC522DriverPinSimple chanChon;
  MFRC522DriverSPI giaoTiepSpi;
  MFRC522 chipRfid;
  bool sanSang = false;
  unsigned long lucKiemTra = 0;
  unsigned long lucDocGanNhat = 0;
  String maTheDangAp;
  unsigned long lucThayThe = 0;
  bool daXuLy = false;
};

DauDocThe dauDocVao("VAO", SPI, 6, 15, 7, 5, 16);
DauDocThe dauDocRa("RA", spiCongRa, 42, 40, 41, 2, 39);
DauDocThe* dauDocDangBat = nullptr;
DauDocThe* dauDocDangThu = nullptr;
unsigned long lucBatDauThu = 0;

struct Cong {
  const char* ten;
  int chanServo, chanKich, chanEcho;
  bool sanSang = false;
  bool mo = false;
  bool dangChoXeQua = false;
  int soMauCoXe = 0;
  unsigned long lucBatDauTrong = 0;
  unsigned long lucInLog = 0;
};

Cong congVao("VAO", 4, 18, 17);
Cong congRa("RA", 1, 38, 47);
unsigned long lucDongCongGanNhat = 0;

struct TrangThaiODo {
  bool tinHieuTho = false;
  bool coXe = false;
  unsigned long lucDoiTinHieu = 0;
  unsigned long lucBatDauDo = 0;
  unsigned long soGiayHienThi = 0;
};

TrangThaiODo cacODo[SO_O_DO];
struct LuotGuiXe { String maThe; unsigned long lucVao = 0; };
LuotGuiXe cacLuotGui[SO_O_DO];
Preferences boNhoBaiXe;
Preferences boNhoBaoChay;
bool boNhoSanSang = false;
bool boNhoBaoChaySanSang = false;
bool dangBaoChay = false;
bool coiSanSang = false;
bool dangBip = false;
unsigned long lucBatDauBip = 0;
bool dangCanhBaoDoLech = false;
long doanhThu = 0;
String thongTinXeVuaRa;
int oGoiY = -1;
String thongBao = "SAN SANG DON XE";
bool canVeLaiBoCuc = true;
bool canVeLaiThongTin = true;
bool canVeLaiODo = true;

String khoaLuotGui(int chiSo) { return String("the_") + chiSo; }

void hienThongBao(const String& noiDung) {
  if (thongBao != noiDung) {
    thongBao = noiDung;
    canVeLaiThongTin = true;
  }
  Serial.println("[THONG BAO] " + noiDung);
}

bool xoaCacLuotGui() {
  bool daXoaHet = true;
  int soTheDaXoa = 0;
  for (int i = 0; i < SO_O_DO; ++i) {
    const String khoa = khoaLuotGui(i);
    if (boNhoBaiXe.isKey(khoa.c_str()) && !boNhoBaiXe.remove(khoa.c_str())) {
      daXoaHet = false;
      continue;
    }
    if (!cacLuotGui[i].maThe.isEmpty()) ++soTheDaXoa;
    cacLuotGui[i] = LuotGuiXe{};
  }
  oGoiY = -1;
  canVeLaiODo = canVeLaiThongTin = true;
  Serial.printf("[RFID] XOA CACHE THE | DA XOA=%d | %s\n", soTheDaXoa, daXoaHet ? "CON LAI=0" : "LOI XOA THE");
  return daXoaHet;
}

void napDuLieuDaLuu() {
  boNhoSanSang = boNhoBaiXe.begin("baidoxe", false);
  if (boNhoSanSang) {
    for (int i = 0; i < SO_O_DO; ++i) {
      const String khoa = khoaLuotGui(i);
      if (boNhoBaiXe.isKey(khoa.c_str())) cacLuotGui[i] = {boNhoBaiXe.getString(khoa.c_str()), millis()};
    }
    doanhThu = boNhoBaiXe.getLong("doanh_thu", 0);
    thongTinXeVuaRa = boNhoBaiXe.getString("xe_vua_ra", "CHUA CO DU LIEU");
    if (!boNhoBaiXe.isKey("uid_reset_v1")) {
      boNhoSanSang = xoaCacLuotGui() && boNhoBaiXe.putBool("uid_reset_v1", true) > 0;
      if (!boNhoSanSang) Serial.println("[DB] LOI XOA CACHE THE KHI NANG CAP");
    }
  } else {
    Serial.println("[DB] LOI MO BO NHO BAI XE");
  }
  boNhoBaoChaySanSang = boNhoBaoChay.begin("test-cong-vao", false);
  dangBaoChay = boNhoBaoChaySanSang && boNhoBaoChay.getBool("bao_chay", false);
}

bool dieuKhienBarie(Cong& cong, bool mo) {
  // Cùng xung PWM với bản test servo: 0° mở, 90° đóng, 50 Hz.
  const uint32_t doRongXungUs = mo ? 500 : 1450;
  const uint32_t mucPwm = (doRongXungUs * (1UL << 14) + 10000) / 20000;
  if (!cong.sanSang || !ledcWrite(cong.chanServo, mucPwm)) {
    Serial.printf("[%s] LOI PWM GPIO%d\n", cong.ten, cong.chanServo);
    return false;
  }
  cong.mo = mo;
  cong.dangChoXeQua = false;
  if (!mo) lucDongCongGanNhat = millis();
  canVeLaiThongTin = true;
  Serial.printf("[%s] %s BARIE | PWM GPIO%d\n", cong.ten, mo ? "DA PHAT LENH MO" : "DONG", cong.chanServo);
  return true;
}

void khoiTaoCong(Cong& cong) {
  pinMode(cong.chanKich, OUTPUT);
  digitalWrite(cong.chanKich, LOW);
  pinMode(cong.chanEcho, INPUT);
  cong.sanSang = ledcAttach(cong.chanServo, 50, 14);
  cong.sanSang = dieuKhienBarie(cong, dangBaoChay);
}

void doXeTaiCong(Cong& cong) {
  digitalWrite(cong.chanKich, HIGH);
  delayMicroseconds(10);
  digitalWrite(cong.chanKich, LOW);
  const unsigned long thoiGianEchoUs = pulseIn(cong.chanEcho, HIGH, 25000);
  const float khoangCachCm = thoiGianEchoUs * 0.0343f / 2;
  const bool trongVungQuet = khoangCachCm >= 2.0f && khoangCachCm <= 9.0f;
  cong.soMauCoXe = trongVungQuet ? min(cong.soMauCoXe + 1, SO_MAU_XAC_NHAN_XE) : 0;
  const unsigned long bayGio = millis();
  if (bayGio - cong.lucInLog >= 500) {
    cong.lucInLog = bayGio;
    if (thoiGianEchoUs == 0) Serial.printf("[%s] KHONG CO ECHO\n", cong.ten);
    else Serial.printf("[%s] %.1f cm | %s\n", cong.ten, khoangCachCm,
                       cong.soMauCoXe == SO_MAU_XAC_NHAN_XE ? "CO XE" : trongVungQuet ? "DANG XAC NHAN CO XE" : "NGOAI VUNG QUET");
  }
  if (!cong.mo || (thoiGianEchoUs != 0 && khoangCachCm <= 9.0f)) {
    cong.dangChoXeQua = false;
  } else if (!cong.dangChoXeQua) {
    cong.dangChoXeQua = true;
    cong.lucBatDauTrong = bayGio;
  } else if (bayGio - cong.lucBatDauTrong >= THOI_GIAN_CHO_XE_QUA_MS && dieuKhienBarie(cong, false)) {
    hienThongBao(&cong == &congVao ? "XE DA VAO - DONG CONG" : "XE DA RA - DONG CONG");
  }
}

void capNhatSieuAm() {
  static unsigned long lucDoGanNhat = 0;
  static bool denLuotCongVao = true;
  const unsigned long bayGio = millis();
  if (bayGio - lucDoGanNhat < CHU_KY_DO_SIEU_AM_MS) return;
  lucDoGanNhat = bayGio;
  doXeTaiCong(denLuotCongVao ? congVao : congRa);
  denLuotCongVao = !denLuotCongVao;
}

void chonDauDoc(DauDocThe* dauDoc) {
  if (dauDocDangBat == dauDoc) return;
  if (dauDocDangBat) dauDocDangBat->chipRfid.PCD_AntennaOff();
  dauDocDangBat = dauDoc;
  if (dauDoc) {
    dauDoc->chipRfid.PCD_AntennaOn();
    delay(8);
  }
}

bool kiemTraDauDoc(DauDocThe& dauDoc) {
  using ThanhGhi = MFRC522::PCD_Register;
  const unsigned int phienBan = dauDoc.giaoTiepSpi.PCD_ReadRegister(ThanhGhi::VersionReg);
  const unsigned int doRongDieuChe = dauDoc.giaoTiepSpi.PCD_ReadRegister(ThanhGhi::ModWidthReg);
  const unsigned int boChiaTan = dauDoc.giaoTiepSpi.PCD_ReadRegister(ThanhGhi::TPrescalerReg);
  const unsigned int trangThaiAnten = dauDoc.giaoTiepSpi.PCD_ReadRegister(ThanhGhi::TxControlReg);
  const bool hopLe = phienBan != 0x00 && phienBan != 0xff && doRongDieuChe == 0x26 && boChiaTan == 0xa9 && (trangThaiAnten & 3) == 3;
  Serial.printf("[RFID %s] RC522=0x%02X | %s\n", dauDoc.ten, phienBan, hopLe ? "SAN SANG" : "LOI SPI HOAC ANTEN");
  dauDoc.lucKiemTra = millis();
  return hopLe;
}

void khoiTaoDauDoc(DauDocThe& dauDoc) {
  dauDoc.lucKiemTra = millis();
  if (!dauDoc.duongSpi.begin(dauDoc.chanSck, dauDoc.chanMiso, dauDoc.chanMosi, dauDoc.chanCs)) {
    dauDoc.sanSang = false;
    Serial.printf("[RFID %s] LOI KHOI TAO SPI\n", dauDoc.ten);
    return;
  }
  pinMode(dauDoc.chanReset, OUTPUT);
  digitalWrite(dauDoc.chanReset, LOW);
  delay(2);
  digitalWrite(dauDoc.chanReset, HIGH);
  delay(50);
  dauDoc.chipRfid.PCD_Init();
  dauDoc.sanSang = kiemTraDauDoc(dauDoc);
  dauDoc.chipRfid.PCD_AntennaOff();
}

String docMaTheDangAp(DauDocThe& dauDoc) {
  // WUPA cho phép đọc lại thẻ đang giữ tại đầu đọc sau PICC_HaltA.
  byte phanHoi[2];
  byte doDai = sizeof(phanHoi);
  const auto ketQua = dauDoc.chipRfid.PICC_WakeupA(phanHoi, &doDai);
  if ((ketQua != decltype(ketQua)::STATUS_OK && ketQua != decltype(ketQua)::STATUS_COLLISION) ||
      !dauDoc.chipRfid.PICC_ReadCardSerial()) return String();
  char maThe[21] = {};
  const char bangChuSoHex[] = "0123456789ABCDEF";
  for (byte i = 0; i < dauDoc.chipRfid.uid.size && i < 10; ++i) {
    const byte giaTriByte = dauDoc.chipRfid.uid.uidByte[i];
    maThe[2 * i] = bangChuSoHex[giaTriByte >> 4];
    maThe[2 * i + 1] = bangChuSoHex[giaTriByte & 15];
  }
  dauDoc.chipRfid.PICC_HaltA();
  dauDoc.chipRfid.PCD_StopCrypto1();
  return String(maThe);
}

bool haiCongSanSang() {
  return !congVao.mo && !congRa.mo && millis() - lucDongCongGanNhat >= THOI_GIAN_ON_DINH_BARIE_MS;
}

int timLuotGui(const String& maThe) {
  for (int i = 0; i < SO_O_DO; ++i) if (cacLuotGui[i].maThe == maThe) return i;
  return -1;
}

int timOTrongDauTien() {
  for (int i = 0; i < SO_O_DO; ++i) if (!cacODo[i].coXe) return i;
  return -1;
}

void phatTiengBip() {
  if (!coiSanSang || dangBaoChay) return;
  ledcWrite(CHAN_LENH_COI, 512);
  lucBatDauBip = millis();
  dangBip = true;
}

void xuLyXeVao(const String& maThe) {
  if (timLuotGui(maThe) >= 0) return hienThongBao("THE DA O TRONG BAI!");
  const int chiSo = timLuotGui("");
  const int oTrong = timOTrongDauTien();
  if (chiSo < 0 || oTrong < 0) return hienThongBao("BAI XE DA DAY");
  const String khoa = khoaLuotGui(chiSo);
  if (boNhoBaiXe.putString(khoa.c_str(), maThe) != maThe.length()) {
    Serial.println("[DB] LOI LUU LUOT VAO");
    return hienThongBao("LOI LUU LUOT VAO");
  }
  if (!dieuKhienBarie(congVao, true)) {
    if (!boNhoBaiXe.remove(khoa.c_str())) {
      cacLuotGui[chiSo] = {maThe, millis()};
      Serial.println("[DB] LOI XOA THE DANG GUI");
    }
    return hienThongBao("LOI MO CONG VAO");
  }
  cacLuotGui[chiSo] = {maThe, millis()};
  oGoiY = oTrong;
  canVeLaiODo = true;
  phatTiengBip();
  Serial.printf("[LUOT XE] VAO UID=%s\n", maThe.c_str());
  hienThongBao("MO CONG VAO -> O P" + String(oTrong + 1));
}

void xuLyXeRa(const String& maThe) {
  const int chiSo = timLuotGui(maThe);
  if (chiSo < 0) return hienThongBao("THE CHUA VAO BAI!");
  const LuotGuiXe luotGui = cacLuotGui[chiSo];
  const String khoa = khoaLuotGui(chiSo);
  if (!boNhoBaiXe.remove(khoa.c_str())) {
    Serial.println("[DB] LOI XOA THE DANG GUI");
    return hienThongBao("LOI LUU LUOT RA");
  }
  if (!dieuKhienBarie(congRa, true)) {
    if (boNhoBaiXe.putString(khoa.c_str(), luotGui.maThe) != luotGui.maThe.length()) {
      cacLuotGui[chiSo] = LuotGuiXe{};
      Serial.println("[DB] LOI KHOI PHUC LUOT RA");
    }
    return hienThongBao("LOI MO CONG RA");
  }
  cacLuotGui[chiSo] = LuotGuiXe{};
  const unsigned long soGiayGui = (millis() - luotGui.lucVao) / 1000;
  const unsigned long phiGuiXe = tinhPhiGuiXe(soGiayGui);
  thongTinXeVuaRa = "#" + maThe.substring(maThe.length() - 4) + " | " + String(soGiayGui) + "S | " + String(phiGuiXe) + "D";
  doanhThu = static_cast<long>(min(int64_t(LONG_MAX), int64_t(doanhThu) + int64_t(phiGuiXe)));
  const bool daLuuLichSu = boNhoBaiXe.putString("xe_vua_ra", thongTinXeVuaRa) == thongTinXeVuaRa.length();
  const bool daLuuDoanhThu = boNhoBaiXe.putLong("doanh_thu", doanhThu) == sizeof(long);
  if (!daLuuLichSu || !daLuuDoanhThu) Serial.println("[DB] LOI LUU LICH SU HOAC DOANH THU");
  phatTiengBip();
  Serial.printf("[LUOT XE] RA UID=%s PHI=%lu\n", maThe.c_str(), phiGuiXe);
  hienThongBao("PHI: " + String(phiGuiXe) + " DONG");
}

void capNhatDauDoc() {
  const unsigned long bayGio = millis();
  if (dauDocDangThu && bayGio - lucBatDauThu >= THOI_GIAN_THU_THE_MS) {
    Serial.printf("[TEST %s] HET GIO\n", dauDocDangThu->ten);
    dauDocDangThu = nullptr;
  }
  if (!dauDocDangThu && haiCongSanSang() && !dauDocRa.sanSang && bayGio - dauDocRa.lucKiemTra >= CHU_KY_KIEM_TRA_RFID_MS) {
    chonDauDoc(nullptr);
    Serial.println("[RFID RA] THU KHOI TAO LAI");
    khoiTaoDauDoc(dauDocRa);
  }
  const bool canQuetCongVao = dauDocVao.sanSang && congVao.sanSang &&
                              congVao.soMauCoXe >= SO_MAU_XAC_NHAN_XE && haiCongSanSang();
  DauDocThe* dauDocDuocChon = dauDocDangThu;
  if (!dauDocDuocChon && canQuetCongVao && (!dauDocRa.sanSang || (bayGio / THOI_LUONG_LUOT_ANTEN_MS) % 2 == 0)) {
    dauDocDuocChon = &dauDocVao;
  } else if (!dauDocDuocChon && dauDocRa.sanSang) {
    dauDocDuocChon = &dauDocRa;
  }
  chonDauDoc(dauDocDuocChon);
  if (!dauDocDuocChon) return;

  DauDocThe& dauDoc = *dauDocDuocChon;
  if (&dauDoc == &dauDocRa && bayGio - dauDoc.lucKiemTra >= CHU_KY_KIEM_TRA_RFID_MS && !kiemTraDauDoc(dauDoc)) {
    dauDoc.sanSang = false;
    dauDocDangThu = nullptr;
    chonDauDoc(nullptr);
    return;
  }
  if (bayGio - dauDoc.lucDocGanNhat < CHU_KY_DOC_THE_MS) return;
  dauDoc.lucDocGanNhat = bayGio;
  const String maThe = docMaTheDangAp(dauDoc);
  if (maThe.isEmpty()) {
    if (bayGio - dauDoc.lucThayThe >= THOI_GIAN_NHAC_THE_MS) dauDoc.maTheDangAp = "";
    return;
  }
  dauDoc.lucThayThe = bayGio;
  if (dauDocDangThu) {
    Serial.printf("[TEST %s] UID %s\n", dauDoc.ten, maThe.c_str());
    dauDoc.maTheDangAp = maThe;
    dauDoc.daXuLy = true;
    dauDocDangThu = nullptr;
    return;
  }
  const bool lanDocDau = dauDoc.maTheDangAp != maThe;
  if (lanDocDau) {
    dauDoc.maTheDangAp = maThe;
    dauDoc.daXuLy = false;
    Serial.printf("[RFID %s] UID = %s\n", dauDoc.ten, maThe.c_str());
  }
  if (dauDoc.daXuLy) return;
  const bool laCongVao = &dauDoc == &dauDocVao;
  const Cong& cong = laCongVao ? congVao : congRa;
  const char* lyDoCho = !boNhoSanSang ? "BO NHO CHUA SAN SANG" :
                        !cong.sanSang ? "SERVO CHUA SAN SANG" :
                        !haiCongSanSang() ? "DANG CHO BARIE DONG" :
                        cong.soMauCoXe < SO_MAU_XAC_NHAN_XE ? "CHUA XAC NHAN XE" : nullptr;
  if (lyDoCho) {
    if (lanDocDau) Serial.printf("[RFID %s] CHI DOC UID | %s\n", dauDoc.ten, lyDoCho);
    return;
  }
  dauDoc.daXuLy = true;
  if (laCongVao) xuLyXeVao(maThe);
  else xuLyXeRa(maThe);
}

void datTinHieuCoi(bool baoChay) {
  dangBip = false;
  if (!coiSanSang) return;
  ledcWrite(CHAN_LENH_COI, 0);
  if (!ledcChangeFrequency(CHAN_LENH_COI, baoChay ? 1000 : 2200, 10) ||
      (baoChay && !ledcWrite(CHAN_LENH_COI, 512))) Serial.println("[COI] LOI PHAT TIN HIEU GPIO9");
}

void capNhatBaoChay(bool xacNhanTat) {
  const bool phatHienLua = digitalRead(CHAN_CAM_BIEN_LUA) == LOW;
  const unsigned long bayGio = millis();
  static bool tinHieuTruoc = phatHienLua;
  static unsigned long lucDoiMuc = bayGio;
  if (phatHienLua != tinHieuTruoc) { tinHieuTruoc = phatHienLua; lucDoiMuc = bayGio; }
  const bool onDinh = bayGio - lucDoiMuc >= 100;
  if (!dangBaoChay && onDinh && phatHienLua) {
    dangBaoChay = canVeLaiBoCuc = true;
    dauDocDangThu = nullptr;
    chonDauDoc(nullptr);
    datTinHieuCoi(true);
    dieuKhienBarie(congVao, true);
    dieuKhienBarie(congRa, true);
    if (!boNhoBaoChaySanSang || !boNhoBaoChay.putBool("bao_chay", true)) Serial.println("[BAO CHAY] LOI LUU TRANG THAI");
    Serial.println("[BAO CHAY] MO HAI CONG | GUI T KHI HET BAO LUA");
  }
  if (!dangBaoChay || !xacNhanTat) return;
  if (phatHienLua || !onDinh) {
    Serial.println("[BAO CHAY] CAM BIEN CHUA ON DINH | GUI LAI T");
  } else if (!boNhoBaoChaySanSang || !boNhoBaoChay.putBool("bao_chay", false)) {
    Serial.println("[BAO CHAY] LOI LUU XAC NHAN");
  } else {
    dangBaoChay = false;
    datTinHieuCoi(false);
    congVao.soMauCoXe = congRa.soMauCoXe = 0;
    congVao.dangChoXeQua = congRa.dangChoXeQua = false;
    canVeLaiBoCuc = true;
    hienThongBao("AN TOAN - SAN SANG");
    Serial.println("[BAO CHAY] ADMIN DA TAT");
  }
}

void capNhatODo() {
  const unsigned long bayGio = millis();
  int soOCoXe = 0;
  for (int i = 0; i < SO_O_DO; ++i) {
    TrangThaiODo& oDo = cacODo[i];
    const bool tinHieuTho = digitalRead(CHAN_CAM_BIEN_O_DO[i]) == MUC_O_DO_CO_XE;
    if (tinHieuTho != oDo.tinHieuTho) { oDo.tinHieuTho = tinHieuTho; oDo.lucDoiTinHieu = bayGio; }
    if (tinHieuTho != oDo.coXe && bayGio - oDo.lucDoiTinHieu >= 500) {
      oDo.coXe = tinHieuTho;
      oDo.lucBatDauDo = bayGio;
      oDo.soGiayHienThi = 0;
      if (oGoiY == i && tinHieuTho) oGoiY = -1;
      canVeLaiODo = canVeLaiThongTin = true;
    }
    if (oDo.coXe && (bayGio - oDo.lucBatDauDo) / 1000 != oDo.soGiayHienThi) {
      oDo.soGiayHienThi = (bayGio - oDo.lucBatDauDo) / 1000;
      canVeLaiODo = true;
    }
    if (oDo.coXe) ++soOCoXe;
  }
  int soLuotDangGui = 0;
  for (const auto& luotGui : cacLuotGui) if (!luotGui.maThe.isEmpty()) ++soLuotDangGui;
  static bool lechSoXe = false;
  static unsigned long lucBatDauLech = 0;
  const bool hienTaiBiLech = soOCoXe > soLuotDangGui;
  if (hienTaiBiLech != lechSoXe) {
    lechSoXe = hienTaiBiLech;
    lucBatDauLech = bayGio;
  }
  const bool canCanhBao = lechSoXe && bayGio - lucBatDauLech >= 2000;
  if (canCanhBao != dangCanhBaoDoLech) {
    dangCanhBaoDoLech = canCanhBao;
    canVeLaiThongTin = true;
    if (canCanhBao) Serial.println("[THONG BAO] CANH BAO: DO LECH O!");
  }
}

void veChu(int x, int y, int coChu, uint16_t mauChu, const String& noiDung) {
  manHinh.setCursor(x, y);
  manHinh.setTextSize(coChu);
  manHinh.setTextColor(mauChu);
  manHinh.print(noiDung);
}

void veManHinh() {
  if (canVeLaiBoCuc) {
    canVeLaiBoCuc = false;
    manHinh.fillScreen(dangBaoChay ? ILI9341_RED : 0xF7BE);
    if (dangBaoChay) {
      manHinh.drawRect(6, 6, 308, 228, ILI9341_WHITE);
      veChu(32, 48, 3, ILI9341_WHITE, "CANH BAO CHAY!");
      veChu(30, 114, 2, ILI9341_WHITE, "MO TOAN BO 2 CONG");
      return;
    }
    manHinh.fillRect(0, 0, 320, 34, 0x039B);
    veChu(12, 9, 2, ILI9341_WHITE, "BAI GIU XE THONG MINH");
    canVeLaiThongTin = canVeLaiODo = true;
  }
  if (dangBaoChay) return;
  if (canVeLaiODo) {
    canVeLaiODo = false;
    for (int i = 0; i < SO_O_DO; ++i) {
      const int x = 12 + i * 75;
      const bool duocGoiY = oGoiY == i && !cacODo[i].coXe;
      const uint16_t mauNen = cacODo[i].coXe ? 0xFECD : duocGoiY ? 0xFFF0 : 0xD7F6;
      manHinh.fillRoundRect(x, 44, 71, 88, 8, mauNen);
      veChu(x + 23, 54, 2, ILI9341_BLACK, "P" + String(i + 1));
      veChu(x + 14, 82, 1, ILI9341_BLACK, cacODo[i].coXe ? "CO XE" : duocGoiY ? "MOI VAO" : "TRONG");
      if (cacODo[i].coXe) veChu(x + 12, 100, 2, ILI9341_BLACK, String(cacODo[i].soGiayHienThi) + "s");
    }
  }
  if (canVeLaiThongTin) {
    canVeLaiThongTin = false;
    int soOTrong = 0;
    for (const auto& oDo : cacODo) if (!oDo.coXe) ++soOTrong;
    manHinh.fillRect(12, 140, 296, 92, ILI9341_WHITE);
    veChu(16, 148, 2, dangCanhBaoDoLech ? ILI9341_ORANGE : 0x039B,
           dangCanhBaoDoLech ? String("CANH BAO: DO LECH O!") : thongBao);
    veChu(16, 178, 1, ILI9341_BLACK, "XE VUA RA: " + thongTinXeVuaRa);
    veChu(16, 204, 1, ILI9341_BLACK, "TRONG: " + String(soOTrong) + " | VAO: " + (congVao.mo ? "MO" : "DONG") +
                                    " | RA: " + (congRa.mo ? "MO" : "DONG"));
    veChu(16, 218, 1, ILI9341_BLACK, "DOANH THU: " + String(doanhThu) + " DONG");
  }
}

String docLenh() {
  static String boDem;
  static unsigned long lucNhanKyTuCuoi = 0;
  bool hetDong = false;
  while (Serial.available()) {
    const int kyTu = Serial.read();
    if (kyTu == '\r' || kyTu == '\n') {
      hetDong = true;
      break;
    }
    if (boDem.length() < 16) boDem += static_cast<char>(toupper(kyTu));
    lucNhanKyTuCuoi = millis();
  }
  if (boDem.isEmpty() || (!hetDong && millis() - lucNhanKyTuCuoi < 100)) return String();
  const String lenh = boDem;
  boDem = "";
  return lenh;
}

void xuLyLenh(const String& lenh) {
  if (lenh == "D") {
    for (int i = 0; i < SO_O_DO; ++i) Serial.printf("P%d GPIO%d=%d | ", i + 1, CHAN_CAM_BIEN_O_DO[i], digitalRead(CHAN_CAM_BIEN_O_DO[i]));
    Serial.printf("LUA GPIO21=%d | BAO DONG=%s\n", digitalRead(CHAN_CAM_BIEN_LUA), dangBaoChay ? "DANG BAT" : "TAT");
    Serial.printf("[CHAN DOAN CONG] BARIE VAO=%s RA=%s | MAU CO XE VAO=%d RA=%d | ANTEN=%s\n",
                  congVao.mo ? "MO" : "DONG", congRa.mo ? "MO" : "DONG", congVao.soMauCoXe, congRa.soMauCoXe,
                  dauDocDangBat ? dauDocDangBat->ten : "TAT");
  }
  if (dangBaoChay) return;
  if (lenh == "XOA_THE") {
    if (!boNhoSanSang || !haiCongSanSang()) return hienThongBao("DOI HAI BARIE DONG");
    dauDocDangThu = nullptr;
    hienThongBao(xoaCacLuotGui() ? "DA XOA CACHE THE" : "LOI XOA CACHE THE");
  } else if (lenh == "R" || lenh == "V") {
    DauDocThe& dauDoc = lenh == "R" ? dauDocRa : dauDocVao;
    if (!dauDoc.sanSang && haiCongSanSang()) { chonDauDoc(nullptr); khoiTaoDauDoc(dauDoc); }
    if (!dauDoc.sanSang) { Serial.printf("[TEST %s] DAU DOC CHUA SAN SANG\n", dauDoc.ten); return; }
    dauDocDangThu = &dauDoc;
    lucBatDauThu = millis();
    Serial.printf("[TEST %s] AP THE TRONG 15 GIAY\n", dauDoc.ten);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(CHAN_CAM_BIEN_LUA, INPUT_PULLUP);
  delay(200);
  Serial.println("[BAI DO XE] FIRMWARE MOI | RFID RA TU QUET | D, V, R, T, XOA_THE");
  napDuLieuDaLuu();
  if (!dangBaoChay && digitalRead(CHAN_CAM_BIEN_LUA) == LOW) {
    delay(100);
    dangBaoChay = digitalRead(CHAN_CAM_BIEN_LUA) == LOW;
    if (dangBaoChay && (!boNhoBaoChaySanSang || !boNhoBaoChay.putBool("bao_chay", true))) Serial.println("[BAO CHAY] LOI LUU TRANG THAI");
  }
  coiSanSang = ledcAttach(CHAN_LENH_COI, 2200, 10);
  if (!coiSanSang) Serial.println("[COI] LOI CAU HINH PWM GPIO9");
  datTinHieuCoi(dangBaoChay);
  khoiTaoCong(congVao);
  if (!dangBaoChay && congVao.sanSang) delay(500);
  khoiTaoCong(congRa);
  if (dangBaoChay) Serial.println("[BAO CHAY] MO HAI CONG | GUI T KHI HET BAO LUA");
  for (const int chan : CHAN_CAM_BIEN_O_DO) pinMode(chan, INPUT_PULLUP);
  khoiTaoDauDoc(dauDocVao);
  khoiTaoDauDoc(dauDocRa);
  manHinh.begin();
  manHinh.setRotation(1);
  manHinh.setTextWrap(false);
  veManHinh();
}

void loop() {
  const String lenh = docLenh();
  capNhatBaoChay(lenh == "T");
  xuLyLenh(lenh);
  if (!dangBaoChay) {
    if (dangBip && millis() - lucBatDauBip >= 150) {
      ledcWrite(CHAN_LENH_COI, 0);
      dangBip = false;
    }
    capNhatSieuAm();
    capNhatODo();
    capNhatDauDoc();
  }
  veManHinh();
  delay(1);
}
