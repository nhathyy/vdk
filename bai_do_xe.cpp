/**
 * ============================================================================
 * DỰ ÁN: HỆ THỐNG BÃI ĐỖ XE THÔNG MINH (SMART PARKING SYSTEM)
 * ============================================================================
 */

#include <Arduino.h>
#include <SPI.h>
#include <Preferences.h>
#include <MFRC522DriverPinSimple.h>
#include <MFRC522DriverSPI.h>
#include <MFRC522v2.h>
#include "tests/chan_o_do.h"
#include "tests/du_lieu_the.h"
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>

// ============================================================================
// PHẦN A: KHAI BÁO CHÂN CẮM PHẦN CỨNG
// ============================================================================

// TFT dùng SPI phần mềm. Chân RESET nối 3V3.
constexpr int TFT_CS = 10, TFT_DC = 11, TFT_MOSI = 12, TFT_SCK = 13, TFT_RST = -1;
constexpr int RFID_SS_VAO = 5, RFID_SCK_VAO = 6, RFID_MISO_VAO = 15, RFID_MOSI_VAO = 7, RFID_RST_VAO = 16;
constexpr int RFID_SS_RA = 2, RFID_SCK_RA = 42, RFID_MISO_RA = 40, RFID_MOSI_RA = 41, RFID_RST_RA = 39;
constexpr int CHAN_DONG_CO_CONG_VAO = 4, CHAN_DONG_CO_CONG_RA = 1;
constexpr int CHAN_COI_BAO_DONG = 9;
constexpr int CHAN_PHAT_XUNG_SIEU_AM_CONG_VAO = 18, CHAN_THU_XUNG_SIEU_AM_CONG_VAO = 17;
constexpr int CHAN_PHAT_XUNG_SIEU_AM_CONG_RA = 38, CHAN_THU_XUNG_SIEU_AM_CONG_RA = 47;
constexpr int CHAN_CAM_BIEN_BAO_CHAY = 21;
constexpr int TONG_SO_O_DO_XE = sizeof(CHAN_CAM_BIEN_O_DO) / sizeof(CHAN_CAM_BIEN_O_DO[0]);

// ============================================================================
// PHẦN B: KHAI BÁO TOÀN BỘ HẰNG SỐ CẤU HÌNH HOẠT ĐỘNG (NHÓM TỰ CHỈNH THEO MÔ HÌNH)
// ============================================================================

// 1. Cấu hình góc quay thanh chắn Barie (Đơn vị: độ và micro-giây)
const int GOC_THANH_CHAN_DONG                     = 90;     // Góc đóng thanh chắn theo mô hình
const int GOC_THANH_CHAN_MO                       = 0;      // Góc mở thanh chắn theo mô hình
const int DO_RONG_XUNG_DONG_CO_TOI_THIEU_MICRO_GIAY = 500;  // Xung tối thiểu giúp Servo quay đủ góc
const int DO_RONG_XUNG_DONG_CO_TOI_DA_MICRO_GIAY    = 2400; // Xung tối đa giúp Servo không bị rung
const unsigned long TRE_DONG_THANH_CHAN_KHOI_DONG_MILI_GIAY = 500; // Giãn cách đóng 2 cổng chống sụt áp

// Thông số của demo test-hai-cong.
constexpr float KHOANG_CACH_MIN_CM = 2.0f;
constexpr float KHOANG_CACH_MAX_CM = 9.0f;
constexpr unsigned long BUOC_DO_MS = 75;
constexpr unsigned long ECHO_TIMEOUT_US = 25000;
constexpr uint8_t SO_MAU_XAC_NHAN_CO_XE = 3;
constexpr unsigned long THOI_GIAN_TRONG_MS = 1500;
constexpr unsigned long THOI_GIAN_SERVO_DONG_MS = 600;
constexpr unsigned long THOI_GIAN_THU_RFID_MS = 15000;
constexpr unsigned long LUOT_QUET_RFID_MS = 150;
constexpr unsigned long BUOC_QUET_RFID_RA_MS = 25;
constexpr unsigned long KIEM_TRA_RFID_RA_MS = 3000;
constexpr unsigned long THOI_GIAN_BIP_MS = 150;
constexpr unsigned long KHOANG_NGHI_BIP_MS = 70;

// 3. Cấu hình cảm biến hồng ngoại tại 4 ô đỗ và cảnh báo bất thường
const unsigned long TRE_CHONG_NHIEU_HONG_NGOAI_MILI_GIAY = 500;   // Xe dừng trên 0.5 giây mới tính có xe
const unsigned long TRE_CANH_BAO_DO_LECH_O_MILI_GIAY     = 2000;  // Đỗ chèn 2 ô quá 2 giây sẽ báo động
const unsigned long CHU_KY_NHAC_CANH_BAO_MILI_GIAY       = 10000; // Nhắc còi cảnh báo mỗi 10 giây



// 5. Cấu hình bảng giá tính tiền gửi xe tự động (Đơn vị: giây và đồng)
const unsigned long THOI_GIAN_MIEN_PHI_GUI_XE_GIAY        = 5;     // Gửi <= 5 giây thì miễn phí (0 đồng)
const unsigned long CHU_KY_TINH_TIEN_GIAY                 = 10;    // Cứ mỗi 10 giây tính 1 chu kỳ tiền
const long          DON_GIA_MOT_CHU_KY_DONG               = 5000;  // Mỗi chu kỳ có giá 5.000 đồng

// 6. Cấu hình cảm biến báo cháy khẩn cấp (Đơn vị: mili-giây)
const int           MUC_TIN_HIEU_BAO_CHAY                 = LOW;   // LOW (0) là phát hiện ngọn lửa
const unsigned long TRE_XAC_NHAN_BAO_CHAY_MILI_GIAY       = 100;   // Lửa cháy liên tục > 0.1s mới hú còi

// 8. Cấu hình màn hình TFT ILI9341 và bảng màu giao diện nền sáng (Light Mode - RGB565)
const long          TOC_DO_TRUYEN_CONG_MAY_TINH           = 115200;
const int           HUONG_XOAY_MAN_HINH                   = 1;     // 1: Ngang chuẩn | 3: Ngang lật 180 độ
const char*         TEN_VUNG_LUU_TRU_FLASH                = "baidoxe";

const unsigned int  MAU_NEN_TONG_THE                      = 0xF7BE; // Xám trắng dịu mắt
const unsigned int  MAU_THANH_TIEU_DE                     = 0x039B; // Xanh dương đậm hiện đại
const unsigned int  MAU_KHUNG_TRANG                       = 0xFFFF; // Trắng tinh
const unsigned int  MAU_VIEN_KHUNG_NHE                    = 0xCE79; // Xám nhạt kẻ đường phân cách
const unsigned int  MAU_CHU_DEN_DAM                       = 0x18E3; // Đen xám dễ đọc
const unsigned int  MAU_CHU_XAM_PHU                       = 0x5AEB; // Xám đậm cho dòng thông tin phụ
const unsigned int  MAU_CHU_TRANG                         = 0xFFFF; // Trắng

const unsigned int  MAU_NEN_O_TRONG                       = 0xD7F6; // Xanh lá nhạt (Ô trống)
const unsigned int  MAU_VIEN_O_TRONG                      = 0x0568; // Xanh lá đậm
const unsigned int  MAU_NEN_O_GOI_Y                       = 0xFFF0; // Vàng kem (Ô gợi ý mời vào)
const unsigned int  MAU_VIEN_O_GOI_Y                      = 0xFD20; // Cam đậm
const unsigned int  MAU_NEN_O_CO_XE                       = 0xFECD; // Đỏ hồng nhạt (Ô đã có xe)
const unsigned int  MAU_VIEN_O_CO_XE                      = 0xD8A7; // Đỏ đậm
const unsigned int  MAU_MAN_HINH_BAO_CHAY                 = 0xF800; // Đỏ tươi cảnh báo khẩn cấp



// ============================================================================
// PHẦN C: KHAI BÁO ĐỐI TƯỢNG PHẦN CỨNG VÀ BIẾN TRẠNG THÁI TOÀN CỤC
// ============================================================================

Adafruit_ILI9341 manHinh(TFT_CS, TFT_DC, TFT_MOSI, TFT_SCK, TFT_RST);
SPIClass spiRa(HSPI);
MFRC522DriverPinSimple ssVao(RFID_SS_VAO);
MFRC522DriverPinSimple ssRa(RFID_SS_RA);
const SPISettings cauHinhRfid(1000000, MSBFIRST, SPI_MODE0);
MFRC522DriverSPI driverVao(ssVao, SPI, cauHinhRfid);
MFRC522DriverSPI driverRa(ssRa, spiRa, cauHinhRfid);
MFRC522 dauDocTheVao(driverVao);
MFRC522 dauDocTheRa(driverRa);
MFRC522* antenDangBat = nullptr;
bool rfidVaoSanSang = false;
bool rfidRaSanSang = false;
bool servoVaoSanSang = false;
bool servoRaSanSang = false;
bool coiSanSang = false;
bool duLieuSanSang = false;
bool boNhoBaoChaySanSang = false;
unsigned int soBipChoPhat = 0;
unsigned long thoiDiemRaLenhDong = 0;
Preferences boNhoFlash;
Preferences boNhoBaoChay;
constexpr char KHOA_BAO_CHAY[] = "bao_chay";
constexpr char LENH_LAM_MOI = '\1';
constexpr char LENH_XOA_THE = '\2';
constexpr char KHOA_DA_XOA_CACHE_UID[] = "uid_reset_v1";
constexpr uint8_t BIT_PWM_SERVO = 14;
constexpr uint8_t BIT_PWM_COI = 10;
constexpr uint32_t MUC_PWM_COI = 1U << (BIT_PWM_COI - 1);
constexpr uint32_t TIN_HIEU_BIP_HZ = 2200;
constexpr uint32_t TIN_HIEU_HU_HZ = 1000;

// Mảng lưu danh sách thẻ đang gửi và thời điểm vào bãi (tối đa 4 xe)
String        danhSachMaTheDangGui[TONG_SO_O_DO_XE]      = {"", "", "", ""};
unsigned long thoiDiemVaoCuaTheMiliGiay[TONG_SO_O_DO_XE] = {0, 0, 0, 0};

// Mảng theo dõi trạng thái 4 ô đỗ qua cảm biến hồng ngoại
bool          trangThaiODoCoXe[TONG_SO_O_DO_XE]          = {false, false, false, false};
bool          tinHieuThoHongNgoai[TONG_SO_O_DO_XE]       = {false, false, false, false};
unsigned long thoiDiemDoiTinHieuHongNgoai[TONG_SO_O_DO_XE]= {0, 0, 0, 0};
unsigned long thoiDiemBatDauDoTaiO[TONG_SO_O_DO_XE]      = {0, 0, 0, 0};
unsigned long soGiayDaDoTaiO[TONG_SO_O_DO_XE]            = {0, 0, 0, 0};
int           soODoTrongTheoCamBien                      = TONG_SO_O_DO_XE;
int           viTriODoDangGoiY                           = -1;

struct Cong {
  const char* ten;
  int servo;
  int trig;
  int echo;
  uint8_t soMauCoXe = 0;
  bool dangMo = false;
  bool dangDemTrong = false;
  unsigned long batDauTrong = 0;
  unsigned long lanInCuoi = 0;
};

Cong congVao{"VAO", CHAN_DONG_CO_CONG_VAO, CHAN_PHAT_XUNG_SIEU_AM_CONG_VAO, CHAN_THU_XUNG_SIEU_AM_CONG_VAO};
Cong congRa{"RA", CHAN_DONG_CO_CONG_RA, CHAN_PHAT_XUNG_SIEU_AM_CONG_RA, CHAN_THU_XUNG_SIEU_AM_CONG_RA};

// Biến quản lý báo cháy và cảnh báo bất thường
bool          dangBaoDongChay                            = false;
unsigned long thoiDiemPhatHienLechODauTien               = 0;
unsigned long thoiDiemNhacCanhBaoGanNhat                 = 0;

// Biến lưu lịch sử xe vừa ra, doanh thu và điều khiển vẽ màn hình chống nhấp nháy
String        thongTinXeVuaRaGanNhat                     = "CHUA CO DU LIEU";
long          tongDoanhThuDong                           = 0;
String        dongThongBaoHienTai                        = "SAN SANG DON XE";
unsigned int  mauThongBaoHienTai                         = MAU_THANH_TIEU_DE;

bool          canVeLaiToanBoManHinh                      = true;
bool          canCapNhatKhuVucODo                        = true;
bool          canCapNhatKhungThongBao                    = true;

// ============================================================================
// PHẦN D: CÁC HÀM TIỆN ÍCH CƠ BẢN (ĐỊNH DẠNG TIỀN, ÂM THANH, BỘ NHỚ FLASH)
// ============================================================================

// Định dạng số tiền có dấu chấm phân cách hàng nghìn (ví dụ: 15000 -> "15.000")
String dinhDangTienVietNam(long soTien) {
  if (soTien == 0) {
    return "0";
  }
  String ketQua = "";
  int demChuSo = 0;
  while (soTien > 0) {
    if (demChuSo == 3) {
      ketQua = "." + ketQua;
      demChuSo = 0;
    }
    int chuSoCuoi = soTien % 10;
    ketQua = String(chuSoCuoi) + ketQua;
    soTien = soTien / 10;
    demChuSo++;
  }
  return ketQua;
}

// GPIO9 sends bursts to Uno D2. Uno D3 drives the buzzer.
void phatAmThanhPhanBiet(int loaiAmThanh) {
  if (coiSanSang && !dangBaoDongChay) {
    soBipChoPhat = loaiAmThanh == 4 ? 3 : 1;
  }
}

void capNhatCoi() {
  if (!coiSanSang) {
    return;
  }
  static bool dangHu = false;
  static bool dangBip = false;
  static unsigned long lucDoiMuc = 0;
  const unsigned long bayGio = millis();
  if (dangHu != dangBaoDongChay) {
    dangHu = dangBaoDongChay;
    dangBip = false;
    soBipChoPhat = 0;
    lucDoiMuc = bayGio;
    ledcWrite(CHAN_COI_BAO_DONG, 0);
    if (ledcChangeFrequency(CHAN_COI_BAO_DONG, dangHu ? TIN_HIEU_HU_HZ : TIN_HIEU_BIP_HZ, BIT_PWM_COI) == 0 ||
        (dangHu && !ledcWrite(CHAN_COI_BAO_DONG, MUC_PWM_COI))) {
      Serial.println("[COI] LOI PHAT TIN HIEU GPIO9");
    }
  }
  if (dangHu) {
    return;
  }
  if (dangBip && bayGio - lucDoiMuc >= THOI_GIAN_BIP_MS) {
    ledcWrite(CHAN_COI_BAO_DONG, 0);
    dangBip = false;
    lucDoiMuc = bayGio;
  } else if (!dangBip && soBipChoPhat > 0 && bayGio - lucDoiMuc >= KHOANG_NGHI_BIP_MS) {
    ledcWrite(CHAN_COI_BAO_DONG, MUC_PWM_COI);
    --soBipChoPhat;
    dangBip = true;
    lucDoiMuc = bayGio;
  }
}

bool dieuKhienThanhChan(Cong& cong, bool moCong) {
  const int goc = moCong ? GOC_THANH_CHAN_MO : GOC_THANH_CHAN_DONG;
  const uint32_t xungUs = map(goc, 0, 180, DO_RONG_XUNG_DONG_CO_TOI_THIEU_MICRO_GIAY,
                                         DO_RONG_XUNG_DONG_CO_TOI_DA_MICRO_GIAY);
  const uint32_t duty = (xungUs * (1UL << BIT_PWM_SERVO) + 10000) / 20000;
  if (!ledcWrite(cong.servo, duty)) {
    Serial.printf("[%s] LOI PWM GPIO%d\n", cong.ten, cong.servo);
    return false;
  }
  cong.dangMo = moCong;
  cong.dangDemTrong = false;
  if (!moCong) {
    thoiDiemRaLenhDong = millis();
  }
  canCapNhatKhungThongBao = true;
  return true;
}

// Nạp dữ liệu đã lưu từ bộ nhớ Flash khi bật nguồn
void napDuLieuTuBoNhoFlash() {
  duLieuSanSang = boNhoFlash.begin(TEN_VUNG_LUU_TRU_FLASH, false);
  if (!duLieuSanSang) {
    Serial.println("[DB] LOI MO BO NHO BAI XE");
    return;
  }
  for (int i = 0; i < TONG_SO_O_DO_XE; i++) {
    String tenKhoa = "the_" + String(i);
    danhSachMaTheDangGui[i] = boNhoFlash.getString(tenKhoa.c_str(), "");
    if (danhSachMaTheDangGui[i] != "") {
      thoiDiemVaoCuaTheMiliGiay[i] = millis();
    }
  }
  thongTinXeVuaRaGanNhat = boNhoFlash.getString("xe_vua_ra", "CHUA CO DU LIEU");
  tongDoanhThuDong       = boNhoFlash.getLong("doanh_thu", 0);
}

// Xóa trắng toàn bộ dữ liệu trong bộ nhớ Flash để làm mới trước khi thi
void xoaTrangToanBoDuLieu() {
  for (int i = 0; i < TONG_SO_O_DO_XE; i++) {
    danhSachMaTheDangGui[i] = "";
    thoiDiemVaoCuaTheMiliGiay[i] = 0;
    String tenKhoa = "the_" + String(i);
    boNhoFlash.putString(tenKhoa.c_str(), "");
  }
  thongTinXeVuaRaGanNhat = "CHUA CO DU LIEU";
  tongDoanhThuDong = 0;
  viTriODoDangGoiY = -1;
  boNhoFlash.putString("xe_vua_ra", thongTinXeVuaRaGanNhat);
  boNhoFlash.putLong("doanh_thu", 0);

  dongThongBaoHienTai = "DA LAM MOI BAI XE";
  mauThongBaoHienTai = MAU_THANH_TIEU_DE;
  canCapNhatKhuVucODo = true;
  canCapNhatKhungThongBao = true;
  phatAmThanhPhanBiet(1);
}

int demSoTheDangGuiTrongBai() {
  int soLuong = 0;
  for (int i = 0; i < TONG_SO_O_DO_XE; i++) {
    if (danhSachMaTheDangGui[i] != "") {
      soLuong++;
    }
  }
  return soLuong;
}

int timViTriTheTrongDanhSach(String maTheCanTim) {
  for (int i = 0; i < TONG_SO_O_DO_XE; i++) {
    if (danhSachMaTheDangGui[i] == maTheCanTim) {
      return i;
    }
  }
  return -1;
}

bool luuTheMoiVaoBai(String maTheMoi) {
  if (timViTriTheTrongDanhSach(maTheMoi) != -1) {
    return false;
  }
  for (int i = 0; i < TONG_SO_O_DO_XE; i++) {
    if (danhSachMaTheDangGui[i] == "") {
      const String tenKhoa = "the_" + String(i);
      if (boNhoFlash.putString(tenKhoa.c_str(), maTheMoi) != maTheMoi.length()) {
        Serial.println("[DB] LOI LUU LUOT VAO");
        return false;
      }
      danhSachMaTheDangGui[i] = maTheMoi;
      thoiDiemVaoCuaTheMiliGiay[i] = millis();
      return true;
    }
  }
  return false;
}

bool xoaTheKhoiDanhSach(int viTri) {
  if (viTri < 0 || viTri >= TONG_SO_O_DO_XE) {
    return false;
  }
  const String tenKhoa = "the_" + String(viTri);
  if (!boNhoFlash.remove(tenKhoa.c_str())) {
    Serial.println("[DB] LOI XOA THE DANG GUI");
    return false;
  }
  danhSachMaTheDangGui[viTri] = "";
  thoiDiemVaoCuaTheMiliGiay[viTri] = 0;
  return true;
}

bool xoaCacheThe() {
  int soDaXoa = 0;
  for (int i = 0; i < TONG_SO_O_DO_XE; ++i) {
    if (!danhSachMaTheDangGui[i].isEmpty() && xoaTheKhoiDanhSach(i)) {
      ++soDaXoa;
    }
  }
  viTriODoDangGoiY = -1;
  canCapNhatKhuVucODo = true;
  const int soConLai = demSoTheDangGuiTrongBai();
  Serial.printf("[RFID] XOA CACHE THE | DA XOA=%d | CON LAI=%d\n", soDaXoa, soConLai);
  return soConLai == 0;
}

void capNhatThongBaoManHinh(String noiDungMoi, unsigned int mauChuMoi) {
  if (dongThongBaoHienTai != noiDungMoi || mauThongBaoHienTai != mauChuMoi) {
    dongThongBaoHienTai = noiDungMoi;
    mauThongBaoHienTai = mauChuMoi;
    canCapNhatKhungThongBao = true;
    Serial.println("[THONG BAO] " + noiDungMoi);
  }
}

// ============================================================================
// PHẦN E: GIAO DIỆN MÀN HÌNH TFT LIGHT MODE (3 TẦNG TỐI GIẢN, CHỐNG NHẤP NHÁY)
// ============================================================================

void veKhungNenGiaoDienTinh() {
  manHinh.fillScreen(MAU_NEN_TONG_THE);

  // Tầng 1: Thanh tiêu đề trên cùng
  manHinh.fillRect(0, 0, 320, 36, MAU_THANH_TIEU_DE);
  manHinh.setTextColor(MAU_CHU_TRANG);
  manHinh.setTextSize(2);
  manHinh.setCursor(10, 10);
  manHinh.print("BAI DO XE");

  // Tầng 3: Khung thẻ trắng hiển thị thông báo và giao dịch phía dưới
  manHinh.fillRoundRect(8, 140, 304, 92, 8, MAU_KHUNG_TRANG);
  manHinh.drawRoundRect(8, 140, 304, 92, 8, MAU_VIEN_KHUNG_NHE);
  manHinh.drawFastHLine(16, 172, 288, MAU_VIEN_KHUNG_NHE);
  manHinh.drawFastHLine(16, 196, 288, MAU_VIEN_KHUNG_NHE);

  canVeLaiToanBoManHinh = false;
  canCapNhatKhuVucODo = true;
  canCapNhatKhungThongBao = true;
}

void capNhatHienThiODoVaChoTrong() {
  if (!canCapNhatKhuVucODo) {
    return;
  }
  canCapNhatKhuVucODo = false;

  // Tính số chỗ trống an toàn nhất (lấy số nhỏ hơn giữa cảm biến IR và số thẻ còn trống)
  int choTrongTheoThe = TONG_SO_O_DO_XE - demSoTheDangGuiTrongBai();
  int soChoTrongThucTe = soODoTrongTheoCamBien;
  if (choTrongTheoThe < soChoTrongThucTe) {
    soChoTrongThucTe = choTrongTheoThe;
  }

  // Cập nhật huy hiệu báo số chỗ trống ở góc phải thanh tiêu đề
  unsigned int mauNenHuyHieu = MAU_VIEN_O_TRONG;
  String chuHuyHieu = "TRONG: " + String(soChoTrongThucTe) + "/4";
  if (soChoTrongThucTe == 0) {
    mauNenHuyHieu = MAU_VIEN_O_CO_XE;
    chuHuyHieu = "DA DAY: 0/4";
  } else if (soChoTrongThucTe == 1) {
    mauNenHuyHieu = MAU_VIEN_O_GOI_Y;
    chuHuyHieu = "SAP DAY: 1/4";
  }

  manHinh.fillRoundRect(162, 4, 150, 28, 6, mauNenHuyHieu);
  manHinh.setTextColor(MAU_CHU_TRANG);
  manHinh.setTextSize(2);
  manHinh.setCursor(168, 10);
  manHinh.print(chuHuyHieu);

  // Cập nhật 4 thẻ ô đỗ P1, P2, P3, P4
  for (int i = 0; i < TONG_SO_O_DO_XE; i++) {
    int toaDoX = 8 + i * 77;
    int toaDoY = 44;

    unsigned int mauNenThe = MAU_NEN_O_TRONG;
    unsigned int mauVienThe = MAU_VIEN_O_TRONG;

    if (trangThaiODoCoXe[i]) {
      mauNenThe = MAU_NEN_O_CO_XE;
      mauVienThe = MAU_VIEN_O_CO_XE;
    } else if (viTriODoDangGoiY == i) {
      mauNenThe = MAU_NEN_O_GOI_Y;
      mauVienThe = MAU_VIEN_O_GOI_Y;
    }

    manHinh.fillRoundRect(toaDoX, toaDoY, 71, 88, 8, mauNenThe);
    manHinh.drawRoundRect(toaDoX, toaDoY, 71, 88, 8, mauVienThe);

    // Tên ô đỗ P1 - P4
    manHinh.setTextColor(MAU_CHU_DEN_DAM);
    manHinh.setTextSize(2);
    manHinh.setCursor(toaDoX + 23, toaDoY + 10);
    manHinh.print("P");
    manHinh.print(i + 1);

    // Nội dung trạng thái bên trong từng ô
    if (trangThaiODoCoXe[i]) {
      manHinh.setTextColor(MAU_VIEN_O_CO_XE);
      manHinh.setTextSize(1);
      manHinh.setCursor(toaDoX + 20, toaDoY + 38);
      manHinh.print("CO XE");

      manHinh.setTextSize(2);
      const String chuThoiGian = String(soGiayDaDoTaiO[i]) + "s";
      const int leTrai = (chuThoiGian.length() >= 4) ? 11 : 17;
      manHinh.setCursor(toaDoX + leTrai, toaDoY + 56);
      manHinh.print(chuThoiGian);
    } else if (viTriODoDangGoiY == i) {
      manHinh.setTextColor(MAU_VIEN_O_GOI_Y);
      manHinh.setTextSize(1);
      manHinh.setCursor(toaDoX + 14, toaDoY + 46);
      manHinh.print("MOI VAO");
    } else {
      manHinh.setTextColor(MAU_VIEN_O_TRONG);
      manHinh.setTextSize(1);
      manHinh.setCursor(toaDoX + 20, toaDoY + 46);
      manHinh.print("TRONG");
    }
  }
}

void capNhatKhungThongBaoPhiaDuoi() {
  if (!canCapNhatKhungThongBao) {
    return;
  }
  canCapNhatKhungThongBao = false;

  // Dòng 1: Thông báo trạng thái / Tiền phí hiện tại
  manHinh.fillRect(12, 144, 296, 24, MAU_KHUNG_TRANG);
  manHinh.setTextColor(mauThongBaoHienTai);
  manHinh.setTextSize(2);
  manHinh.setCursor(16, 148);
  manHinh.print(dongThongBaoHienTai);

  // Dòng 2: Lịch sử xe vừa rời bãi gần nhất
  manHinh.fillRect(12, 176, 296, 16, MAU_KHUNG_TRANG);
  manHinh.setTextColor(MAU_THANH_TIEU_DE);
  manHinh.setTextSize(1);
  manHinh.setCursor(16, 180);
  manHinh.print("XE VUA RA: ");
  manHinh.print(thongTinXeVuaRaGanNhat);

  // Dòng 3: Trạng thái 2 cổng barie và tổng doanh thu
  manHinh.fillRect(12, 202, 296, 24, MAU_KHUNG_TRANG);
  manHinh.setTextColor(MAU_CHU_XAM_PHU);
  manHinh.setTextSize(1);
  manHinh.setCursor(16, 208);
  manHinh.print("VAO: ");
  manHinh.print(congVao.dangMo ? "MO" : "DONG");
  manHinh.print(" | RA: ");
  manHinh.print(congRa.dangMo ? "MO" : "DONG");
  manHinh.print(" | TONG: ");
  manHinh.print(dinhDangTienVietNam(tongDoanhThuDong));
  manHinh.print("D");
}

void veManHinhCanhBaoChayKhanCap() {
  manHinh.fillScreen(MAU_MAN_HINH_BAO_CHAY);
  manHinh.drawRect(6, 6, 308, 228, MAU_CHU_TRANG);
  manHinh.drawRect(8, 8, 304, 224, MAU_CHU_TRANG);

  manHinh.setTextColor(MAU_CHU_TRANG);
  manHinh.setTextSize(3);
  manHinh.setCursor(32, 48);
  manHinh.print("CANH BAO CHAY!");

  manHinh.setTextSize(2);
  manHinh.setCursor(26, 110);
  manHinh.print("MO TOAN BO 2 CONG");
  manHinh.setCursor(38, 145);
  manHinh.print("DE THOAT HIEM!");
}

// ============================================================================
// PHẦN F: CÁC HÀM ĐỌC CẢM BIẾN VÀ XỬ LÝ NGHIỆP VỤ
// ============================================================================

// Đọc chuỗi mã thẻ từ đầu đọc RFID
void chonAntenRfid(MFRC522* dauDoc) {
  if (dauDoc == antenDangBat) {
    return;
  }
  if (antenDangBat != nullptr) {
    antenDangBat->PCD_AntennaOff();
  }
  antenDangBat = dauDoc;
  if (antenDangBat != nullptr) {
    antenDangBat->PCD_AntennaOn();
    delay(8);
  }
}

bool khoiTaoRfid(const char* ten, MFRC522& dauDoc, MFRC522DriverSPI& driver, int chanRst) {
  pinMode(chanRst, OUTPUT);
  digitalWrite(chanRst, LOW);
  delay(2);
  digitalWrite(chanRst, HIGH);
  delay(50);
  dauDoc.PCD_Init();
  using ThanhGhi = MFRC522::PCD_Register;
  const unsigned int phienBan = driver.PCD_ReadRegister(ThanhGhi::VersionReg);
  const bool sanSang = driver.PCD_ReadRegister(ThanhGhi::ModWidthReg) == 0x26 &&
                      driver.PCD_ReadRegister(ThanhGhi::TPrescalerReg) == 0xA9 &&
                      (driver.PCD_ReadRegister(ThanhGhi::TxControlReg) & 0x03) == 0x03;
  dauDoc.PCD_AntennaOff();
  Serial.printf("[RFID %s] RC522=0x%02X | %s\n", ten, phienBan, sanSang ? "SAN SANG" : "LOI SPI HOAC ANTEN");
  return sanSang;
}

bool khoiTaoRfidRa() {
  if (!spiRa.begin(RFID_SCK_RA, RFID_MISO_RA, RFID_MOSI_RA, RFID_SS_RA)) {
    Serial.println("[RFID RA] LOI KHOI TAO SPI");
    return false;
  }
  return khoiTaoRfid("RA", dauDocTheRa, driverRa, RFID_RST_RA);
}

bool kiemTraRfidRaKhiThu() {
  using ThanhGhi = MFRC522::PCD_Register;
  chonAntenRfid(&dauDocTheRa);
  const unsigned int phienBan = driverRa.PCD_ReadRegister(ThanhGhi::VersionReg);
  const unsigned int modWidth = driverRa.PCD_ReadRegister(ThanhGhi::ModWidthReg);
  const unsigned int txRa = driverRa.PCD_ReadRegister(ThanhGhi::TxControlReg);
  const bool phanHoi = phienBan != 0x00 && phienBan != 0xFF && modWidth == 0x26 && (txRa & 0x03) == 0x03;
  Serial.printf("[RFID RA] KIEM TRA TRUC TIEP | RC522=0x%02X ModWidth=0x%02X TxControl=0x%02X | %s\n",
                phienBan, modWidth, txRa, phanHoi ? "ANTEN RA DA BAT" : "LOI SPI HOAC ANTEN");
  if (rfidVaoSanSang) {
    const unsigned int txVao = driverVao.PCD_ReadRegister(ThanhGhi::TxControlReg);
    Serial.printf("[TEST RA] ANTEN VAO TxControl=0x%02X | %s\n", txVao,
                  (txVao & 0x03) == 0 ? "DA TAT" : "KIEM TRA ANTEN VAO");
  }
  if (!phanHoi) {
    chonAntenRfid(nullptr);
  }
  return phanHoi;
}



// 1. Luồng ưu tiên cao nhất: Kiểm tra an toàn cháy nổ
bool luuBaoChay(bool bat) {
  return boNhoBaoChaySanSang && boNhoBaoChay.putBool(KHOA_BAO_CHAY, bat) > 0;
}

void batBaoDongChay() {
  dangBaoDongChay = true;
  capNhatCoi();
  chonAntenRfid(nullptr);
  dieuKhienThanhChan(congVao, true);
  dieuKhienThanhChan(congRa, true);
  if (!luuBaoChay(true)) {
    Serial.println("[BAO CHAY] LOI LUU TRANG THAI VAO FLASH");
  }
  veManHinhCanhBaoChayKhanCap();
  Serial.println("[BAO CHAY] MO HAI CONG | GUI T KHI HET BAO LUA");
}

bool xuLyAnToanPhongChayChuaChay(bool yeuCauTat) {
  const unsigned long bayGio = millis();
  const bool phatHienLua = digitalRead(CHAN_CAM_BIEN_BAO_CHAY) == MUC_TIN_HIEU_BAO_CHAY;
  static bool mauCu = phatHienLua;
  static unsigned long thoiDiemDoiMuc = bayGio;
  if (mauCu != phatHienLua) {
    mauCu = phatHienLua;
    thoiDiemDoiMuc = bayGio;
  }
  const bool onDinh = bayGio - thoiDiemDoiMuc >= TRE_XAC_NHAN_BAO_CHAY_MILI_GIAY;
  if (!dangBaoDongChay && phatHienLua && onDinh) {
    batBaoDongChay();
  }
  if (dangBaoDongChay && yeuCauTat) {
    if (phatHienLua || !onDinh) {
      Serial.println("[BAO CHAY] CAM BIEN CHUA ON DINH | GUI LAI T KHI HET BAO LUA");
    } else if (!luuBaoChay(false)) {
      Serial.println("[BAO CHAY] LOI LUU XAC NHAN | GIU BAO DONG");
    } else {
      dangBaoDongChay = false;
      capNhatCoi();
      congVao.soMauCoXe = congRa.soMauCoXe = 0;
      congVao.dangDemTrong = congRa.dangDemTrong = false;

      dongThongBaoHienTai = "AN TOAN - SAN SANG";
      mauThongBaoHienTai = MAU_THANH_TIEU_DE;
      canVeLaiToanBoManHinh = true;
      Serial.println("[BAO CHAY] ADMIN DA TAT");
    }
  }
  return dangBaoDongChay;
}

// 2. Cập nhật 4 ô đỗ hồng ngoại, bộ đếm giây và cảnh báo đỗ lệch.
void capNhatGiamSatBonODo() {
  int demOTrong = 0;
  int demOCoXe = 0;

  for (int i = 0; i < TONG_SO_O_DO_XE; i++) {
    bool docCoXe = (digitalRead(CHAN_CAM_BIEN_O_DO[i]) == MUC_O_DO_CO_XE);

    if (docCoXe != tinHieuThoHongNgoai[i]) {
      tinHieuThoHongNgoai[i] = docCoXe;
      thoiDiemDoiTinHieuHongNgoai[i] = millis();
    }

    if (millis() - thoiDiemDoiTinHieuHongNgoai[i] >= TRE_CHONG_NHIEU_HONG_NGOAI_MILI_GIAY) {
      if (trangThaiODoCoXe[i] != docCoXe) {
        trangThaiODoCoXe[i] = docCoXe;
        if (docCoXe) {
          thoiDiemBatDauDoTaiO[i] = millis();
          soGiayDaDoTaiO[i] = 0;
          // Tắt khung gợi ý màu vàng ngay khi có xe đỗ vào
          if (viTriODoDangGoiY != -1) {
            viTriODoDangGoiY = -1;
          }
        } else {
          thoiDiemBatDauDoTaiO[i] = 0;
          soGiayDaDoTaiO[i] = 0;
        }
        canCapNhatKhuVucODo = true;
      }
    }

    if (trangThaiODoCoXe[i]) {
      demOCoXe++;
      unsigned long soGiayMoi = (millis() - thoiDiemBatDauDoTaiO[i]) / 1000;
      if (soGiayMoi != soGiayDaDoTaiO[i]) {
        soGiayDaDoTaiO[i] = soGiayMoi;
        canCapNhatKhuVucODo = true;
      }
    } else {
      demOTrong++;
    }
  }

  if (soODoTrongTheoCamBien != demOTrong) {
    soODoTrongTheoCamBien = demOTrong;
    canCapNhatKhuVucODo = true;
  }

  // Cảnh báo nếu số cảm biến IR bị che lớn hơn số thẻ đã quẹt vào bãi (đỗ lệch 2 ô hoặc chưa quẹt thẻ)
  int soTheTrongBai = demSoTheDangGuiTrongBai();
  if (demOCoXe > soTheTrongBai) {
    if (thoiDiemPhatHienLechODauTien == 0) {
      thoiDiemPhatHienLechODauTien = millis();
    }
    if (millis() - thoiDiemPhatHienLechODauTien >= TRE_CANH_BAO_DO_LECH_O_MILI_GIAY) {
      capNhatThongBaoManHinh("CANH BAO: DO LECH O!", MAU_VIEN_O_GOI_Y);
      if (millis() - thoiDiemNhacCanhBaoGanNhat >= CHU_KY_NHAC_CANH_BAO_MILI_GIAY) {
        thoiDiemNhacCanhBaoGanNhat = millis();
        phatAmThanhPhanBiet(4);
      }
    }
  } else {
    thoiDiemPhatHienLechODauTien = 0;
  }
}

// Logic đo và đóng barie theo demo test-hai-cong.
void doVaCapNhatCong(Cong& cong, bool rfidSanSang) {
  digitalWrite(cong.trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(cong.trig, LOW);
  const unsigned long echoUs = pulseIn(cong.echo, HIGH, ECHO_TIMEOUT_US);
  const float cm = echoUs * 0.0343f / 2.0f;
  const bool trongVung = cm >= KHOANG_CACH_MIN_CM && cm <= KHOANG_CACH_MAX_CM;
  if (!trongVung) {
    cong.soMauCoXe = 0;
  } else if (cong.soMauCoXe < SO_MAU_XAC_NHAN_CO_XE) {
    ++cong.soMauCoXe;
  }

  const unsigned long bayGio = millis();
  if (bayGio - cong.lanInCuoi >= 500) {
    cong.lanInCuoi = bayGio;
    if (echoUs == 0) {
      Serial.printf("[%s] KHONG CO ECHO\n", cong.ten);
    } else {
      const char* trangThai = trongVung ? "DANG XAC NHAN CO XE" : "NGOAI VUNG QUET";
      if (cong.soMauCoXe >= SO_MAU_XAC_NHAN_CO_XE) {
        trangThai = rfidSanSang ? "CO XE | RFID SAN SANG" : "CO XE | RFID LOI KHOI TAO";
      }
      Serial.printf("[%s] %.1f cm | %s\n", cong.ten, cm, trangThai);
    }
  }

  const bool vungTrong = echoUs == 0 || cm > KHOANG_CACH_MAX_CM;
  if (!cong.dangMo || !vungTrong) {
    cong.dangDemTrong = false;
  } else if (!cong.dangDemTrong) {
    cong.dangDemTrong = true;
    cong.batDauTrong = bayGio;
  } else if (bayGio - cong.batDauTrong >= THOI_GIAN_TRONG_MS) {
    if (dieuKhienThanhChan(cong, false)) {
      const char* thongBao = &cong == &congVao ? "XE DA VAO - DONG CONG" : "XE DA RA - DONG CONG";
      capNhatThongBaoManHinh(thongBao, MAU_THANH_TIEU_DE);
      Serial.printf("[%s] DONG BARIE\n", cong.ten);
    } else {
      cong.dangDemTrong = false;
    }
  }
}

void capNhatHaiCamBienSieuAm() {
  static unsigned long lanDoCuoi = 0;
  static bool doCongVao = true;
  const unsigned long bayGio = millis();
  if (bayGio - lanDoCuoi >= BUOC_DO_MS) {
    lanDoCuoi = bayGio;
    doVaCapNhatCong(doCongVao ? congVao : congRa, doCongVao ? rfidVaoSanSang : rfidRaSanSang);
    doCongVao = !doCongVao;
  }
}

void xuLyLuongXeVao(const String& maThe) {
  Serial.printf("[RFID VAO] UID = %s\n", maThe.c_str());
  if (timViTriTheTrongDanhSach(maThe) != -1) {
    phatAmThanhPhanBiet(3);
    capNhatThongBaoManHinh("THE DA O TRONG BAI!", MAU_VIEN_O_CO_XE);
    return;
  }
  if (demSoTheDangGuiTrongBai() >= TONG_SO_O_DO_XE || soODoTrongTheoCamBien <= 0) {
    phatAmThanhPhanBiet(3);
    capNhatThongBaoManHinh("BAI XE DA DAY (4/4)!", MAU_VIEN_O_CO_XE);
    return;
  }
  if (!luuTheMoiVaoBai(maThe)) {
    capNhatThongBaoManHinh("LOI LUU LUOT VAO", MAU_VIEN_O_CO_XE);
    return;
  }

  viTriODoDangGoiY = -1;
  for (int i = 0; i < TONG_SO_O_DO_XE; i++) {
    if (!trangThaiODoCoXe[i]) {
      viTriODoDangGoiY = i;
      break;
    }
  }
  if (dieuKhienThanhChan(congVao, true)) {
    phatAmThanhPhanBiet(1);
    canCapNhatKhuVucODo = true;
    capNhatThongBaoManHinh("MO CONG VAO -> O P" + String(viTriODoDangGoiY + 1), MAU_VIEN_O_TRONG);
  } else {
    xoaTheKhoiDanhSach(timViTriTheTrongDanhSach(maThe));
    viTriODoDangGoiY = -1;
    capNhatThongBaoManHinh("LOI MO CONG VAO", MAU_VIEN_O_CO_XE);
  }
}

void xuLyLuongXeRa(const String& maThe) {
  const int viTriThe = timViTriTheTrongDanhSach(maThe);
  if (viTriThe < 0) {
    phatAmThanhPhanBiet(3);
    capNhatThongBaoManHinh("THE CHUA VAO BAI!", MAU_VIEN_O_CO_XE);
    return;
  }

  const unsigned long soGiay = (millis() - thoiDiemVaoCuaTheMiliGiay[viTriThe]) / 1000;
  long tienPhi = 0;
  if (soGiay > THOI_GIAN_MIEN_PHI_GUI_XE_GIAY) {
    const unsigned long soChuKy = max(1UL, soGiay / CHU_KY_TINH_TIEN_GIAY);
    tienPhi = soChuKy * DON_GIA_MOT_CHU_KY_DONG;
  }
  if (!xoaTheKhoiDanhSach(viTriThe)) {
    capNhatThongBaoManHinh("LOI LUU LUOT RA", MAU_VIEN_O_CO_XE);
    return;
  }

  const String chuoiTien = dinhDangTienVietNam(tienPhi);
  thongTinXeVuaRaGanNhat = "#" + maThe.substring(maThe.length() - 4) + " | " + String(soGiay) + "S | " + chuoiTien + "D";
  tongDoanhThuDong += tienPhi;
  const bool luuLichSu = boNhoFlash.putString("xe_vua_ra", thongTinXeVuaRaGanNhat) == thongTinXeVuaRaGanNhat.length();
  const bool luuDoanhThu = boNhoFlash.putLong("doanh_thu", tongDoanhThuDong) == sizeof(long);
  if (!luuLichSu || !luuDoanhThu) {
    Serial.println("[DB] LOI LUU LICH SU HOAC DOANH THU");
  }
  canCapNhatKhuVucODo = true;
  if (dieuKhienThanhChan(congRa, true)) {
    phatAmThanhPhanBiet(2);
    capNhatThongBaoManHinh("PHI: " + chuoiTien + " DONG", MAU_VIEN_O_TRONG);
  } else {
    capNhatThongBaoManHinh("DA GHI LUOT RA - LOI MO CONG", MAU_VIEN_O_CO_XE);
  }
}

// Single-letter commands work in Monitor without a line ending.
char docLenhSerial() {
  static String lenh;
  static unsigned long lucNhanCuoi = 0;
  const int kyTu = Serial.read();
  if (kyTu >= 0 && kyTu != '\r' && kyTu != '\n') {
    if (lenh.length() < 8) {
      lenh += static_cast<char>(toupper(kyTu));
    }
    lucNhanCuoi = millis();
    return 0;
  }
  if (lenh.isEmpty() || (kyTu < 0 && millis() - lucNhanCuoi < 100)) {
    return 0;
  }
  char ketQua = lenh.length() == 1 ? lenh[0] : 0;
  if (lenh == "RESET") {
    ketQua = LENH_LAM_MOI;
  } else if (lenh == "XOA_THE") {
    ketQua = LENH_XOA_THE;
  }
  lenh = "";
  return ketQua;
}



char lenhThuRfid = 0;
unsigned long lucBatDauThuRfid = 0;

bool coTheMoCong(unsigned long bayGio) {
  return duLieuSanSang && !congVao.dangMo && !congRa.dangMo &&
         bayGio - thoiDiemRaLenhDong >= THOI_GIAN_SERVO_DONG_MS;
}

void capNhatKetNoiRfidRa() {
  static unsigned long lanKiemTra = millis();
  const unsigned long bayGio = millis();
  if (bayGio - lanKiemTra < KIEM_TRA_RFID_RA_MS) {
    return;
  }
  if (!rfidRaSanSang) {
    // Đợi barie dừng trước khi reset RC522, vì khởi tạo SPI có thể chặn vòng lặp.
    if (lenhThuRfid != 0 || congVao.dangMo || congRa.dangMo ||
        bayGio - thoiDiemRaLenhDong < THOI_GIAN_SERVO_DONG_MS) {
      return;
    }
    lanKiemTra = bayGio;
    chonAntenRfid(nullptr);
    Serial.println("[RFID RA] THU KHOI TAO LAI");
    rfidRaSanSang = khoiTaoRfidRa();
    return;
  }
  if (antenDangBat != &dauDocTheRa) {
    return;
  }
  lanKiemTra = bayGio;
  using ThanhGhi = MFRC522::PCD_Register;
  const unsigned int version = driverRa.PCD_ReadRegister(ThanhGhi::VersionReg);
  const unsigned int modWidth = driverRa.PCD_ReadRegister(ThanhGhi::ModWidthReg);
  const unsigned int tPrescaler = driverRa.PCD_ReadRegister(ThanhGhi::TPrescalerReg);
  const unsigned int txControl = driverRa.PCD_ReadRegister(ThanhGhi::TxControlReg);
  rfidRaSanSang = version != 0x00 && version != 0xFF && modWidth == 0x26 &&
                  tPrescaler == 0xA9 && (txControl & 0x03) == 0x03;
  if (!rfidRaSanSang) {
    Serial.printf("[RFID RA] RC522=0x%02X ModWidth=0x%02X TPrescaler=0x%02X TxControl=0x%02X | LOI SPI HOAC ANTEN\n",
                  version, modWidth, tPrescaler, txControl);
    lenhThuRfid = 0;
    chonAntenRfid(nullptr);
  }
}

String quetRfidRa() {
  static unsigned long lanQuet = 0;
  const unsigned long bayGio = millis();
  if (bayGio - lanQuet < BUOC_QUET_RFID_RA_MS) {
    return String();
  }
  lanQuet = bayGio;
  const String uid = docUid(dauDocTheRa);
  if (!uid.isEmpty()) {
    dauDocTheRa.PCD_StopCrypto1();
  }
  return uid;
}

MFRC522* chonDauDoc() {
  const unsigned long bayGio = millis();
  if (lenhThuRfid != 0) {
    if (bayGio - lucBatDauThuRfid < THOI_GIAN_THU_RFID_MS) {
      return lenhThuRfid == 'V' ? &dauDocTheVao : &dauDocTheRa;
    }
    Serial.println("[TEST RFID] HET GIO");
    lenhThuRfid = 0;
  }
  const bool choVao = coTheMoCong(bayGio) && rfidVaoSanSang && servoVaoSanSang &&
                      congVao.soMauCoXe >= SO_MAU_XAC_NHAN_CO_XE;
  const bool choRa = rfidRaSanSang;
  static unsigned long lucDoiLuot = 0;
  static bool uuTienVao = true;
  if (choVao && choRa && bayGio - lucDoiLuot >= LUOT_QUET_RFID_MS) {
    lucDoiLuot = bayGio;
    uuTienVao = !uuTienVao;
  }
  if (choVao && (!choRa || uuTienVao)) {
    return &dauDocTheVao;
  }
  return choRa ? &dauDocTheRa : nullptr;
}

void setup() {
  Serial.begin(TOC_DO_TRUYEN_CONG_MAY_TINH);
  pinMode(CHAN_CAM_BIEN_BAO_CHAY, INPUT_PULLUP);
  delay(250);
  Serial.println("[BAI DO XE] KHOI DONG | D: CAM BIEN | V/R: TEST RFID | T: TAT BAO CHAY");

  napDuLieuTuBoNhoFlash();
  // Xóa lượt cũ một lần khi nâng cấp. Các lượt mới vẫn được lưu qua reset.
  if (duLieuSanSang && !boNhoFlash.getBool(KHOA_DA_XOA_CACHE_UID, false)) {
    duLieuSanSang = xoaCacheThe() && boNhoFlash.putBool(KHOA_DA_XOA_CACHE_UID, true) > 0;
    if (!duLieuSanSang) {
      Serial.println("[DB] LOI XOA CACHE THE KHI NANG CAP");
    }
  }
  boNhoBaoChaySanSang = boNhoBaoChay.begin(NVS_DANH_SACH_THE, false);
  dangBaoDongChay = boNhoBaoChaySanSang && boNhoBaoChay.getBool(KHOA_BAO_CHAY, false);
  if (!dangBaoDongChay && digitalRead(CHAN_CAM_BIEN_BAO_CHAY) == MUC_TIN_HIEU_BAO_CHAY) {
    delay(TRE_XAC_NHAN_BAO_CHAY_MILI_GIAY);
    if (digitalRead(CHAN_CAM_BIEN_BAO_CHAY) == MUC_TIN_HIEU_BAO_CHAY) {
      dangBaoDongChay = true;
      if (!luuBaoChay(true)) {
        Serial.println("[BAO CHAY] LOI LUU TRANG THAI VAO FLASH");
      }
    }
  }
  coiSanSang = ledcAttach(CHAN_COI_BAO_DONG, TIN_HIEU_BIP_HZ, BIT_PWM_COI);
  if (!coiSanSang) {
    Serial.println("[COI] LOI CAU HINH PWM GPIO9");
  }
  capNhatCoi();

  for (const int chan : CHAN_CAM_BIEN_O_DO) {
    pinMode(chan, INPUT_PULLUP);
  }
  for (const int chan : {CHAN_PHAT_XUNG_SIEU_AM_CONG_VAO, CHAN_PHAT_XUNG_SIEU_AM_CONG_RA}) {
    pinMode(chan, OUTPUT);
    digitalWrite(chan, LOW);
  }
  pinMode(CHAN_THU_XUNG_SIEU_AM_CONG_VAO, INPUT);
  pinMode(CHAN_THU_XUNG_SIEU_AM_CONG_RA, INPUT);

  servoVaoSanSang = ledcAttach(congVao.servo, 50, BIT_PWM_SERVO) &&
                     dieuKhienThanhChan(congVao, dangBaoDongChay);
  if (servoVaoSanSang) {
    delay(TRE_DONG_THANH_CHAN_KHOI_DONG_MILI_GIAY);
  }
  servoRaSanSang = ledcAttach(congRa.servo, 50, BIT_PWM_SERVO) &&
                    dieuKhienThanhChan(congRa, dangBaoDongChay);
  if (servoRaSanSang) {
    delay(TRE_DONG_THANH_CHAN_KHOI_DONG_MILI_GIAY);
  }
  if (!servoVaoSanSang || !servoRaSanSang) {
    Serial.printf("[SERVO] LOI KHOI TAO | VAO=%d RA=%d\n", servoVaoSanSang, servoRaSanSang);
  }

  manHinh.begin();
  manHinh.setRotation(HUONG_XOAY_MAN_HINH);
  if (dangBaoDongChay) {
    veManHinhCanhBaoChayKhanCap();
    Serial.println("[BAO CHAY] MO HAI CONG | GUI T KHI HET BAO LUA");
  } else {
    veKhungNenGiaoDienTinh();
  }

  if (SPI.begin(RFID_SCK_VAO, RFID_MISO_VAO, RFID_MOSI_VAO, RFID_SS_VAO)) {
    rfidVaoSanSang = khoiTaoRfid("VAO", dauDocTheVao, driverVao, RFID_RST_VAO);
  } else {
    Serial.println("[RFID VAO] LOI KHOI TAO SPI");
  }
  rfidRaSanSang = khoiTaoRfidRa();
  Serial.printf("[BAI DO XE] SAN SANG | RFID VAO=%d RA=%d | QUET RFID RA LIEN TUC\n", rfidVaoSanSang, rfidRaSanSang);
}

void loop() {
  const char lenh = docLenhSerial();
  const bool baoChay = xuLyAnToanPhongChayChuaChay(lenh == 'T');
  capNhatCoi();
  if (lenh == 'D') {
    for (int i = 0; i < TONG_SO_O_DO_XE; ++i) {
      const int chan = CHAN_CAM_BIEN_O_DO[i];
      Serial.printf("P%d GPIO%d=%d | ", i + 1, chan, digitalRead(chan));
    }
    Serial.printf("LUA GPIO%d=%d | BAO DONG=%s\n", CHAN_CAM_BIEN_BAO_CHAY,
                  digitalRead(CHAN_CAM_BIEN_BAO_CHAY), baoChay ? "DANG BAT" : "TAT");
    Serial.printf("[CHAN DOAN CONG] BARIE VAO=%s RA=%s | MAU CO XE VAO=%u RA=%u | ANTEN=%s\n",
                  congVao.dangMo ? "MO" : "DONG", congRa.dangMo ? "MO" : "DONG",
                  static_cast<unsigned int>(congVao.soMauCoXe), static_cast<unsigned int>(congRa.soMauCoXe),
                  antenDangBat == &dauDocTheVao ? "VAO" : antenDangBat == &dauDocTheRa ? "RA" : "TAT");
  }
  if (baoChay) {
    lenhThuRfid = 0;
    delay(10);
    return;
  }

  if (canVeLaiToanBoManHinh) {
    veKhungNenGiaoDienTinh();
  }
  if (lenh == LENH_LAM_MOI && duLieuSanSang) {
    xoaTrangToanBoDuLieu();
  }
  if (lenh == LENH_XOA_THE) {
    if (!duLieuSanSang || congVao.dangMo || congRa.dangMo) {
      Serial.println("[RFID] CHUA XOA CACHE | CAN BO NHO SAN SANG VA HAI CONG DONG");
    } else {
      lenhThuRfid = 0;
      chonAntenRfid(nullptr);
      const bool daXoa = xoaCacheThe();
      capNhatThongBaoManHinh(daXoa ? "DA XOA CACHE THE" : "LOI XOA CACHE THE",
                            daXoa ? MAU_THANH_TIEU_DE : MAU_VIEN_O_CO_XE);
    }
    return;
  }
  if (lenh == 'V' || lenh == 'R') {
    if (lenh == 'R' && !congVao.dangMo && !congRa.dangMo) {
      using ThanhGhi = MFRC522::PCD_Register;
      const byte phienBan = rfidRaSanSang ? driverRa.PCD_ReadRegister(ThanhGhi::VersionReg) : 0;
      if (phienBan == 0x00 || phienBan == 0xFF) {
        chonAntenRfid(nullptr);
        Serial.println("[RFID RA] THU KHOI TAO LAI");
        rfidRaSanSang = khoiTaoRfidRa();
      }
    }
    if (lenh == 'R' && rfidRaSanSang) {
      rfidRaSanSang = kiemTraRfidRaKhiThu();
    }
    if (lenh == 'V' ? rfidVaoSanSang : rfidRaSanSang) {
      lenhThuRfid = lenh;
      lucBatDauThuRfid = millis();
      Serial.printf("[TEST %s] AP THE TRONG 15 GIAY\n", lenh == 'V' ? "VAO" : "RA");
    } else {
      lenhThuRfid = 0;
      Serial.println("[TEST RFID] DAU DOC CHUA SAN SANG");
    }
  }

  capNhatGiamSatBonODo();
  capNhatHaiCamBienSieuAm();
  capNhatKetNoiRfidRa();

  MFRC522* dauDoc = chonDauDoc();
  chonAntenRfid(dauDoc);
  String uid;
  if (dauDoc != nullptr) {
    uid = dauDoc == &dauDocTheRa ? quetRfidRa() : docUid(*dauDoc);
  }
  if (lenhThuRfid != 0 && !uid.isEmpty()) {
    Serial.printf("[TEST %s] UID %s\n", lenhThuRfid == 'V' ? "VAO" : "RA", uid.c_str());
    uid = "";
    lenhThuRfid = 0;
    if (dauDoc == &dauDocTheVao) {
      chonAntenRfid(nullptr);
    }
  }
  if (!uid.isEmpty()) {
    if (dauDoc == &dauDocTheVao) {
      xuLyLuongXeVao(uid);
    } else {
      Serial.printf("[RFID RA] UID = %s\n", uid.c_str());
      if (!coTheMoCong(millis())) {
        Serial.println("[RFID RA] CHI DOC UID | BARIE HOAC BO NHO CHUA SAN SANG");
      } else if (congRa.soMauCoXe < SO_MAU_XAC_NHAN_CO_XE || !servoRaSanSang) {
        Serial.println("[RFID RA] CHI DOC UID | CHUA XAC NHAN XE HOAC SERVO RA CHUA SAN SANG");
      } else {
        xuLyLuongXeRa(uid);
      }
    }
  }
  if (lenhThuRfid == 0 &&
      (congVao.dangMo || congRa.dangMo) && antenDangBat == &dauDocTheVao) {
    chonAntenRfid(rfidRaSanSang ? &dauDocTheRa : nullptr);
  }

  capNhatHienThiODoVaChoTrong();
  capNhatKhungThongBaoPhiaDuoi();
  capNhatCoi();
  delay(10);
}
