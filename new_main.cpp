/**
 * ============================================================================
 * DỰ ÁN: HỆ THỐNG BÃI ĐỖ XE THÔNG MINH (SMART PARKING SYSTEM)
 * ============================================================================
 */

#include <Arduino.h>
#include <SPI.h>
#include <Preferences.h>
#include <ESP32Servo.h>
#include <MFRC522.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>

// ============================================================================
// PHẦN A: KHAI BÁO TOÀN BỘ HẰNG SỐ CHÂN CẮM PHẦN CỨNG (24 CHÂN GPIO)
// ============================================================================

// 1. Màn hình màu TFT ILI9341 (Giao tiếp SPI phần mềm - 5 chân)
const int CHAN_MAN_HINH_CHON_CHIP                 = 14;
const int CHAN_MAN_HINH_KHOI_DONG_LAI             = 5;
const int CHAN_MAN_HINH_DU_LIEU_LENH              = 6;
const int CHAN_MAN_HINH_DU_LIEU_RA                = 7;
const int CHAN_MAN_HINH_XUNG_NHIP                 = 8;

// 2. Hai đầu đọc thẻ từ RFID-RC522 (Dùng chung 3 chân SPI phần cứng - 7 chân)
const int CHAN_DAU_DOC_THE_XUNG_NHIP              = 10;
const int CHAN_DAU_DOC_THE_DU_LIEU_RA             = 11;
const int CHAN_DAU_DOC_THE_DU_LIEU_VAO            = 12;
const int CHAN_DAU_DOC_THE_VAO_CHON_CHIP          = 9;
const int CHAN_DAU_DOC_THE_VAO_KHOI_DONG_LAI      = 13;
const int CHAN_DAU_DOC_THE_RA_CHON_CHIP           = 39;
const int CHAN_DAU_DOC_THE_RA_KHOI_DONG_LAI       = 40;

// 3. Hai động cơ thanh chắn Servo và còi báo động (3 chân)
const int CHAN_DONG_CO_CONG_VAO                   = 4;
const int CHAN_DONG_CO_CONG_RA                    = 41;
const int CHAN_COI_BAO_DONG                       = 42;

// 4. Hai cảm biến siêu âm HC-SR04 đo khoảng cách xe trước cổng (4 chân)
const int CHAN_PHAT_XUNG_SIEU_AM_CONG_VAO         = 17;
const int CHAN_THU_XUNG_SIEU_AM_CONG_VAO          = 16;
const int CHAN_PHAT_XUNG_SIEU_AM_CONG_RA          = 1;
const int CHAN_THU_XUNG_SIEU_AM_CONG_RA           = 2;

// 5. Bốn cảm biến vật cản hồng ngoại tại các ô đỗ P1, P2, P3, P4 và cảm biến lửa (5 chân)
const int TONG_SO_O_DO_XE                         = 4;
const int DANH_SACH_CHAN_CAM_BIEN_HONG_NGOAI[TONG_SO_O_DO_XE] = {18, 47, 20, 21};
const int CHAN_CAM_BIEN_BAO_CHAY                  = 15;

// ============================================================================
// PHẦN B: KHAI BÁO TOÀN BỘ HẰNG SỐ CẤU HÌNH HOẠT ĐỘNG (NHÓM TỰ CHỈNH THEO MÔ HÌNH)
// ============================================================================

// 1. Cấu hình góc quay thanh chắn Barie (Đơn vị: độ và micro-giây)
const int GOC_THANH_CHAN_DONG                     = 90;     // Góc đóng thanh chắn theo mô hình
const int GOC_THANH_CHAN_MO                       = 0;      // Góc mở thanh chắn theo mô hình
const int DO_RONG_XUNG_DONG_CO_TOI_THIEU_MICRO_GIAY = 500;  // Xung tối thiểu giúp Servo quay đủ góc
const int DO_RONG_XUNG_DONG_CO_TOI_DA_MICRO_GIAY    = 2400; // Xung tối đa giúp Servo không bị rung
const unsigned long TRE_DONG_THANH_CHAN_KHOI_DONG_MILI_GIAY = 500; // Giãn cách đóng 2 cổng chống sụt áp

// 2. Công tắc kiểm thử và thông số khoảng cách cảm biến siêu âm (Đơn vị: xăng-ti-mét)
const bool  BAT_BUOC_CO_XE_TRUOC_CONG             = true;   // true: Phải có xe trước cổng mới cho quẹt thẻ
const float KHOANG_CACH_TOI_THIEU_XANG_TI_MET     = 2.0;    // Vùng mù vật lý dưới 2cm của HC-SR04
const float KHOANG_CACH_CO_XE_CONG_VAO_XANG_TI_MET  = 9.0;  // Xe dừng trước cổng vào <= 9cm (tự chỉnh)
const float KHOANG_CACH_DA_QUA_CONG_VAO_XANG_TI_MET = 25.0; // Xe đã qua khỏi cổng vào > 25cm (tự chỉnh)
const float KHOANG_CACH_CO_XE_CONG_RA_XANG_TI_MET   = 8.0;  // Xe dừng trước cổng ra <= 8cm (tự chỉnh)
const float KHOANG_CACH_DA_QUA_CONG_RA_XANG_TI_MET  = 12.0; // Xe đã qua khỏi cổng ra > 12cm (tự chỉnh)

const unsigned long GIOI_HAN_CHO_XUNG_SIEU_AM_MICRO_GIAY = 30000; // Chờ xung phản hồi tối đa 30ms
const float         KHOANG_CACH_KHONG_CO_XUNG           = 999.0;
const unsigned long CHU_KY_DO_SIEU_AM_MILI_GIAY          = 70;    // Đo luân phiên 2 cổng cách nhau 70ms
const unsigned long CHU_KY_BAO_TRANG_THAI_MILI_GIAY      = 1000;  // In số đo định kỳ trên Serial Monitor
const int           SO_LAN_MAT_XUNG_CHO_PHEP_TOI_DA      = 3;     // Bỏ qua tối đa 2 nhịp đo hụt đơn lẻ

// 3. Cấu hình cảm biến hồng ngoại tại 4 ô đỗ và cảnh báo bất thường
const int           MUC_TIN_HIEU_HONG_NGOAI_CO_XE        = HIGH;  // LOW (0) là phát hiện có xe đỗ
const unsigned long TRE_CHONG_NHIEU_HONG_NGOAI_MILI_GIAY = 500;   // Xe dừng trên 0.5 giây mới tính có xe
const unsigned long TRE_CANH_BAO_DO_LECH_O_MILI_GIAY     = 2000;  // Đỗ chèn 2 ô quá 2 giây sẽ báo động
const unsigned long THOI_GIAN_DO_XE_TOI_DA_GIAY          = 60;    // Đỗ quá 60 giây sẽ hiện chữ QUA GIO
const unsigned long CHU_KY_NHAC_CANH_BAO_MILI_GIAY       = 10000; // Nhắc còi cảnh báo mỗi 10 giây

// 4. Cấu hình thời gian điều khiển cổng vào / cổng ra (Đơn vị: mili-giây)
const unsigned long THOI_GIAN_CHONG_DOC_LAP_THE_MILI_GIAY = 1500;  // Chống quẹt trùng thẻ liên tục 1.5s
const unsigned long THOI_GIAN_TRE_DONG_BARIE_MILI_GIAY    = 1500;  // Chờ 1.5s sau khi xe qua mới đóng cổng
const unsigned long THOI_GIAN_CHO_XE_VAO_TOI_DA_MILI_GIAY = 10000; // Quá 10s xe không vào sẽ tự hủy lượt

// 5. Cấu hình bảng giá tính tiền gửi xe tự động (Đơn vị: giây và đồng)
const unsigned long THOI_GIAN_MIEN_PHI_GUI_XE_GIAY        = 5;     // Gửi <= 5 giây thì miễn phí (0 đồng)
const unsigned long CHU_KY_TINH_TIEN_GIAY                 = 10;    // Cứ mỗi 10 giây tính 1 chu kỳ tiền
const long          DON_GIA_MOT_CHU_KY_DONG               = 5000;  // Mỗi chu kỳ có giá 5.000 đồng

// 6. Cấu hình cảm biến báo cháy khẩn cấp (Đơn vị: mili-giây)
const int           MUC_TIN_HIEU_BAO_CHAY                 = LOW;   // LOW (0) là phát hiện ngọn lửa
const unsigned long TRE_XAC_NHAN_BAO_CHAY_MILI_GIAY       = 100;   // Lửa cháy liên tục > 0.1s mới hú còi
const unsigned long THOI_GIAN_GIU_MO_SAU_CHAY_MILI_GIAY   = 3000;  // Giữ mở 2 cổng thêm 3s sau khi tắt lửa

// 7. Cấu hình âm thanh còi báo động phân biệt tình huống (Đơn vị: Hertz và mili-giây)
const int           TAN_SO_COI_XAC_NHAN_HERTZ             = 2200;  // Tiếng bíp cao báo hợp lệ
const int           TAN_SO_COI_THANH_TOAN_CAO_HERTZ       = 2600;  // Tiếng bíp thứ hai lúc tính tiền xong
const int           TAN_SO_COI_BAO_LOI_HERTZ              = 600;   // Tiếng bíp trầm báo từ chối mở cổng
const int           TAN_SO_COI_CANH_BAO_HERTZ             = 1800;  // Tiếng bíp nhắc nhở đỗ lệch / quá giờ
const int           TAN_SO_COI_BAO_CHAY_CAO_HERTZ         = 2400;  // Tần số cao còi hú báo cháy
const int           TAN_SO_COI_BAO_CHAY_THAP_HERTZ        = 1600;  // Tần số thấp còi hú báo cháy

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

// 9. Các hằng số trạng thái hoạt động của từng thanh chắn Barie
const int           TRANG_THAI_CONG_DANG_DONG             = 0;
const int           TRANG_THAI_CONG_MO_CHO_XE_QUA         = 1;
const int           TRANG_THAI_XE_DA_QUA_CHO_DONG_CONG    = 2;

// ============================================================================
// PHẦN C: KHAI BÁO ĐỐI TƯỢNG PHẦN CỨNG VÀ BIẾN TRẠNG THÁI TOÀN CỤC
// ============================================================================

Adafruit_ILI9341 manHinh(
  CHAN_MAN_HINH_CHON_CHIP,
  CHAN_MAN_HINH_DU_LIEU_LENH,
  CHAN_MAN_HINH_DU_LIEU_RA,
  CHAN_MAN_HINH_XUNG_NHIP,
  CHAN_MAN_HINH_KHOI_DONG_LAI
);

MFRC522 dauDocTheVao(CHAN_DAU_DOC_THE_VAO_CHON_CHIP, CHAN_DAU_DOC_THE_VAO_KHOI_DONG_LAI);
MFRC522 dauDocTheRa(CHAN_DAU_DOC_THE_RA_CHON_CHIP, CHAN_DAU_DOC_THE_RA_KHOI_DONG_LAI);

Servo dongCoCongVao;
Servo dongCoCongRa;
Preferences boNhoFlash;

// Mảng lưu danh sách thẻ đang gửi và thời điểm vào bãi (tối đa 4 xe)
String        danhSachMaTheDangGui[TONG_SO_O_DO_XE]      = {"", "", "", ""};
unsigned long thoiDiemVaoCuaTheMiliGiay[TONG_SO_O_DO_XE] = {0, 0, 0, 0};
String        maTheDangChoVaoBai                         = "";

// Mảng theo dõi trạng thái 4 ô đỗ qua cảm biến hồng ngoại
bool          trangThaiODoCoXe[TONG_SO_O_DO_XE]          = {false, false, false, false};
bool          tinHieuThoHongNgoai[TONG_SO_O_DO_XE]       = {false, false, false, false};
unsigned long thoiDiemDoiTinHieuHongNgoai[TONG_SO_O_DO_XE]= {0, 0, 0, 0};
unsigned long thoiDiemBatDauDoTaiO[TONG_SO_O_DO_XE]      = {0, 0, 0, 0};
unsigned long soGiayDaDoTaiO[TONG_SO_O_DO_XE]            = {0, 0, 0, 0};
int           soODoTrongTheoCamBien                      = TONG_SO_O_DO_XE;
int           viTriODoDangGoiY                           = -1;

// Biến lưu khoảng cách 2 cảm biến siêu âm
float         khoangCachSieuAmVaoXangTiMet               = KHOANG_CACH_KHONG_CO_XUNG;
float         khoangCachSieuAmRaXangTiMet                = KHOANG_CACH_KHONG_CO_XUNG;

// Biến quản lý trạng thái thanh chắn cổng vào và cổng ra
int           trangThaiCongVao                           = TRANG_THAI_CONG_DANG_DONG;
unsigned long boDemThoiGianCongVao                       = 0;
unsigned long thoiDiemQuetTheVaoGanNhat                  = 0;

int           trangThaiCongRa                            = TRANG_THAI_CONG_DANG_DONG;
unsigned long boDemThoiGianCongRa                        = 0;
unsigned long thoiDiemQuetTheRaGanNhat                   = 0;

// Biến quản lý báo cháy và cảnh báo bất thường
bool          dangBaoDongChay                            = false;
unsigned long thoiDiemPhatHienLuaDauTien                 = 0;
unsigned long thoiDiemConThayLuaGanNhat                  = 0;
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

// Phát âm thanh phân biệt 4 tình huống thực tế
void phatAmThanhPhanBiet(int loaiAmThanh) {
  if (loaiAmThanh == 1) {
    // Xe vào hợp lệ: 1 tiếng bíp cao ngắn
    tone(CHAN_COI_BAO_DONG, TAN_SO_COI_XAC_NHAN_HERTZ, 150);
  } else if (loaiAmThanh == 2) {
    // Xe ra và thanh toán xong: 2 tiếng bíp cao liên tiếp
    tone(CHAN_COI_BAO_DONG, TAN_SO_COI_XAC_NHAN_HERTZ, 100);
    delay(120);
    tone(CHAN_COI_BAO_DONG, TAN_SO_COI_THANH_TOAN_CAO_HERTZ, 140);
  } else if (loaiAmThanh == 3) {
    // Từ chối mở cổng (thẻ lỗi, bãi đầy, chưa có xe): 1 tiếng bíp trầm dài
    tone(CHAN_COI_BAO_DONG, TAN_SO_COI_BAO_LOI_HERTZ, 450);
  } else if (loaiAmThanh == 4) {
    // Cảnh báo đỗ lệch ô / quá giờ: 3 tiếng bíp ngắn ngắt quãng
    for (int i = 0; i < 3; i++) {
      tone(CHAN_COI_BAO_DONG, TAN_SO_COI_CANH_BAO_HERTZ, 90);
      delay(130);
    }
  }
}

void dieuKhienThanhChanVao(bool moCong) {
  if (moCong) {
    dongCoCongVao.write(GOC_THANH_CHAN_MO);
  } else {
    dongCoCongVao.write(GOC_THANH_CHAN_DONG);
  }
  canCapNhatKhungThongBao = true;
}

void dieuKhienThanhChanRa(bool moCong) {
  if (moCong) {
    dongCoCongRa.write(GOC_THANH_CHAN_MO);
  } else {
    dongCoCongRa.write(GOC_THANH_CHAN_DONG);
  }
  canCapNhatKhungThongBao = true;
}

// Nạp dữ liệu đã lưu từ bộ nhớ Flash khi bật nguồn
void napDuLieuTuBoNhoFlash() {
  boNhoFlash.begin(TEN_VUNG_LUU_TRU_FLASH, false);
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
      danhSachMaTheDangGui[i] = maTheMoi;
      thoiDiemVaoCuaTheMiliGiay[i] = millis();
      String tenKhoa = "the_" + String(i);
      boNhoFlash.putString(tenKhoa.c_str(), maTheMoi);
      return true;
    }
  }
  return false;
}

void xoaTheKhoiDanhSach(int viTriTrongMang) {
  if (viTriTrongMang >= 0 && viTriTrongMang < TONG_SO_O_DO_XE) {
    danhSachMaTheDangGui[viTriTrongMang] = "";
    thoiDiemVaoCuaTheMiliGiay[viTriTrongMang] = 0;
    String tenKhoa = "the_" + String(viTriTrongMang);
    boNhoFlash.putString(tenKhoa.c_str(), "");
  }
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

      if (soGiayDaDoTaiO[i] >= THOI_GIAN_DO_XE_TOI_DA_GIAY) {
        manHinh.setCursor(toaDoX + 14, toaDoY + 60);
        manHinh.print("QUA GIO");
      } else {
        manHinh.setTextSize(2);
        String chuThoiGian = String(soGiayDaDoTaiO[i]) + "s";
        int leTrai = (chuThoiGian.length() >= 4) ? 11 : 17;
        manHinh.setCursor(toaDoX + leTrai, toaDoY + 56);
        manHinh.print(chuThoiGian);
      }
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
  manHinh.print((trangThaiCongVao != TRANG_THAI_CONG_DANG_DONG) ? "MO" : "DONG");
  manHinh.print(" | RA: ");
  manHinh.print((trangThaiCongRa != TRANG_THAI_CONG_DANG_DONG) ? "MO" : "DONG");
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
String docMaTheTuDauDoc(MFRC522& dauDoc) {
  String chuoiMaThe = "";
  for (byte i = 0; i < dauDoc.uid.size; i++) {
    if (dauDoc.uid.uidByte[i] < 0x10) {
      chuoiMaThe += "0";
    }
    chuoiMaThe += String(dauDoc.uid.uidByte[i], HEX);
  }
  chuoiMaThe.toUpperCase();
  return chuoiMaThe;
}

// Đo khoảng cách bằng cảm biến siêu âm HC-SR04 (Đơn vị: xăng-ti-mét)
float doKhoangCachSieuAmXangTiMet(int chanPhatXung, int chanThuXung) {
  digitalWrite(chanPhatXung, LOW);
  delayMicroseconds(2);
  digitalWrite(chanPhatXung, HIGH);
  delayMicroseconds(10);
  digitalWrite(chanPhatXung, LOW);

  long doRongXungMicroGiay = pulseIn(chanThuXung, HIGH, GIOI_HAN_CHO_XUNG_SIEU_AM_MICRO_GIAY);
  if (doRongXungMicroGiay == 0) {
    return -1.0;
  }
  return (doRongXungMicroGiay * 0.0343) / 2.0;
}

// 1. Luồng ưu tiên cao nhất: Kiểm tra an toàn cháy nổ
bool xuLyAnToanPhongChayChuaChay() {
  bool phatHienLua = (digitalRead(CHAN_CAM_BIEN_BAO_CHAY) == MUC_TIN_HIEU_BAO_CHAY);

  if (phatHienLua) {
    if (thoiDiemPhatHienLuaDauTien == 0) {
      thoiDiemPhatHienLuaDauTien = millis();
    }
    thoiDiemConThayLuaGanNhat = millis();

    if (!dangBaoDongChay && (millis() - thoiDiemPhatHienLuaDauTien >= TRE_XAC_NHAN_BAO_CHAY_MILI_GIAY)) {
      dangBaoDongChay = true;
      Serial.println("[BAO CHAY] Tam dung do sieu am va xu ly the.");
      dieuKhienThanhChanVao(true);
      delay(200);
      dieuKhienThanhChanRa(true);
      veManHinhCanhBaoChayKhanCap();
    }

    if (dangBaoDongChay) {
      static unsigned long thoiDiemDoiTongCoi = 0;
      static bool dangPhatTongCao = false;
      if (millis() - thoiDiemDoiTongCoi >= 250) {
        thoiDiemDoiTongCoi = millis();
        dangPhatTongCao = !dangPhatTongCao;
        tone(CHAN_COI_BAO_DONG, dangPhatTongCao ? TAN_SO_COI_BAO_CHAY_CAO_HERTZ : TAN_SO_COI_BAO_CHAY_THAP_HERTZ);
      }
      return true;
    }
  } else {
    thoiDiemPhatHienLuaDauTien = 0;
  }

  if (dangBaoDongChay) {
    if (millis() - thoiDiemConThayLuaGanNhat >= THOI_GIAN_GIU_MO_SAU_CHAY_MILI_GIAY) {
      dangBaoDongChay = false;
      noTone(CHAN_COI_BAO_DONG);
      dieuKhienThanhChanVao(false);
      delay(200);
      dieuKhienThanhChanRa(false);

      trangThaiCongVao = TRANG_THAI_CONG_DANG_DONG;
      trangThaiCongRa = TRANG_THAI_CONG_DANG_DONG;
      dongThongBaoHienTai = "AN TOAN - SAN SANG";
      mauThongBaoHienTai = MAU_THANH_TIEU_DE;
      canVeLaiToanBoManHinh = true;
    } else {
      return true;
    }
  }
  return false;
}

// 2. Cập nhật 4 ô đỗ hồng ngoại, bộ đếm giây trực tiếp và cảnh báo đỗ lệch / quá giờ
void capNhatGiamSatBonODo() {
  int demOTrong = 0;
  int demOCoXe = 0;
  bool coXeDoQuaGio = false;

  for (int i = 0; i < TONG_SO_O_DO_XE; i++) {
    bool docCoXe = (digitalRead(DANH_SACH_CHAN_CAM_BIEN_HONG_NGOAI[i]) == MUC_TIN_HIEU_HONG_NGOAI_CO_XE);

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
      if (soGiayDaDoTaiO[i] >= THOI_GIAN_DO_XE_TOI_DA_GIAY) {
        coXeDoQuaGio = true;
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
    if (coXeDoQuaGio && millis() - thoiDiemNhacCanhBaoGanNhat >= CHU_KY_NHAC_CANH_BAO_MILI_GIAY) {
      thoiDiemNhacCanhBaoGanNhat = millis();
      capNhatThongBaoManHinh("CANH BAO: XE QUA GIO!", MAU_VIEN_O_GOI_Y);
      phatAmThanhPhanBiet(4);
    }
  }
}

// 3. Đo luân phiên 2 cảm biến siêu âm cổng vào và cổng ra
void capNhatHaiCamBienSieuAm() {
  static unsigned long thoiDiemDoGanNhat = 0;
  static bool luotDoCongVao = true;
  static int demMatXungVao = 0;
  static int demMatXungRa = 0;

  if (millis() - thoiDiemDoGanNhat >= CHU_KY_DO_SIEU_AM_MILI_GIAY) {
    thoiDiemDoGanNhat = millis();
    if (luotDoCongVao) {
      float ketQua = doKhoangCachSieuAmXangTiMet(CHAN_PHAT_XUNG_SIEU_AM_CONG_VAO, CHAN_THU_XUNG_SIEU_AM_CONG_VAO);
      if (ketQua > 0.0) {
        khoangCachSieuAmVaoXangTiMet = ketQua;
        demMatXungVao = 0;
      } else {
        demMatXungVao++;
        if (demMatXungVao >= SO_LAN_MAT_XUNG_CHO_PHEP_TOI_DA) {
          khoangCachSieuAmVaoXangTiMet = KHOANG_CACH_KHONG_CO_XUNG;
        }
      }
    } else {
      float ketQua = doKhoangCachSieuAmXangTiMet(CHAN_PHAT_XUNG_SIEU_AM_CONG_RA, CHAN_THU_XUNG_SIEU_AM_CONG_RA);
      if (ketQua > 0.0) {
        khoangCachSieuAmRaXangTiMet = ketQua;
        demMatXungRa = 0;
      } else {
        demMatXungRa++;
        if (demMatXungRa >= SO_LAN_MAT_XUNG_CHO_PHEP_TOI_DA) {
          khoangCachSieuAmRaXangTiMet = KHOANG_CACH_KHONG_CO_XUNG;
        }
      }
    }
    luotDoCongVao = !luotDoCongVao;
  }
}

void inTrangThaiCamBien(const char* tenCong, float khoangCach, float nguongCoXe) {
  if (khoangCach == KHOANG_CACH_KHONG_CO_XUNG) {
    Serial.printf("[HC %s] MAT XUNG ECHO\n", tenCong);
    return;
  }

  const bool coXe = khoangCach >= KHOANG_CACH_TOI_THIEU_XANG_TI_MET && khoangCach <= nguongCoXe;
  Serial.printf("[HC %s] %.1f cm | %s\n", tenCong, khoangCach, coXe ? "CO XE" : "CHUA CO XE");
}

// 4. Xử lý luồng xe vào: Quẹt thẻ, gợi ý ô trống gần nhất và đóng/mở thanh chắn chống kẹt
void xuLyLuongXeVao() {
  if (dauDocTheVao.PICC_IsNewCardPresent() && dauDocTheVao.PICC_ReadCardSerial()) {
    String maThe = docMaTheTuDauDoc(dauDocTheVao);
    dauDocTheVao.PICC_HaltA();
    dauDocTheVao.PCD_StopCrypto1();

    if (thoiDiemQuetTheVaoGanNhat == 0 || millis() - thoiDiemQuetTheVaoGanNhat >= THOI_GIAN_CHONG_DOC_LAP_THE_MILI_GIAY) {
      thoiDiemQuetTheVaoGanNhat = millis();
      Serial.printf("[RFID VAO] UID = %s\n", maThe.c_str());

      bool coXeTruocCong = (khoangCachSieuAmVaoXangTiMet >= KHOANG_CACH_TOI_THIEU_XANG_TI_MET &&
                            khoangCachSieuAmVaoXangTiMet <= KHOANG_CACH_CO_XE_CONG_VAO_XANG_TI_MET);

      if (timViTriTheTrongDanhSach(maThe) != -1) {
        phatAmThanhPhanBiet(3);
        capNhatThongBaoManHinh("THE DA O TRONG BAI!", MAU_VIEN_O_CO_XE);
      } else if (demSoTheDangGuiTrongBai() >= TONG_SO_O_DO_XE || soODoTrongTheoCamBien <= 0) {
        phatAmThanhPhanBiet(3);
        capNhatThongBaoManHinh("BAI XE DA DAY (4/4)!", MAU_VIEN_O_CO_XE);
      } else if (BAT_BUOC_CO_XE_TRUOC_CONG && !coXeTruocCong) {
        phatAmThanhPhanBiet(3);
        capNhatThongBaoManHinh(khoangCachSieuAmVaoXangTiMet == KHOANG_CACH_KHONG_CO_XUNG
                                ? "SIEU AM VAO MAT XUNG"
                                : "CHUA CO XE TRUOC CONG", MAU_VIEN_O_GOI_Y);
      } else if (trangThaiCongVao == TRANG_THAI_CONG_DANG_DONG) {
        if (luuTheMoiVaoBai(maThe)) {
          // Tìm ô trống gần cổng nhất (P1 -> P4) để gợi ý
          viTriODoDangGoiY = -1;
          for (int i = 0; i < TONG_SO_O_DO_XE; i++) {
            if (!trangThaiODoCoXe[i]) {
              viTriODoDangGoiY = i;
              break;
            }
          }

          phatAmThanhPhanBiet(1);
          maTheDangChoVaoBai = maThe;
          trangThaiCongVao = TRANG_THAI_CONG_MO_CHO_XE_QUA;
          boDemThoiGianCongVao = millis();
          canCapNhatKhuVucODo = true;
          dieuKhienThanhChanVao(true);

          if (viTriODoDangGoiY != -1) {
            capNhatThongBaoManHinh("MO CONG VAO -> O P" + String(viTriODoDangGoiY + 1), MAU_VIEN_O_TRONG);
          } else {
            capNhatThongBaoManHinh("MO CONG VAO: #" + maThe.substring(maThe.length() - 4), MAU_VIEN_O_TRONG);
          }
        }
      }
    }
  }

  // Quản lý đóng thanh chắn cổng vào tự động
  switch (trangThaiCongVao) {
    case TRANG_THAI_CONG_MO_CHO_XE_QUA:
      if (!BAT_BUOC_CO_XE_TRUOC_CONG || khoangCachSieuAmVaoXangTiMet > KHOANG_CACH_DA_QUA_CONG_VAO_XANG_TI_MET) {
        trangThaiCongVao = TRANG_THAI_XE_DA_QUA_CHO_DONG_CONG;
        boDemThoiGianCongVao = millis();
      } else if (millis() - boDemThoiGianCongVao >= THOI_GIAN_CHO_XE_VAO_TOI_DA_MILI_GIAY) {
        // Hủy lượt nếu xe không chịu đi vào sau thời gian quy định
        int viTriCanHuy = timViTriTheTrongDanhSach(maTheDangChoVaoBai);
        xoaTheKhoiDanhSach(viTriCanHuy);
        maTheDangChoVaoBai = "";
        viTriODoDangGoiY = -1;
        trangThaiCongVao = TRANG_THAI_CONG_DANG_DONG;
        canCapNhatKhuVucODo = true;
        dieuKhienThanhChanVao(false);
        capNhatThongBaoManHinh("QUA GIO - HUY LUOT VAO", MAU_VIEN_O_GOI_Y);
      }
      break;

    case TRANG_THAI_XE_DA_QUA_CHO_DONG_CONG:
      // Chống kẹt thanh chắn: nếu xe lùi lại hoặc có xe bám sát thì giữ mở cổng
      if (BAT_BUOC_CO_XE_TRUOC_CONG && khoangCachSieuAmVaoXangTiMet <= KHOANG_CACH_CO_XE_CONG_VAO_XANG_TI_MET) {
        trangThaiCongVao = TRANG_THAI_CONG_MO_CHO_XE_QUA;
      } else if (millis() - boDemThoiGianCongVao >= THOI_GIAN_TRE_DONG_BARIE_MILI_GIAY) {
        maTheDangChoVaoBai = "";
        trangThaiCongVao = TRANG_THAI_CONG_DANG_DONG;
        dieuKhienThanhChanVao(false);
        capNhatThongBaoManHinh("XE DA VAO - DONG CONG", MAU_THANH_TIEU_DE);
      }
      break;
  }
}

// 5. Xử lý luồng xe ra: Đối chiếu thẻ, tính tiền đơn giản và lưu lịch sử xe vừa ra
void xuLyLuongXeRa() {
  if (dauDocTheRa.PICC_IsNewCardPresent() && dauDocTheRa.PICC_ReadCardSerial()) {
    String maThe = docMaTheTuDauDoc(dauDocTheRa);
    dauDocTheRa.PICC_HaltA();
    dauDocTheRa.PCD_StopCrypto1();

    if (thoiDiemQuetTheRaGanNhat == 0 || millis() - thoiDiemQuetTheRaGanNhat >= THOI_GIAN_CHONG_DOC_LAP_THE_MILI_GIAY) {
      thoiDiemQuetTheRaGanNhat = millis();
      Serial.printf("[RFID RA] UID = %s\n", maThe.c_str());

      bool coXeTruocCong = (khoangCachSieuAmRaXangTiMet >= KHOANG_CACH_TOI_THIEU_XANG_TI_MET &&
                            khoangCachSieuAmRaXangTiMet <= KHOANG_CACH_CO_XE_CONG_RA_XANG_TI_MET);

      int viTriThe = timViTriTheTrongDanhSach(maThe);

      if (BAT_BUOC_CO_XE_TRUOC_CONG && !coXeTruocCong) {
        phatAmThanhPhanBiet(3);
        capNhatThongBaoManHinh("CHUA CO XE CONG RA", MAU_VIEN_O_GOI_Y);
      } else if (viTriThe == -1) {
        phatAmThanhPhanBiet(3);
        capNhatThongBaoManHinh("THE CHUA VAO BAI!", MAU_VIEN_O_CO_XE);
      } else if (trangThaiCongRa == TRANG_THAI_CONG_DANG_DONG) {
        // Tính tổng thời gian gửi xe (giây)
        unsigned long tongThoiGianGuiGiay = (millis() - thoiDiemVaoCuaTheMiliGiay[viTriThe]) / 1000;

        // Tính tiền gửi xe đơn giản bằng phép chia nguyên và phép nhân cơ bản
        long tienPhiPhaiTraDong = 0;
        if (tongThoiGianGuiGiay > THOI_GIAN_MIEN_PHI_GUI_XE_GIAY) {
          long soChuKyTinhTien = tongThoiGianGuiGiay / CHU_KY_TINH_TIEN_GIAY;
          if (soChuKyTinhTien < 1) {
            soChuKyTinhTien = 1;
          }
          tienPhiPhaiTraDong = soChuKyTinhTien * DON_GIA_MOT_CHU_KY_DONG;
        }

        // Lưu lịch sử xe vừa ra và cộng dồn tổng doanh thu
        String bonKyTuCuoi = maThe.substring(maThe.length() - 4);
        String chuoiTien = dinhDangTienVietNam(tienPhiPhaiTraDong);
        thongTinXeVuaRaGanNhat = "#" + bonKyTuCuoi + " | " + String(tongThoiGianGuiGiay) + "S | " + chuoiTien + "D";
        tongDoanhThuDong += tienPhiPhaiTraDong;

        boNhoFlash.putString("xe_vua_ra", thongTinXeVuaRaGanNhat);
        boNhoFlash.putLong("doanh_thu", tongDoanhThuDong);

        // Xóa mã thẻ khỏi danh sách đang gửi để dùng lại cho lượt sau
        xoaTheKhoiDanhSach(viTriThe);

        phatAmThanhPhanBiet(2);
        trangThaiCongRa = TRANG_THAI_CONG_MO_CHO_XE_QUA;
        boDemThoiGianCongRa = millis();
        canCapNhatKhuVucODo = true;
        dieuKhienThanhChanRa(true);
        capNhatThongBaoManHinh("PHI: " + chuoiTien + " DONG", MAU_VIEN_O_TRONG);
      }
    }
  }

  // Quản lý đóng thanh chắn cổng ra tự động
  switch (trangThaiCongRa) {
    case TRANG_THAI_CONG_MO_CHO_XE_QUA:
      if (!BAT_BUOC_CO_XE_TRUOC_CONG || khoangCachSieuAmRaXangTiMet > KHOANG_CACH_DA_QUA_CONG_RA_XANG_TI_MET) {
        trangThaiCongRa = TRANG_THAI_XE_DA_QUA_CHO_DONG_CONG;
        boDemThoiGianCongRa = millis();
      } else if (millis() - boDemThoiGianCongRa >= THOI_GIAN_CHO_XE_VAO_TOI_DA_MILI_GIAY) {
        trangThaiCongRa = TRANG_THAI_CONG_DANG_DONG;
        dieuKhienThanhChanRa(false);
        capNhatThongBaoManHinh("SAN SANG DON XE", MAU_THANH_TIEU_DE);
      }
      break;

    case TRANG_THAI_XE_DA_QUA_CHO_DONG_CONG:
      if (BAT_BUOC_CO_XE_TRUOC_CONG && khoangCachSieuAmRaXangTiMet <= KHOANG_CACH_CO_XE_CONG_RA_XANG_TI_MET) {
        trangThaiCongRa = TRANG_THAI_CONG_MO_CHO_XE_QUA;
      } else if (millis() - boDemThoiGianCongRa >= THOI_GIAN_TRE_DONG_BARIE_MILI_GIAY) {
        trangThaiCongRa = TRANG_THAI_CONG_DANG_DONG;
        dieuKhienThanhChanRa(false);
        capNhatThongBaoManHinh("XE DA RA - DONG CONG", MAU_THANH_TIEU_DE);
      }
      break;
  }
}

// Kiểm tra lệnh RESET qua cổng Serial (nếu cắm máy tính để dọn bãi trước giờ chấm)
void kiemTraLenhLamMoiTuMayTinh() {
  if (Serial.available() > 0) {
    String lenhNhanDuoc = Serial.readStringUntil('\n');
    lenhNhanDuoc.trim();
    lenhNhanDuoc.toUpperCase();
    if (lenhNhanDuoc == "RESET") {
      xoaTrangToanBoDuLieu();
    }
  }
}

// ============================================================================
// PHẦN G: CHƯƠNG TRÌNH CHÍNH (SETUP VÀ LOOP)
// ============================================================================

void setup() {
  Serial.begin(TOC_DO_TRUYEN_CONG_MAY_TINH);
  Serial.println("[BAI DO XE] Khoi dong chuong trinh tich hop.");

  // 1. Nạp danh sách thẻ đang gửi, doanh thu và lịch sử từ bộ nhớ Flash
  napDuLieuTuBoNhoFlash();

  // 2. Cấu hình các chân vào/ra cho cảm biến và còi
  pinMode(CHAN_CAM_BIEN_BAO_CHAY, INPUT);
  pinMode(CHAN_COI_BAO_DONG, OUTPUT);
  digitalWrite(CHAN_COI_BAO_DONG, LOW);

  for (int i = 0; i < TONG_SO_O_DO_XE; i++) {
    pinMode(DANH_SACH_CHAN_CAM_BIEN_HONG_NGOAI[i], INPUT);
  }

  pinMode(CHAN_PHAT_XUNG_SIEU_AM_CONG_VAO, OUTPUT);
  digitalWrite(CHAN_PHAT_XUNG_SIEU_AM_CONG_VAO, LOW);
  pinMode(CHAN_THU_XUNG_SIEU_AM_CONG_VAO, INPUT);
  pinMode(CHAN_PHAT_XUNG_SIEU_AM_CONG_RA, OUTPUT);
  digitalWrite(CHAN_PHAT_XUNG_SIEU_AM_CONG_RA, LOW);
  pinMode(CHAN_THU_XUNG_SIEU_AM_CONG_RA, INPUT);

  // 3. Khởi động và đóng 2 thanh chắn giãn cách 500ms để chống sụt áp
  dongCoCongVao.attach(CHAN_DONG_CO_CONG_VAO, DO_RONG_XUNG_DONG_CO_TOI_THIEU_MICRO_GIAY, DO_RONG_XUNG_DONG_CO_TOI_DA_MICRO_GIAY);
  dieuKhienThanhChanVao(false);
  delay(TRE_DONG_THANH_CHAN_KHOI_DONG_MILI_GIAY);

  dongCoCongRa.attach(CHAN_DONG_CO_CONG_RA, DO_RONG_XUNG_DONG_CO_TOI_THIEU_MICRO_GIAY, DO_RONG_XUNG_DONG_CO_TOI_DA_MICRO_GIAY);
  dieuKhienThanhChanRa(false);
  delay(TRE_DONG_THANH_CHAN_KHOI_DONG_MILI_GIAY);

  // 4. Khởi tạo màn hình TFT ILI9341 (SPI phần mềm) và vẽ giao diện nền sáng
  manHinh.begin();
  manHinh.setRotation(HUONG_XOAY_MAN_HINH);
  veKhungNenGiaoDienTinh();

  // 5. Khởi tạo 2 đầu đọc thẻ RFID-RC522 (SPI phần cứng)
  pinMode(CHAN_DAU_DOC_THE_VAO_CHON_CHIP, OUTPUT);
  pinMode(CHAN_DAU_DOC_THE_RA_CHON_CHIP, OUTPUT);
  digitalWrite(CHAN_DAU_DOC_THE_VAO_CHON_CHIP, HIGH);
  digitalWrite(CHAN_DAU_DOC_THE_RA_CHON_CHIP, HIGH);

  SPI.begin(CHAN_DAU_DOC_THE_XUNG_NHIP, CHAN_DAU_DOC_THE_DU_LIEU_VAO, CHAN_DAU_DOC_THE_DU_LIEU_RA, -1);
  dauDocTheVao.PCD_Init();
  dauDocTheVao.PCD_SetAntennaGain(dauDocTheVao.RxGain_max);

  dauDocTheRa.PCD_Init();
  dauDocTheRa.PCD_SetAntennaGain(dauDocTheRa.RxGain_max);
  Serial.printf("[RFID] VAO version=0x%02X | RA version=0x%02X\n",
                static_cast<unsigned int>(dauDocTheVao.PCD_ReadRegister(MFRC522::VersionReg)),
                static_cast<unsigned int>(dauDocTheRa.PCD_ReadRegister(MFRC522::VersionReg)));

  phatAmThanhPhanBiet(1);
}

void loop() {
  // Ưu tiên 1: An toàn phòng cháy chữa cháy (ngắt ngang mọi trạng thái khác)
  if (xuLyAnToanPhongChayChuaChay()) {
    return;
  }

  // Khôi phục giao diện nền nếu vừa thoát khỏi trạng thái báo cháy
  if (canVeLaiToanBoManHinh) {
    veKhungNenGiaoDienTinh();
  }

  // Kiểm tra lệnh làm mới dữ liệu (nếu có cắm máy tính)
  kiemTraLenhLamMoiTuMayTinh();

  // Cập nhật các cảm biến và điều khiển song song cổng vào / cổng ra
  capNhatGiamSatBonODo();
  capNhatHaiCamBienSieuAm();
  static unsigned long lanBaoTrangThai = 0;
  if (millis() - lanBaoTrangThai >= CHU_KY_BAO_TRANG_THAI_MILI_GIAY) {
    lanBaoTrangThai = millis();
    inTrangThaiCamBien("VAO", khoangCachSieuAmVaoXangTiMet, KHOANG_CACH_CO_XE_CONG_VAO_XANG_TI_MET);
    inTrangThaiCamBien("RA", khoangCachSieuAmRaXangTiMet, KHOANG_CACH_CO_XE_CONG_RA_XANG_TI_MET);
  }
  xuLyLuongXeVao();
  xuLyLuongXeRa();

  // Cập nhật màn hình TFT (chỉ vẽ lại đúng vùng có dữ liệu thay đổi)
  capNhatHienThiODoVaChoTrong();
  capNhatKhungThongBaoPhiaDuoi();
}
