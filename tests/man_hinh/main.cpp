#include <Arduino.h>
#include <Adafruit_ILI9341.h>

constexpr int TFT_CS = 10;
constexpr int TFT_DC = 11;
constexpr int TFT_MOSI = 12;
constexpr int TFT_SCK = 13;
constexpr int TFT_RST = -1;  // RESET noi 3V3, thu vien reset qua SPI.
constexpr unsigned long THOI_GIAN_HIEN_MS = 2000;
constexpr int SO_O_DO = 4;
constexpr uint16_t NEN = 0xF7BE;
constexpr uint16_t TIEU_DE = 0x039B;
constexpr uint16_t TRANG = 0xFFFF;
constexpr uint16_t VIEN_KHUNG = 0xCE79;
constexpr uint16_t CHU_DEN = 0x18E3;
constexpr uint16_t CHU_PHU = 0x5AEB;
constexpr uint16_t NEN_TRONG = 0xD7F6;
constexpr uint16_t VIEN_TRONG = 0x0568;
constexpr uint16_t NEN_GOI_Y = 0xFFF0;
constexpr uint16_t VIEN_GOI_Y = 0xFD20;
constexpr uint16_t NEN_CO_XE = 0xFECD;
constexpr uint16_t VIEN_CO_XE = 0xD8A7;
constexpr uint16_t NEN_BAO_CHAY = 0xF800;

Adafruit_ILI9341 manHinh(TFT_CS, TFT_DC, TFT_MOSI, TFT_SCK, TFT_RST);

struct TrangThaiMau {
  const char* thongBao;
  uint16_t mau;
  int soGiayDo[SO_O_DO];  // -1 la o trong.
  int soChoTrong;
  int oGoiY;  // Chi so tu 0. -1 la khong goi y.
  bool congVaoMo;
  bool congRaMo;
  const char* xeVuaRa = "CHUA CO DU LIEU";
  const char* doanhThu = "0";
};

constexpr TrangThaiMau CAC_TRANG_THAI[] = {
    {"SAN SANG DON XE", TIEU_DE, {-1, -1, -1, -1}, 4, -1, false, false},
    {"MO CONG VAO -> O P1", VIEN_TRONG, {-1, -1, -1, -1}, 3, 0, true, false},
    {"XE DA VAO - DONG CONG", TIEU_DE, {12, -1, -1, -1}, 3, -1, false, false},
    {"THE DA O TRONG BAI!", VIEN_CO_XE, {16, 8, 5, -1}, 1, -1, false, false},
    {"BAI XE DA DAY (4/4)!", VIEN_CO_XE, {24, 16, 9, 3}, 0, -1, false, false},
    {"CANH BAO: DO LECH O!", VIEN_GOI_Y, {28, 20, 13, -1}, 1, -1, false, false},
    {"THE CHUA VAO BAI!", VIEN_CO_XE, {66, 24, 17, -1}, 1, -1, false, false},
    {"PHI: 10.000 DONG", VIEN_TRONG, {68, -1, 19, -1}, 2, -1, false, true,
     "#4B41 | 24S | 10.000D", "10.000"},
    {"XE DA RA - DONG CONG", TIEU_DE, {70, -1, 21, -1}, 2, -1, false, false,
     "#4B41 | 24S | 10.000D", "10.000"},
};

void veChu(int x, int y, uint8_t coChu, uint16_t mau, const char* noiDung) {
  manHinh.setCursor(x, y);
  manHinh.setTextSize(coChu);
  manHinh.setTextColor(mau);
  manHinh.print(noiDung);
}

void veKhungNen() {
  manHinh.fillScreen(NEN);
  manHinh.fillRect(0, 0, 320, 36, TIEU_DE);
  veChu(10, 10, 2, TRANG, "BAI DO XE");
  manHinh.fillRoundRect(8, 140, 304, 92, 8, TRANG);
  manHinh.drawRoundRect(8, 140, 304, 92, 8, VIEN_KHUNG);
  manHinh.drawFastHLine(16, 172, 288, VIEN_KHUNG);
  manHinh.drawFastHLine(16, 196, 288, VIEN_KHUNG);
}

void veBangDoXe(const TrangThaiMau& trangThai) {
  const int soCho = trangThai.soChoTrong;
  const uint16_t mauHuyHieu = soCho == 0 ? VIEN_CO_XE : (soCho == 1 ? VIEN_GOI_Y : VIEN_TRONG);
  manHinh.fillRoundRect(162, 4, 150, 28, 6, mauHuyHieu);
  veChu(168, 10, 2, TRANG, soCho == 0 ? "DA DAY: " : (soCho == 1 ? "SAP DAY: " : "TRONG: "));
  manHinh.print(soCho);
  manHinh.print("/4");

  for (int i = 0; i < SO_O_DO; ++i) {
    const int x = 8 + i * 77;
    constexpr int y = 44;
    const int soGiay = trangThai.soGiayDo[i];
    const bool coXe = soGiay >= 0;
    const bool goiY = !coXe && trangThai.oGoiY == i;
    const uint16_t mauNen = coXe ? NEN_CO_XE : (goiY ? NEN_GOI_Y : NEN_TRONG);
    const uint16_t mauVien = coXe ? VIEN_CO_XE : (goiY ? VIEN_GOI_Y : VIEN_TRONG);
    manHinh.fillRoundRect(x, y, 71, 88, 8, mauNen);
    manHinh.drawRoundRect(x, y, 71, 88, 8, mauVien);
    veChu(x + 23, y + 10, 2, CHU_DEN, "P");
    manHinh.print(i + 1);

    if (coXe) {
      veChu(x + 20, y + 38, 1, mauVien, "CO XE");
      veChu(x + 17, y + 56, 2, mauVien, "");
      manHinh.print(soGiay);
      manHinh.print("s");
    } else {
      veChu(x + (goiY ? 14 : 20), y + 46, 1, mauVien, goiY ? "MOI VAO" : "TRONG");
    }
  }

  manHinh.fillRect(12, 144, 296, 24, TRANG);
  veChu(16, 148, 2, trangThai.mau, trangThai.thongBao);
  manHinh.fillRect(12, 176, 296, 16, TRANG);
  veChu(16, 180, 1, TIEU_DE, "XE VUA RA: ");
  manHinh.print(trangThai.xeVuaRa);
  manHinh.fillRect(12, 202, 296, 24, TRANG);
  veChu(16, 208, 1, CHU_PHU, "VAO: ");
  manHinh.print(trangThai.congVaoMo ? "MO" : "DONG");
  manHinh.print(" | RA: ");
  manHinh.print(trangThai.congRaMo ? "MO" : "DONG");
  manHinh.print(" | TONG: ");
  manHinh.print(trangThai.doanhThu);
  manHinh.print("D");
}

void veBaoChay() {
  manHinh.fillScreen(NEN_BAO_CHAY);
  manHinh.drawRect(6, 6, 308, 228, TRANG);
  manHinh.drawRect(8, 8, 304, 224, TRANG);
  veChu(32, 48, 3, TRANG, "CANH BAO CHAY!");
  veChu(26, 110, 2, TRANG, "MO TOAN BO 2 CONG");
  veChu(38, 145, 2, TRANG, "DE THOAT HIEM!");
}

void setup() {
  Serial.begin(115200);
  manHinh.begin();
  manHinh.setRotation(1);
}

void loop() {
  veKhungNen();
  for (const TrangThaiMau& trangThai : CAC_TRANG_THAI) {
    veBangDoXe(trangThai);
    Serial.printf("[TFT] %s\n", trangThai.thongBao);
    delay(THOI_GIAN_HIEN_MS);
  }
  veBaoChay();
  Serial.println("[TFT] CANH BAO CHAY!");
  delay(THOI_GIAN_HIEN_MS);
}
