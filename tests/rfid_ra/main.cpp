#include <Arduino.h>

#include <MFRC522DriverPinSimple.h>
#include <MFRC522DriverSPI.h>
#include <MFRC522v2.h>
#include <SPI.h>

constexpr int RFID_SS = 2;
constexpr int RFID_SCK = 42;
constexpr int RFID_MOSI = 41;
constexpr int RFID_MISO = 40;
constexpr int RFID_RST = 39;
constexpr int RFID_RST_VAO = 16;

SPIClass spiRa(HSPI);
MFRC522DriverPinSimple chanChonRfid(RFID_SS);
const SPISettings cauHinhRfid(1000000, MSBFIRST, SPI_MODE0);
MFRC522DriverSPI driver(chanChonRfid, spiRa, cauHinhRfid);
MFRC522 rfid(driver);
bool spiSanSang = false;
bool rfidSanSang = false;
unsigned int phienBan = 0;
unsigned int modWidth = 0;
unsigned int tPrescaler = 0;
unsigned int txControl = 0;

void inTrangThaiRfid() {
  if (!spiSanSang) {
    Serial.println("[RFID RA] LOI KHOI TAO SPI");
    return;
  }
  Serial.printf("[RFID RA] RC522=0x%02X | %s\n", phienBan,
                rfidSanSang ? "AP THE VAO DAU DOC" : "LOI SPI HOAC ANTEN");
  if (!rfidSanSang) {
    Serial.printf("[RFID RA] ModWidth=0x%02X TPrescaler=0x%02X TxControl=0x%02X\n",
                  modWidth, tPrescaler, txControl);
  }
}

void docThanhGhiRfid() {
  using ThanhGhi = MFRC522::PCD_Register;
  phienBan = driver.PCD_ReadRegister(ThanhGhi::VersionReg);
  modWidth = driver.PCD_ReadRegister(ThanhGhi::ModWidthReg);
  tPrescaler = driver.PCD_ReadRegister(ThanhGhi::TPrescalerReg);
  txControl = driver.PCD_ReadRegister(ThanhGhi::TxControlReg);
  rfidSanSang = modWidth == 0x26 && tPrescaler == 0xA9 && (txControl & 0x03) == 0x03;
}

void khoiTaoRfidRa() {
  if (!spiSanSang) {
    spiSanSang = spiRa.begin(RFID_SCK, RFID_MISO, RFID_MOSI, RFID_SS);
  }
  if (!spiSanSang) {
    return;
  }

  pinMode(RFID_RST, OUTPUT);
  digitalWrite(RFID_RST, LOW);
  delay(2);
  digitalWrite(RFID_RST, HIGH);
  delay(50);
  Serial.println("[RFID RA] KHOI TAO RC522");
  rfid.PCD_Init();
  docThanhGhiRfid();
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("[RFID RA] KHOI DONG TEST");

  // Giu dau doc cong vao o reset de chi anten cong ra hoat dong.
  pinMode(RFID_RST_VAO, OUTPUT);
  digitalWrite(RFID_RST_VAO, LOW);

  khoiTaoRfidRa();
  inTrangThaiRfid();
}

void loop() {
  static unsigned long lanInCuoi = millis();
  const unsigned long bayGio = millis();
  if (bayGio - lanInCuoi >= 3000) {
    lanInCuoi = bayGio;
    if (rfidSanSang) {
      docThanhGhiRfid();
    } else {
      Serial.println("[RFID RA] THU KHOI TAO LAI");
      khoiTaoRfidRa();
    }
    inTrangThaiRfid();
  }
  if (rfidSanSang && rfid.PICC_IsNewCardPresent() && rfid.PICC_ReadCardSerial()) {
    Serial.print("[RFID RA] UID ");
    for (byte i = 0; i < rfid.uid.size; ++i) {
      Serial.printf("%02X", static_cast<unsigned int>(rfid.uid.uidByte[i]));
    }
    Serial.println();
    rfid.PICC_HaltA();
    rfid.PCD_StopCrypto1();
  }
  delay(25);
}
