#include <Arduino.h>
#include <MFRC522.h>
#include <SPI.h>

constexpr int SCK_PIN = 6;
constexpr int MOSI_PIN = 7;
constexpr int MISO_PIN = 15;
constexpr int SDA_VAO = 5;
constexpr int RST_VAO = 16;
constexpr int RST_RA = 39;
constexpr const char* TEN_CONG = "CONG VAO";
MFRC522 dauDoc(SDA_VAO, RST_VAO);

void setup() {
  Serial.begin(115200);
  pinMode(SDA_VAO, OUTPUT);
  digitalWrite(SDA_VAO, HIGH);
  pinMode(RST_RA, OUTPUT);
  digitalWrite(RST_RA, LOW);
  SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN, -1);
  dauDoc.PCD_Init();
  delay(50);
}

void loop() {
  static unsigned long lanBaoPhienBan = 0;
  if (millis() - lanBaoPhienBan >= 2000) {
    lanBaoPhienBan = millis();
    const unsigned int version = dauDoc.PCD_ReadRegister(MFRC522::VersionReg);
    Serial.printf("[%s] RC522 version = 0x%02X\n", TEN_CONG, version);
  }

  if (dauDoc.PICC_IsNewCardPresent() && dauDoc.PICC_ReadCardSerial()) {
    Serial.printf("[%s] UID =", TEN_CONG);
    for (byte i = 0; i < dauDoc.uid.size; ++i) {
      Serial.printf(" %02X", static_cast<unsigned int>(dauDoc.uid.uidByte[i]));
    }
    Serial.println();
    dauDoc.PICC_HaltA();
  }

  delay(30);
}
