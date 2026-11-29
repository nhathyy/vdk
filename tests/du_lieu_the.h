#pragma once

#include <Arduino.h>

constexpr char NVS_DANH_SACH_THE[] = "test-cong-vao";
constexpr int SO_CHO_DO = 4;

inline String khoaThe(int viTri) {
  return String("uid") + viTri;
}

template <typename DauDoc>
String docUid(DauDoc& rfid) {
  if (!rfid.PICC_IsNewCardPresent() || !rfid.PICC_ReadCardSerial()) {
    return String();
  }

  constexpr char HEX_DIGITS[] = "0123456789ABCDEF";
  char uid[sizeof(rfid.uid.uidByte) * 2 + 1] = {};
  for (byte i = 0; i < rfid.uid.size; ++i) {
    const byte giaTri = rfid.uid.uidByte[i];
    uid[i * 2] = HEX_DIGITS[giaTri >> 4];
    uid[i * 2 + 1] = HEX_DIGITS[giaTri & 0x0F];
  }
  rfid.PICC_HaltA();
  return String(uid);
}
