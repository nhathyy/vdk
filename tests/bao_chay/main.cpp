#include <Arduino.h>

constexpr int CAM_BIEN_LUA_PIN = 21;
constexpr int MUC_PHAT_HIEN = LOW;

void setup() {
  Serial.begin(115200);
  pinMode(CAM_BIEN_LUA_PIN, INPUT_PULLUP);
}

void loop() {
  const int tinHieu = digitalRead(CAM_BIEN_LUA_PIN);
  Serial.printf("[CAM BIEN LUA GPIO21] OUT=%d | %s\n", tinHieu,
                tinHieu == MUC_PHAT_HIEN ? "PHAT HIEN" : "BINH THUONG");
  delay(300);
}
