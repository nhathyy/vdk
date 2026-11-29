#include <Arduino.h>
#include <ESP32Servo.h>

constexpr int SERVO_PIN = 4;
constexpr int GOC_DONG = 90;
constexpr int GOC_MO = 0;

Servo thanhChan;

void setup() {
  Serial.begin(115200);
  thanhChan.attach(SERVO_PIN, 500, 2400);
  thanhChan.write(GOC_DONG);
}

void loop() {
  Serial.printf("[SERVO GPIO%d] Dong %d do\n", SERVO_PIN, GOC_DONG);
  thanhChan.write(GOC_DONG);
  delay(2000);
  Serial.printf("[SERVO GPIO%d] Mo %d do\n", SERVO_PIN, GOC_MO);
  thanhChan.write(GOC_MO);
  delay(2000);
}
