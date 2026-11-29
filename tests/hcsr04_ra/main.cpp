#include <Arduino.h>

constexpr int HC_TRIG = 38;
constexpr int HC_ECHO = 47;

void setup() {
  Serial.begin(115200);
  pinMode(HC_TRIG, OUTPUT);
  digitalWrite(HC_TRIG, LOW);
  pinMode(HC_ECHO, INPUT);
}

void loop() {
  digitalWrite(HC_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(HC_TRIG, LOW);

  const unsigned long echoUs = pulseIn(HC_ECHO, HIGH, 25000);
  if (echoUs == 0) {
    Serial.println("[HC RA] KHONG CO ECHO");
  } else {
    Serial.printf("[HC RA] %.1f cm (%lu us)\n", echoUs * 0.0343f / 2.0f, echoUs);
  }
  delay(250);
}
