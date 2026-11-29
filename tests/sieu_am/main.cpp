#include <Arduino.h>

constexpr int TRIG_PIN = 18;
constexpr int ECHO_PIN = 17;
constexpr const char* TEN_CONG = "VAO";
constexpr unsigned long ECHO_TIMEOUT_US = 30000;

// Moi chan ECHO can mach chia ap 5 V xuong 3,3 V.
void doVaIn(const char* tenCong, int trig, int echo) {
  digitalWrite(trig, LOW);
  delayMicroseconds(2);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);

  const unsigned long echoUs = pulseIn(echo, HIGH, ECHO_TIMEOUT_US);
  if (echoUs == 0) {
    Serial.printf("[HC %s] MAT XUNG ECHO\n", tenCong);
    return;
  }
  Serial.printf("[HC %s] %.1f cm (%lu us)\n", tenCong, echoUs * 0.0343f / 2.0f, echoUs);
}

void setup() {
  Serial.begin(115200);
  pinMode(TRIG_PIN, OUTPUT);
  digitalWrite(TRIG_PIN, LOW);
  pinMode(ECHO_PIN, INPUT);
}

void loop() {
  doVaIn(TEN_CONG, TRIG_PIN, ECHO_PIN);
  delay(250);
}
