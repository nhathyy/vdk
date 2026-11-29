#include <Arduino.h>
#include <ESP32Servo.h>

constexpr int SERVO_PIN = 4;
constexpr int TRIG_PIN = 18;
constexpr int ECHO_PIN = 17;
constexpr int GOC_MO = 0;
constexpr int GOC_DONG = 90;
constexpr float KHOANG_CACH_MO_CM = 9.0f;
constexpr float KHOANG_CACH_DONG_CM = 25.0f;
constexpr unsigned long ECHO_TIMEOUT_US = 30000;

Servo barie;
bool dangMo = false;

void setup() {
  Serial.begin(115200);
  pinMode(TRIG_PIN, OUTPUT);
  digitalWrite(TRIG_PIN, LOW);
  pinMode(ECHO_PIN, INPUT);

  barie.attach(SERVO_PIN, 500, 2400);
  barie.write(GOC_DONG);
}

void loop() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  const unsigned long echoUs = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);
  const float khoangCachCm = echoUs * 0.0343f / 2.0f;

  if (echoUs == 0) {
    Serial.println("[CONG VAO] MAT XUNG ECHO | GIU NGUYEN BARIE");
  } else if (khoangCachCm < 2.0f || khoangCachCm > 400.0f) {
    Serial.println("[CONG VAO] NGOAI TAM DO | GIU NGUYEN BARIE");
  } else {
    if (!dangMo && khoangCachCm <= KHOANG_CACH_MO_CM) {
      barie.write(GOC_MO);
      dangMo = true;
    } else if (dangMo && khoangCachCm > KHOANG_CACH_DONG_CM) {
      barie.write(GOC_DONG);
      dangMo = false;
    }

    Serial.printf("[CONG VAO] %.1f cm | BARIE %s\n", khoangCachCm, dangMo ? "MO" : "DONG");
  }

  delay(250);
}
