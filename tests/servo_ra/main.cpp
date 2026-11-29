#include <Arduino.h>

constexpr int SERVO_PIN = 1;
constexpr uint32_t TAN_SO_SERVO_HZ = 50;
constexpr uint8_t SO_BIT_PWM = 14;
constexpr uint32_t CHU_KY_SERVO_US = 1000000 / TAN_SO_SERVO_HZ;
bool servoSanSang = false;

void setup() {
  Serial.begin(115200);
  servoSanSang = ledcAttach(SERVO_PIN, TAN_SO_SERVO_HZ, SO_BIT_PWM);
  Serial.println(servoSanSang ? "[SERVO RA GPIO1] Gui M de mo, D de dong"
                              : "[SERVO RA GPIO1] LOI KHOI TAO PWM");
}

void loop() {
  if (!servoSanSang || !Serial.available()) {
    delay(10);
    return;
  }

  const int lenh = Serial.read();
  const bool mo = lenh == 'M' || lenh == 'm';
  const bool dong = lenh == 'D' || lenh == 'd';
  if (mo || dong) {
    const uint32_t xungUs = map(mo ? 0 : 90, 0, 180, 500, 2400);
    const uint32_t duty = (xungUs * (1UL << SO_BIT_PWM) + CHU_KY_SERVO_US / 2) / CHU_KY_SERVO_US;
    Serial.println(ledcWrite(SERVO_PIN, duty)
                       ? (mo ? "[SERVO RA] MO 0 DO" : "[SERVO RA] DONG 90 DO")
                       : "[SERVO RA] LOI PHAT XUNG PWM");
  }
}
