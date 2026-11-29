#include <Arduino.h>

constexpr int CHAN_GUI_UNO = 9;

void setup() {
  Serial.begin(115200);
  pinMode(CHAN_GUI_UNO, OUTPUT);
  digitalWrite(CHAN_GUI_UNO, LOW);
  Serial.println("[COI] Gui B de test GPIO9 -> Uno D2.");
}

void loop() {
  if (Serial.available()) {
    const int lenh = Serial.read();
    if (lenh == 'B' || lenh == 'b') {
      tone(CHAN_GUI_UNO, 2200, 150);
      Serial.println("[COI] DA GUI LENH BIP");
    }
  }
}
