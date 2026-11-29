#include <Arduino.h>
#include "../chan_o_do.h"

constexpr int CHAN = CHAN_CAM_BIEN_O_DO[3];

void setup() {
  Serial.begin(115200);
  pinMode(CHAN, INPUT_PULLUP);
}

void loop() {
  const int muc = digitalRead(CHAN);
  Serial.printf("[P4 GPIO%d] OUT=%d | %s\n", CHAN, muc,
                muc == MUC_O_DO_CO_XE ? "CO XE" : "TRONG");
  delay(300);
}
