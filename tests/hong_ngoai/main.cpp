#include <Arduino.h>

#include "../chan_o_do.h"

void setup() {
  Serial.begin(115200);
  for (uint8_t chan : CHAN_CAM_BIEN_O_DO) {
    pinMode(chan, INPUT_PULLUP);
  }
}

void loop() {
  for (size_t i = 0; i < sizeof(CHAN_CAM_BIEN_O_DO) / sizeof(CHAN_CAM_BIEN_O_DO[0]); ++i) {
    const uint8_t chan = CHAN_CAM_BIEN_O_DO[i];
    const int muc = digitalRead(chan);
    Serial.printf("P%u(GPIO%d)=%d [%s]  ", static_cast<unsigned int>(i + 1),
                  chan, muc, muc == MUC_O_DO_CO_XE ? "CO XE" : "TRONG");
  }
  Serial.println();
  delay(300);
}
