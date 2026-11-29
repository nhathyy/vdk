constexpr byte CHAN_TIN_HIEU_ESP32 = 2;
constexpr byte CHAN_COI = 3;

void setup() {
  pinMode(CHAN_TIN_HIEU_ESP32, INPUT);
  pinMode(CHAN_COI, OUTPUT);
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.begin(115200);
  Serial.println(F("[TEST COI] CHO LENH MO CONG TAI D2"));
}

void loop() {
  const unsigned long xungUs = pulseIn(CHAN_TIN_HIEU_ESP32, HIGH, 3000);
  if (xungUs < 150 || xungUs > 300) return;
  Serial.println(F("[TEST COI] D2 NHAN LENH BIP"));
  const unsigned int tanSoThu[] = {2200, 2700, 3200, 4000};
  for (unsigned int hz : tanSoThu) {
    Serial.print(F("[TEST COI] D3 Hz = "));
    Serial.println(hz);
    digitalWrite(LED_BUILTIN, HIGH);
    tone(CHAN_COI, hz, 400);
    delay(400);
    digitalWrite(LED_BUILTIN, LOW);
    delay(1000);
  }
  delay(2000);
}
