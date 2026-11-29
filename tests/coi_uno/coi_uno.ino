constexpr byte CHAN_TIN_HIEU_ESP32 = 2;
constexpr byte CHAN_COI = 3;
constexpr unsigned int TAN_SO_COI_HZ = 2200;
constexpr unsigned long THOI_GIAN_BIP_MS = 400;
constexpr unsigned long KHOANG_IM_LANG_MS = 35;

bool dangNhanDotXung = false;
bool dangHuBaoChay = false;
unsigned long lanNhanXungCuoi = 0;

void setup() {
  pinMode(CHAN_TIN_HIEU_ESP32, INPUT);
  pinMode(CHAN_COI, OUTPUT);
  digitalWrite(CHAN_COI, LOW);
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);
  Serial.begin(115200);
  Serial.println(F("[UNO] SAN SANG NHAN LENH COI VA BAO CHAY"));
}

void tatHuBaoChay() {
  if (dangHuBaoChay) {
    noTone(CHAN_COI);
    digitalWrite(LED_BUILTIN, LOW);
    dangHuBaoChay = false;
    Serial.println(F("[UNO] DA TAT COI BAO CHAY"));
  }
}

void loop() {
  const unsigned long doRongXungUs = pulseIn(CHAN_TIN_HIEU_ESP32, HIGH, 3000);
  const unsigned long bayGio = millis();

  // Xung HIGH ~227 us la bip; ~500 us la lenh hu. Ban ESP32 cu dung ~398 us.
  if (doRongXungUs >= 350 && doRongXungUs <= 650) {
    if (!dangHuBaoChay) {
      tone(CHAN_COI, TAN_SO_COI_HZ);
      digitalWrite(LED_BUILTIN, HIGH);
      dangHuBaoChay = true;
      dangNhanDotXung = false;
      Serial.println(F("[UNO] DA NHAN LENH HU BAO CHAY"));
    }
    lanNhanXungCuoi = bayGio;
  } else if (doRongXungUs >= 150 && doRongXungUs <= 300) {
    tatHuBaoChay();
    if (!dangNhanDotXung) {
      tone(CHAN_COI, TAN_SO_COI_HZ, THOI_GIAN_BIP_MS);
      dangNhanDotXung = true;
      Serial.println(F("[UNO] D2 NHAN LENH BIP | PHAT COI D3"));
    }
    lanNhanXungCuoi = bayGio;
  } else if (bayGio - lanNhanXungCuoi >= KHOANG_IM_LANG_MS) {
    tatHuBaoChay();
    dangNhanDotXung = false;
  }
}
