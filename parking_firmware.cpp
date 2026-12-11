#include <Arduino.h>
#include <Adafruit_ILI9341.h>
#include <MFRC522DriverPinSimple.h>
#include <MFRC522DriverSPI.h>
#include <MFRC522v2.h>
#include <Preferences.h>
#include <SPI.h>

#include "tests/chan_o_do.h"
#include "phi_gui_xe.h"
#include <limits.h>

constexpr int FIRE_PIN = 21;
constexpr int BUZZER_PIN = 9;
constexpr int SLOT_COUNT = 4;
constexpr int REQUIRED_SAMPLES = 3;
constexpr unsigned long SONAR_INTERVAL = 75;
constexpr unsigned long CLEAR_DELAY = 1500;
constexpr unsigned long SERVO_CLOSE_DELAY = 600;
constexpr unsigned long RFID_SLOT = 150;
constexpr unsigned long RFID_POLL = 25;
constexpr unsigned long TAG_RELEASE = 500;
constexpr unsigned long RFID_RETRY = 3000;
constexpr unsigned long TEST_WINDOW = 15000;

Adafruit_ILI9341 screen(10, 11, 12, 13, -1);
SPIClass exitSpi(HSPI);
const SPISettings rfidSettings(1000000, MSBFIRST, SPI_MODE0);

struct Reader {
  Reader(const char* name, SPIClass& bus, int sck, int miso, int mosi, int cs, int reset)
      : name(name), bus(bus), sck(sck), miso(miso), mosi(mosi), cs(cs), reset(reset),
        select(cs), driver(select, bus, rfidSettings), chip(driver) {}

  const char* name;
  SPIClass& bus;
  int sck, miso, mosi, cs, reset;
  MFRC522DriverPinSimple select;
  MFRC522DriverSPI driver;
  MFRC522 chip;
  bool ready = false;
  unsigned long checkedAt = 0;
  unsigned long polledAt = 0;
  String presentedUid;
  unsigned long seenAt = 0;
  bool handled = false;
};

Reader entryReader("VAO", SPI, 6, 15, 7, 5, 16);
Reader exitReader("RA", exitSpi, 42, 40, 41, 2, 39);
Reader* activeReader = nullptr;
Reader* testReader = nullptr;
unsigned long testStarted = 0;

struct Gate {
  const char* name;
  int servo, trig, echo;
  bool ready = false;
  bool open = false;
  bool clearing = false;
  int samples = 0;
  unsigned long clearSince = 0;
  unsigned long loggedAt = 0;
};

Gate entry("VAO", 4, 18, 17);
Gate exitGate("RA", 1, 38, 47);
unsigned long lastClose = 0;

struct Occupancy {
  bool raw = false;
  bool occupied = false;
  unsigned long changedAt = 0;
  unsigned long occupiedAt = 0;
  unsigned long displaySeconds = 0;
};

Occupancy slots[SLOT_COUNT];
struct Visit { String uid; unsigned long arrived = 0; };
Visit visits[SLOT_COUNT];
Preferences parking;
Preferences alarmStore;
bool storageReady = false;
bool alarmStorageReady = false;
bool alarmActive = false;
bool buzzerReady = false;
bool beepActive = false;
unsigned long beepStarted = 0;
bool warningActive = false;
long revenue = 0;
String lastExit;
int suggestedSlot = -1;
String message = "SAN SANG DON XE";
bool layoutDirty = true;
bool headerDirty = true;
bool slotsDirty = true;

String visitKey(int index) { return String("the_") + index; }

void showMessage(const String& text) {
  if (message != text) {
    message = text;
    headerDirty = true;
  }
  Serial.println("[THONG BAO] " + text);
}

bool clearVisits() {
  bool allRemoved = true;
  int count = 0;
  for (int i = 0; i < SLOT_COUNT; ++i) {
    const String key = visitKey(i);
    if (parking.isKey(key.c_str()) && !parking.remove(key.c_str())) {
      allRemoved = false;
      continue;
    }
    if (!visits[i].uid.isEmpty()) ++count;
    visits[i] = Visit{};
  }
  suggestedSlot = -1;
  slotsDirty = headerDirty = true;
  Serial.printf("[RFID] XOA CACHE THE | DA XOA=%d | %s\n", count, allRemoved ? "CON LAI=0" : "LOI XOA THE");
  return allRemoved;
}

void loadStorage() {
  storageReady = parking.begin("baidoxe", false);
  if (storageReady) {
    for (int i = 0; i < SLOT_COUNT; ++i) {
      const String key = visitKey(i);
      if (parking.isKey(key.c_str())) visits[i] = {parking.getString(key.c_str()), millis()};
    }
    revenue = parking.getLong("doanh_thu", 0);
    lastExit = parking.getString("xe_vua_ra", "CHUA CO DU LIEU");
    if (!parking.isKey("uid_reset_v1")) {
      storageReady = clearVisits() && parking.putBool("uid_reset_v1", true) > 0;
      if (!storageReady) Serial.println("[DB] LOI XOA CACHE THE KHI NANG CAP");
    }
  } else {
    Serial.println("[DB] LOI MO BO NHO BAI XE");
  }
  alarmStorageReady = alarmStore.begin("test-cong-vao", false);
  alarmActive = alarmStorageReady && alarmStore.getBool("bao_chay", false);
}

bool moveGate(Gate& gate, bool open) {
  // Cùng xung PWM với bản test servo: 0° mở, 90° đóng, 50 Hz.
  const uint32_t pulse = open ? 500 : 1450;
  const uint32_t duty = (pulse * (1UL << 14) + 10000) / 20000;
  if (!gate.ready || !ledcWrite(gate.servo, duty)) {
    Serial.printf("[%s] LOI PWM GPIO%d\n", gate.name, gate.servo);
    return false;
  }
  gate.open = open;
  gate.clearing = false;
  if (!open) lastClose = millis();
  headerDirty = true;
  Serial.printf("[%s] %s BARIE | PWM GPIO%d\n", gate.name, open ? "DA PHAT LENH MO" : "DONG", gate.servo);
  return true;
}

void initGate(Gate& gate) {
  pinMode(gate.trig, OUTPUT);
  digitalWrite(gate.trig, LOW);
  pinMode(gate.echo, INPUT);
  gate.ready = ledcAttach(gate.servo, 50, 14);
  gate.ready = moveGate(gate, alarmActive);
}

void sampleGate(Gate& gate) {
  digitalWrite(gate.trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(gate.trig, LOW);
  const unsigned long echo = pulseIn(gate.echo, HIGH, 25000);
  const float cm = echo * 0.0343f / 2;
  const bool near = cm >= 2.0f && cm <= 9.0f;
  gate.samples = near ? min(gate.samples + 1, REQUIRED_SAMPLES) : 0;
  const unsigned long now = millis();
  if (now - gate.loggedAt >= 500) {
    gate.loggedAt = now;
    if (echo == 0) Serial.printf("[%s] KHONG CO ECHO\n", gate.name);
    else Serial.printf("[%s] %.1f cm | %s\n", gate.name, cm,
                       gate.samples == REQUIRED_SAMPLES ? "CO XE" : near ? "DANG XAC NHAN CO XE" : "NGOAI VUNG QUET");
  }
  if (!gate.open || (echo != 0 && cm <= 9.0f)) {
    gate.clearing = false;
  } else if (!gate.clearing) {
    gate.clearing = true;
    gate.clearSince = now;
  } else if (now - gate.clearSince >= CLEAR_DELAY && moveGate(gate, false)) {
    showMessage(&gate == &entry ? "XE DA VAO - DONG CONG" : "XE DA RA - DONG CONG");
  }
}

void pollSonar() {
  static unsigned long lastSample = 0;
  static bool sampleEntry = true;
  const unsigned long now = millis();
  if (now - lastSample < SONAR_INTERVAL) return;
  lastSample = now;
  sampleGate(sampleEntry ? entry : exitGate);
  sampleEntry = !sampleEntry;
}

void selectReader(Reader* reader) {
  if (activeReader == reader) return;
  if (activeReader) activeReader->chip.PCD_AntennaOff();
  activeReader = reader;
  if (reader) {
    reader->chip.PCD_AntennaOn();
    delay(8);
  }
}

bool checkReader(Reader& reader) {
  using Register = MFRC522::PCD_Register;
  const unsigned int version = reader.driver.PCD_ReadRegister(Register::VersionReg);
  const unsigned int width = reader.driver.PCD_ReadRegister(Register::ModWidthReg);
  const unsigned int prescaler = reader.driver.PCD_ReadRegister(Register::TPrescalerReg);
  const unsigned int antenna = reader.driver.PCD_ReadRegister(Register::TxControlReg);
  const bool good = version != 0x00 && version != 0xff && width == 0x26 && prescaler == 0xa9 && (antenna & 3) == 3;
  Serial.printf("[RFID %s] RC522=0x%02X | %s\n", reader.name, version, good ? "SAN SANG" : "LOI SPI HOAC ANTEN");
  reader.checkedAt = millis();
  return good;
}

void initReader(Reader& reader) {
  reader.checkedAt = millis();
  if (!reader.bus.begin(reader.sck, reader.miso, reader.mosi, reader.cs)) {
    reader.ready = false;
    Serial.printf("[RFID %s] LOI KHOI TAO SPI\n", reader.name);
    return;
  }
  pinMode(reader.reset, OUTPUT);
  digitalWrite(reader.reset, LOW);
  delay(2);
  digitalWrite(reader.reset, HIGH);
  delay(50);
  reader.chip.PCD_Init();
  reader.ready = checkReader(reader);
  reader.chip.PCD_AntennaOff();
}

String readPresentedUid(Reader& reader) {
  // WUPA cho phép đọc lại thẻ đang giữ tại đầu đọc sau PICC_HaltA.
  byte answer[2];
  byte length = sizeof(answer);
  const auto result = reader.chip.PICC_WakeupA(answer, &length);
  if ((result != decltype(result)::STATUS_OK && result != decltype(result)::STATUS_COLLISION) ||
      !reader.chip.PICC_ReadCardSerial()) return String();
  char uid[21] = {};
  const char hex[] = "0123456789ABCDEF";
  for (byte i = 0; i < reader.chip.uid.size && i < 10; ++i) {
    const byte v = reader.chip.uid.uidByte[i];
    uid[2 * i] = hex[v >> 4];
    uid[2 * i + 1] = hex[v & 15];
  }
  reader.chip.PICC_HaltA();
  reader.chip.PCD_StopCrypto1();
  return String(uid);
}

bool gatesIdle() {
  return !entry.open && !exitGate.open && millis() - lastClose >= SERVO_CLOSE_DELAY;
}

int findVisit(const String& uid) {
  for (int i = 0; i < SLOT_COUNT; ++i) if (visits[i].uid == uid) return i;
  return -1;
}

int firstFreeSlot() {
  for (int i = 0; i < SLOT_COUNT; ++i) if (!slots[i].occupied) return i;
  return -1;
}

void playBeep() {
  if (!buzzerReady || alarmActive) return;
  ledcWrite(BUZZER_PIN, 512);
  beepStarted = millis();
  beepActive = true;
}

void acceptEntry(const String& uid) {
  if (findVisit(uid) >= 0) return showMessage("THE DA O TRONG BAI!");
  const int index = findVisit("");
  const int freeSlot = firstFreeSlot();
  if (index < 0 || freeSlot < 0) return showMessage("BAI XE DA DAY");
  const String key = visitKey(index);
  if (parking.putString(key.c_str(), uid) != uid.length()) {
    Serial.println("[DB] LOI LUU LUOT VAO");
    return showMessage("LOI LUU LUOT VAO");
  }
  if (!moveGate(entry, true)) {
    if (!parking.remove(key.c_str())) {
      visits[index] = {uid, millis()};
      Serial.println("[DB] LOI XOA THE DANG GUI");
    }
    return showMessage("LOI MO CONG VAO");
  }
  visits[index] = {uid, millis()};
  suggestedSlot = freeSlot;
  slotsDirty = true;
  playBeep();
  Serial.printf("[LUOT XE] VAO UID=%s\n", uid.c_str());
  showMessage("MO CONG VAO -> O P" + String(freeSlot + 1));
}

void acceptExit(const String& uid) {
  const int index = findVisit(uid);
  if (index < 0) return showMessage("THE CHUA VAO BAI!");
  const Visit visit = visits[index];
  const String key = visitKey(index);
  if (!parking.remove(key.c_str())) {
    Serial.println("[DB] LOI XOA THE DANG GUI");
    return showMessage("LOI LUU LUOT RA");
  }
  if (!moveGate(exitGate, true)) {
    if (parking.putString(key.c_str(), visit.uid) != visit.uid.length()) {
      visits[index] = Visit{};
      Serial.println("[DB] LOI KHOI PHUC LUOT RA");
    }
    return showMessage("LOI MO CONG RA");
  }
  visits[index] = Visit{};
  const unsigned long seconds = (millis() - visit.arrived) / 1000;
  const unsigned long fee = tinhPhiGuiXe(seconds);
  lastExit = "#" + uid.substring(uid.length() - 4) + " | " + String(seconds) + "S | " + String(fee) + "D";
  revenue = static_cast<long>(min(int64_t(LONG_MAX), int64_t(revenue) + int64_t(fee)));
  const bool historySaved = parking.putString("xe_vua_ra", lastExit) == lastExit.length();
  const bool revenueSaved = parking.putLong("doanh_thu", revenue) == sizeof(long);
  if (!historySaved || !revenueSaved) Serial.println("[DB] LOI LUU LICH SU HOAC DOANH THU");
  playBeep();
  Serial.printf("[LUOT XE] RA UID=%s PHI=%lu\n", uid.c_str(), fee);
  showMessage("PHI: " + String(fee) + " DONG");
}

void pollReaders() {
  const unsigned long now = millis();
  if (testReader && now - testStarted >= TEST_WINDOW) {
    Serial.printf("[TEST %s] HET GIO\n", testReader->name);
    testReader = nullptr;
  }
  if (!testReader && gatesIdle() && !exitReader.ready && now - exitReader.checkedAt >= RFID_RETRY) {
    selectReader(nullptr);
    Serial.println("[RFID RA] THU KHOI TAO LAI");
    initReader(exitReader);
  }
  const bool entryRequested = entryReader.ready && entry.ready &&
                              entry.samples >= REQUIRED_SAMPLES && gatesIdle();
  Reader* selected = testReader;
  if (!selected && entryRequested && (!exitReader.ready || (now / RFID_SLOT) % 2 == 0)) {
    selected = &entryReader;
  } else if (!selected && exitReader.ready) {
    selected = &exitReader;
  }
  selectReader(selected);
  if (!selected) return;

  Reader& reader = *selected;
  if (&reader == &exitReader && now - reader.checkedAt >= RFID_RETRY && !checkReader(reader)) {
    reader.ready = false;
    testReader = nullptr;
    selectReader(nullptr);
    return;
  }
  if (now - reader.polledAt < RFID_POLL) return;
  reader.polledAt = now;
  const String uid = readPresentedUid(reader);
  if (uid.isEmpty()) {
    if (now - reader.seenAt >= TAG_RELEASE) reader.presentedUid = "";
    return;
  }
  reader.seenAt = now;
  if (testReader) {
    Serial.printf("[TEST %s] UID %s\n", reader.name, uid.c_str());
    reader.presentedUid = uid;
    reader.handled = true;
    testReader = nullptr;
    return;
  }
  const bool firstRead = reader.presentedUid != uid;
  if (firstRead) {
    reader.presentedUid = uid;
    reader.handled = false;
    Serial.printf("[RFID %s] UID = %s\n", reader.name, uid.c_str());
  }
  if (reader.handled) return;
  const bool entering = &reader == &entryReader;
  const Gate& gate = entering ? entry : exitGate;
  const char* blocked = !storageReady ? "BO NHO CHUA SAN SANG" :
                        !gate.ready ? "SERVO CHUA SAN SANG" :
                        !gatesIdle() ? "DANG CHO BARIE DONG" :
                        gate.samples < REQUIRED_SAMPLES ? "CHUA XAC NHAN XE" : nullptr;
  if (blocked) {
    if (firstRead) Serial.printf("[RFID %s] CHI DOC UID | %s\n", reader.name, blocked);
    return;
  }
  reader.handled = true;
  if (entering) acceptEntry(uid);
  else acceptExit(uid);
}

void setAlarmSignal(bool alarm) {
  beepActive = false;
  if (!buzzerReady) return;
  ledcWrite(BUZZER_PIN, 0);
  if (!ledcChangeFrequency(BUZZER_PIN, alarm ? 1000 : 2200, 10) ||
      (alarm && !ledcWrite(BUZZER_PIN, 512))) Serial.println("[COI] LOI PHAT TIN HIEU GPIO9");
}

void pollFire(bool acknowledge) {
  const bool detected = digitalRead(FIRE_PIN) == LOW;
  const unsigned long now = millis();
  static bool last = detected;
  static unsigned long changed = now;
  if (detected != last) { last = detected; changed = now; }
  const bool stable = now - changed >= 100;
  if (!alarmActive && stable && detected) {
    alarmActive = layoutDirty = true;
    testReader = nullptr;
    selectReader(nullptr);
    setAlarmSignal(true);
    moveGate(entry, true);
    moveGate(exitGate, true);
    if (!alarmStorageReady || !alarmStore.putBool("bao_chay", true)) Serial.println("[BAO CHAY] LOI LUU TRANG THAI");
    Serial.println("[BAO CHAY] MO HAI CONG | GUI T KHI HET BAO LUA");
  }
  if (!alarmActive || !acknowledge) return;
  if (detected || !stable) {
    Serial.println("[BAO CHAY] CAM BIEN CHUA ON DINH | GUI LAI T");
  } else if (!alarmStorageReady || !alarmStore.putBool("bao_chay", false)) {
    Serial.println("[BAO CHAY] LOI LUU XAC NHAN");
  } else {
    alarmActive = false;
    setAlarmSignal(false);
    entry.samples = exitGate.samples = 0;
    entry.clearing = exitGate.clearing = false;
    layoutDirty = true;
    showMessage("AN TOAN - SAN SANG");
    Serial.println("[BAO CHAY] ADMIN DA TAT");
  }
}

void pollSlots() {
  const unsigned long now = millis();
  int occupied = 0;
  for (int i = 0; i < SLOT_COUNT; ++i) {
    Occupancy& slot = slots[i];
    const bool raw = digitalRead(CHAN_CAM_BIEN_O_DO[i]) == MUC_O_DO_CO_XE;
    if (raw != slot.raw) { slot.raw = raw; slot.changedAt = now; }
    if (raw != slot.occupied && now - slot.changedAt >= 500) {
      slot.occupied = raw;
      slot.occupiedAt = now;
      slot.displaySeconds = 0;
      if (suggestedSlot == i && raw) suggestedSlot = -1;
      slotsDirty = headerDirty = true;
    }
    if (slot.occupied && (now - slot.occupiedAt) / 1000 != slot.displaySeconds) {
      slot.displaySeconds = (now - slot.occupiedAt) / 1000;
      slotsDirty = true;
    }
    if (slot.occupied) ++occupied;
  }
  int parked = 0;
  for (const auto& visit : visits) if (!visit.uid.isEmpty()) ++parked;
  static bool mismatch = false;
  static unsigned long mismatchSince = 0;
  const bool currentMismatch = occupied > parked;
  if (currentMismatch != mismatch) {
    mismatch = currentMismatch;
    mismatchSince = now;
  }
  const bool warn = mismatch && now - mismatchSince >= 2000;
  if (warn != warningActive) {
    warningActive = warn;
    headerDirty = true;
    if (warn) Serial.println("[THONG BAO] CANH BAO: DO LECH O!");
  }
}

void textAt(int x, int y, int size, uint16_t color, const String& text) {
  screen.setCursor(x, y);
  screen.setTextSize(size);
  screen.setTextColor(color);
  screen.print(text);
}

void render() {
  if (layoutDirty) {
    layoutDirty = false;
    screen.fillScreen(alarmActive ? ILI9341_RED : 0xF7BE);
    if (alarmActive) {
      screen.drawRect(6, 6, 308, 228, ILI9341_WHITE);
      textAt(32, 48, 3, ILI9341_WHITE, "CANH BAO CHAY!");
      textAt(30, 114, 2, ILI9341_WHITE, "MO TOAN BO 2 CONG");
      return;
    }
    screen.fillRect(0, 0, 320, 34, 0x039B);
    textAt(12, 9, 2, ILI9341_WHITE, "BAI GIU XE THONG MINH");
    headerDirty = slotsDirty = true;
  }
  if (alarmActive) return;
  if (slotsDirty) {
    slotsDirty = false;
    for (int i = 0; i < SLOT_COUNT; ++i) {
      const int x = 12 + i * 75;
      const bool guide = suggestedSlot == i && !slots[i].occupied;
      const uint16_t fill = slots[i].occupied ? 0xFECD : guide ? 0xFFF0 : 0xD7F6;
      screen.fillRoundRect(x, 44, 71, 88, 8, fill);
      textAt(x + 23, 54, 2, ILI9341_BLACK, "P" + String(i + 1));
      textAt(x + 14, 82, 1, ILI9341_BLACK, slots[i].occupied ? "CO XE" : guide ? "MOI VAO" : "TRONG");
      if (slots[i].occupied) textAt(x + 12, 100, 2, ILI9341_BLACK, String(slots[i].displaySeconds) + "s");
    }
  }
  if (headerDirty) {
    headerDirty = false;
    int free = 0;
    for (const auto& slot : slots) if (!slot.occupied) ++free;
    screen.fillRect(12, 140, 296, 92, ILI9341_WHITE);
    textAt(16, 148, 2, warningActive ? ILI9341_ORANGE : 0x039B,
           warningActive ? String("CANH BAO: DO LECH O!") : message);
    textAt(16, 178, 1, ILI9341_BLACK, "XE VUA RA: " + lastExit);
    textAt(16, 204, 1, ILI9341_BLACK, "TRONG: " + String(free) + " | VAO: " + (entry.open ? "MO" : "DONG") +
                                    " | RA: " + (exitGate.open ? "MO" : "DONG"));
    textAt(16, 218, 1, ILI9341_BLACK, "DOANH THU: " + String(revenue) + " DONG");
  }
}

String readCommand() {
  static String buffer;
  static unsigned long lastByte = 0;
  bool lineEnded = false;
  while (Serial.available()) {
    const int c = Serial.read();
    if (c == '\r' || c == '\n') {
      lineEnded = true;
      break;
    }
    if (buffer.length() < 16) buffer += static_cast<char>(toupper(c));
    lastByte = millis();
  }
  if (buffer.isEmpty() || (!lineEnded && millis() - lastByte < 100)) return String();
  const String command = buffer;
  buffer = "";
  return command;
}

void executeCommand(const String& command) {
  if (command == "D") {
    for (int i = 0; i < SLOT_COUNT; ++i) Serial.printf("P%d GPIO%d=%d | ", i + 1, CHAN_CAM_BIEN_O_DO[i], digitalRead(CHAN_CAM_BIEN_O_DO[i]));
    Serial.printf("LUA GPIO21=%d | BAO DONG=%s\n", digitalRead(FIRE_PIN), alarmActive ? "DANG BAT" : "TAT");
    Serial.printf("[CHAN DOAN CONG] BARIE VAO=%s RA=%s | MAU CO XE VAO=%d RA=%d | ANTEN=%s\n",
                  entry.open ? "MO" : "DONG", exitGate.open ? "MO" : "DONG", entry.samples, exitGate.samples,
                  activeReader ? activeReader->name : "TAT");
  }
  if (alarmActive) return;
  if (command == "XOA_THE") {
    if (!storageReady || !gatesIdle()) return showMessage("DOI HAI BARIE DONG");
    testReader = nullptr;
    showMessage(clearVisits() ? "DA XOA CACHE THE" : "LOI XOA CACHE THE");
  } else if (command == "R" || command == "V") {
    Reader& reader = command == "R" ? exitReader : entryReader;
    if (!reader.ready && gatesIdle()) { selectReader(nullptr); initReader(reader); }
    if (!reader.ready) { Serial.printf("[TEST %s] DAU DOC CHUA SAN SANG\n", reader.name); return; }
    testReader = &reader;
    testStarted = millis();
    Serial.printf("[TEST %s] AP THE TRONG 15 GIAY\n", reader.name);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(FIRE_PIN, INPUT_PULLUP);
  delay(200);
  Serial.println("[BAI DO XE] FIRMWARE MOI | RFID RA TU QUET | D, V, R, T, XOA_THE");
  loadStorage();
  if (!alarmActive && digitalRead(FIRE_PIN) == LOW) {
    delay(100);
    alarmActive = digitalRead(FIRE_PIN) == LOW;
    if (alarmActive && (!alarmStorageReady || !alarmStore.putBool("bao_chay", true))) Serial.println("[BAO CHAY] LOI LUU TRANG THAI");
  }
  buzzerReady = ledcAttach(BUZZER_PIN, 2200, 10);
  if (!buzzerReady) Serial.println("[COI] LOI CAU HINH PWM GPIO9");
  setAlarmSignal(alarmActive);
  initGate(entry);
  if (!alarmActive && entry.ready) delay(500);
  initGate(exitGate);
  if (alarmActive) Serial.println("[BAO CHAY] MO HAI CONG | GUI T KHI HET BAO LUA");
  for (const int pin : CHAN_CAM_BIEN_O_DO) pinMode(pin, INPUT_PULLUP);
  initReader(entryReader);
  initReader(exitReader);
  screen.begin();
  screen.setRotation(1);
  screen.setTextWrap(false);
  render();
}

void loop() {
  const String command = readCommand();
  pollFire(command == "T");
  executeCommand(command);
  if (!alarmActive) {
    if (beepActive && millis() - beepStarted >= 150) {
      ledcWrite(BUZZER_PIN, 0);
      beepActive = false;
    }
    pollSonar();
    pollSlots();
    pollReaders();
  }
  render();
  delay(1);
}
