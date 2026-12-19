/*
  Team 39 - Problem 02: inventory and material traceability
  Board: Glyph ESP32-S3 (Arduino IDE, "ESP32S3 Dev Module", USB CDC On Boot: Enabled, PSRAM: Disabled)

  How a box works
   1. Press STORE, then place the box's RFID tag on the reader.
      The tag gives the sheet thickness (mm), the material name and the starting count.
      The OLED shows "Left X of Y" (X = Y at the start).
   2. Press PRODUCTION when sheets are taken out.
      IR1 then IR2 = one sheet out. Each sheet counts down "Left" and up "Prod".
   3. Stack check: the ultrasonic depth should change by one sheet thickness per IR count.
      If it does not match, a missing/loss alert is sent.
   4. Every change is sent to the dashboard (events + current stock for the box).
   5. Events are also saved on the SD card (/log.csv). If Wi-Fi is down, they wait in /pending.txt.

  Serial Monitor commands (115200 baud)
   test                          -> show all sensor readings. Type test again to go back.
   write ACRYLIC 3MM,3.0,20      -> write name, thickness (mm), sheet count to the next tag scanned
   cancel                        -> forget a pending write

  Libraries: Adafruit SSD1306 (+GFX, BusIO), MFRC522 (GithubCommunity). Wi-Fi, HTTPClient, SD, SPI, Wire come with the ESP32 core.
*/
#include <WiFi.h>
#include <HTTPClient.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <time.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <MFRC522.h>
#include "secrets.h"

// ================= SETTINGS YOU MAY NEED TO CHANGE =================
const int IR1 = 7, IR2 = 8, IR3 = 17;      // IR3 is not used by this sketch
const int TRIG1 = 9,  ECHO1 = 10;          // ultrasonic 1 measures the stack
const int TRIG2 = 15, ECHO2 = 16;          // ultrasonic 2 is not used by this sketch
const int BTN = 6;                          // button ladder (analog)
const int RFID_CS = 5;                      // PCB wiring (header pin marked SCL)
const int SD_CS = 4;                        // PCB wiring (header pin marked SDA)

// LEDs (each through a 330 ohm resistor to GND). D13 = GPIO 13, D14 = GPIO 14 on the Glyph.
const int LED_GREEN = 14;                   // lit in STORE mode
const int LED_RED   = 18;                   // lit in PRODUCTION mode, and FLASHES on a missing/loss alert
const int BUZZER    = -1;                   // no buzzer on your PCB

const bool COUNT_BY_DEPTH = true;           // true: IR sees movement, ultrasonic depth gives the number of sheets
const int  SAMPLES = 8;                    // ultrasonic readings averaged for one depth value
const bool USE_SD = false;                  // SD card switched off: no offline saving
float ITEM_MM = 3.0;                        // sheet thickness. Replaced by the value on the tag.
const float TOLERANCE_MM = 6.0;             // ignore stack changes smaller than this (sensor noise)
const float SENSOR_TO_BASE_MM = 100.0;      // distance from ultrasonic to the empty base. MEASURE THIS.
const long  TZ_OFFSET_SEC = 19800;          // India time (UTC+5:30)

const unsigned long COUNT_PAUSE_MS   = 1000;   // quiet time that ends one "transaction"
const unsigned long IDLE_BEFORE_MEASURE = 800;
const unsigned long CHECK_EVERY_MS   = 400;
const unsigned long READING_EVERY_MS = 60000;
const unsigned long RETRY_PENDING_MS = 20000;

// RFID tag data blocks (sector 1). Must match the writer sketch.
const byte TAG_BLOCK_THICK = 4;   // thickness in tenths of mm, 2 bytes
const byte TAG_BLOCK_NAME  = 5;   // material name, text
const byte TAG_BLOCK_COUNT = 6;   // starting number of sheets, 2 bytes

// Fallback names for tags without data (UID -> name)
struct TagName { const char* uid; const char* name; };
TagName tags[] = {
  {"YOUR_UID_HERE", "Ac sheet 3mm"},
};
// ===================================================================

Adafruit_SSD1306 oled(128, 64, &Wire, -1);
MFRC522 rfid(RFID_CS, UINT8_MAX);

enum Mode { MODE_STORE, MODE_PRODUCTION };
Mode mode = MODE_STORE;
String currentItem = "No box";
bool sdOk = false;
bool oledOk = false;

// The box loaded from its tag
bool boxLoaded = false;
String boxUid = "";
int boxStart = 0;                // sheets written on the tag
int leftCount = 0;               // sheets left now
int productionTotal = 0;         // sheets sent to production from this box
bool stockUnsent = false;        // the dashboard has not yet received the latest box numbers

// Test mode and tag writing (both controlled from the Serial Monitor)
bool testMode = false;
String testTag = "none";
bool writePending = false;
String writeName = "";
int writeTenths = 0;
int writeCount = 0;

// IR direction state machine
int irFirst = 0;                 // 0 idle, 1 IR1 first, 2 IR2 first, 3 waiting for both clear
unsigned long irFirstAt = 0;
unsigned long lastIrActivity = 0;
int txIn = 0, txOut = 0;         // items counted in the current transaction

// Depth counting
float baseMm = -1;               // depth measured when the box was loaded (boxStart sheets)
bool motionPending = false;      // IR saw movement that has not been measured yet
bool sampling = false;           // depth readings are being collected
bool samplingForCount = false;
float sampleMm[SAMPLES];
int sampleGood = 0, sampleTries = 0;
unsigned long sampleNext = 0;

// Stack tracking
float expectedMm = -1;           // where the stack top should be
float lastMm = -1;
int strikes = 0;
unsigned long lastCheck = 0, lastReading = 0, lastPending = 0, lastDraw = 0;

String lastMsg = "Starting...";
unsigned long buzzerOffAt = 0;
unsigned long alertFlashUntil = 0;   // red LED flashes until this time after an alert

// ---------------- small helpers ----------------
void outPin(int pin, bool v) { if (pin >= 0) digitalWrite(pin, v ? HIGH : LOW); }

String cleanText(String s) {
  s.replace("\"", "'");
  s.replace("\\", "/");
  s.replace(",", ";");
  s.replace("\n", " ");
  s.replace("\r", " ");
  return s;
}

String timestamp() {
  struct tm t;
  if (getLocalTime(&t, 0)) {
    char b[24];
    strftime(b, sizeof(b), "%Y-%m-%d %H:%M:%S", &t);
    return String(b);
  }
  return "+" + String(millis() / 1000) + "s";
}

String nameFor(const String& uid) {
  for (auto &t : tags) if (uid == t.uid) return String(t.name);
  return "Unknown " + uid;
}

void beep(unsigned long ms) {
  if (BUZZER < 0) return;
  outPin(BUZZER, true);
  buzzerOffAt = millis() + ms;
}

void showModeLeds() {
  outPin(LED_GREEN, mode == MODE_STORE);
  outPin(LED_RED, mode == MODE_PRODUCTION);
}

// ---------------- starting the RFID reader and SD card ----------------
// Same test as the working component sketch: any answer other than 0x00 / 0xFF is a live reader.
// The SD card shares MISO with the RFID reader and keeps driving it until it sees more clock
// pulses with its CS high. Send them before every use of the reader.
void releaseSdBus() {
  digitalWrite(SD_CS, HIGH);
  SPI.beginTransaction(SPISettings(400000, MSBFIRST, SPI_MODE0));
  for (int i = 0; i < 10; i++) SPI.transfer(0xFF);
  SPI.endTransaction();
}

bool rfidAlive() {
  releaseSdBus();
  byte v = rfid.PCD_ReadRegister(MFRC522::VersionReg);
  return v != 0x00 && v != 0xFF;
}

bool startRfid() {
  for (int i = 0; i < 4; i++) {
    // try both orders of the two data wires (MISO/MOSI), whichever the reader answers on
    SPI.end();
    if (i % 2 == 0) SPI.begin(35, 37, 36); else SPI.begin(35, 36, 37);
    releaseSdBus();
    rfid.PCD_Init();
    delay(50);
    rfid.PCD_SetAntennaGain(MFRC522::RxGain_max);   // read weak or thick tags better
    if (rfidAlive()) return true;
  }
  return false;
}

bool startSd() {
  for (int i = 0; i < 3; i++) {
    if (SD.begin(SD_CS, SPI)) return true;
    SD.end();
    delay(200);
  }
  return false;
}

// ---------------- SD card ----------------
void appendFile(const char* path, const String& line) {
  if (!sdOk) return;
  File f = SD.open(path, FILE_APPEND);
  if (f) { f.println(line); f.close(); }
}

// ---------------- sending to the dashboard ----------------
bool postTo(const String& url, const String& body) {
  if (WiFi.status() != WL_CONNECTED) return false;
  HTTPClient http;
  http.setTimeout(3000);
  if (!http.begin(url.c_str())) return false;
  http.addHeader("Content-Type", "application/json");
  http.addHeader("X-API-Key", API_KEY);
  int code = http.POST(body);
  http.end();
  return code == 201 || code == 200;
}

bool postJson(const String& body) {
  return postTo(String(SERVER_URL), body);
}

// qty < 0 means "none", height is NAN for "none"
void sendEvent(const char* kind, const String& item, int qty, float heightMm, int irIn, int irOut, const String& msg) {
  String m = cleanText(msg);
  String it = cleanText(item);
  String body = String("{\"kind\":\"") + kind + "\",\"item\":\"" + it + "\"";
  if (qty >= 0) body += ",\"quantity\":" + String(qty);
  if (!isnan(heightMm)) body += ",\"height_mm\":" + String(heightMm, 1);
  if (irIn >= 0) body += ",\"ir_in\":" + String(irIn);
  if (irOut >= 0) body += ",\"ir_out\":" + String(irOut);

  bool sent = postJson(body + ",\"message\":\"" + m + "\"}");
  if (!sent) {
    body += ",\"message\":\"" + m + " (offline, " + timestamp() + ")\"}";
    appendFile("/pending.txt", body);
  }
  appendFile("/log.csv", timestamp() + "," + kind + "," + it + "," + String(qty) + "," +
             (isnan(heightMm) ? String("") : String(heightMm, 1)) + "," + String(irIn) + "," + String(irOut) + "," + m +
             "," + (sent ? "sent" : "queued"));
  lastMsg = String(kind) + ": " + m;
  Serial.println("EVENT " + lastMsg + (sent ? "  [sent]" : "  [not sent]"));
}

// Sends the box's current numbers to the dashboard stock table (sets them, not adds).
String stockUrl() {
  String u = String(SERVER_URL);
  u.replace("/api/events", "/api/stock");
  return u;
}

void pushStock() {
  if (!boxLoaded) return;
  String body = "{\"item\":\"" + cleanText(currentItem) + "\""
              + ",\"expected_qty\":" + String(leftCount)
              + ",\"start_qty\":" + String(boxStart)
              + ",\"production_total\":" + String(productionTotal)
              + ",\"thickness_mm\":" + String(ITEM_MM, 1)
              + ",\"tag_uid\":\"" + boxUid + "\"}";
  stockUnsent = !postTo(stockUrl(), body);
  if (stockUnsent) Serial.println("Box numbers not sent (no Wi-Fi or server). Will retry.");
}

void alertEvent(const String& msg, float heightMm) {
  beep(2000);
  alertFlashUntil = millis() + 4000;
  sendEvent("theft_alert", currentItem, -1, heightMm, txIn, txOut, msg);
}

void flushPending() {
  if (!sdOk || WiFi.status() != WL_CONNECTED || !SD.exists("/pending.txt")) return;
  SD.remove("/pending.tmp");
  File in = SD.open("/pending.txt", FILE_READ);
  if (!in) return;
  File out = SD.open("/pending.tmp", FILE_WRITE);
  if (!out) { in.close(); return; }
  bool failed = false;
  int sent = 0;
  while (in.available()) {
    String line = in.readStringUntil('\n');
    line.trim();
    if (!line.length()) continue;
    if (!failed && sent < 10 && postJson(line)) sent++;
    else { failed = true; out.println(line); }
  }
  in.close(); out.close();
  SD.remove("/pending.txt");
  if (failed) SD.rename("/pending.tmp", "/pending.txt"); else SD.remove("/pending.tmp");
  if (sent) Serial.println("Sent " + String(sent) + " queued events");
}

// ---------------- sensors ----------------
float readCm(int trig, int echo) {
  digitalWrite(trig, LOW);  delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  long t = pulseIn(echo, HIGH, 30000);
  return t == 0 ? -1 : t * 0.0343 / 2;
}

// Sorts the readings, drops the lowest and highest fifth, and averages the rest
float trimmedAverage(float* v, int n) {
  if (n < SAMPLES * 3 / 5) return -1;
  for (int i = 1; i < n; i++) {
    float key = v[i]; int j = i - 1;
    while (j >= 0 && v[j] > key) { v[j + 1] = v[j]; j--; }
    v[j + 1] = key;
  }
  int cut = n / 5;
  float sum = 0;
  for (int i = cut; i < n - cut; i++) sum += v[i];
  return sum / (n - 2 * cut);
}

// Average of 20 readings in mm (waits about 1 second), -1 if the sensor gave too few good readings
float readStackMm() {
  float v[SAMPLES]; int n = 0;
  for (int i = 0; i < SAMPLES; i++) {
    float d = readCm(TRIG1, ECHO1);
    if (d > 0) v[n++] = d * 10.0;
    delay(35);
  }
  return trimmedAverage(v, n);
}
float heightFromDistance(float distMm) {
  float h = SENSOR_TO_BASE_MM - distMm;
  return h < 0 ? 0 : h;
}

// ---------------- IR counting ----------------
void countItem(bool goingIn) {
  lastIrActivity = millis();
  if (goingIn) { txIn++; if (expectedMm > 0) expectedMm -= ITEM_MM; }
  else         { txOut++; if (expectedMm > 0) expectedMm += ITEM_MM; }
  Serial.println(goingIn ? "IR: item IN" : "IR: item OUT");

  // With depth counting the numbers are worked out after measuring the stack
  if (boxLoaded && !(COUNT_BY_DEPTH && baseMm > 0)) {
    if (mode == MODE_STORE && goingIn) {
      leftCount++;
      lastMsg = "Stored 1 sheet";
    } else if (mode == MODE_PRODUCTION && !goingIn) {
      leftCount--;
      productionTotal++;
      if (leftCount < 0) leftCount = 0;
      lastMsg = "Sheet taken to production";
    }
  }
}

void pollIr() {
  bool s1 = digitalRead(IR1) == LOW;   // LOW = something in front
  bool s2 = digitalRead(IR2) == LOW;
  unsigned long now = millis();
  // Movement = a change that stays for 40 ms. A sensor stuck on SEEN does not block counting.
  static int steady = -1, candidate = -1;
  static unsigned long candidateAt = 0;
  int state = (s1 ? 1 : 0) | (s2 ? 2 : 0);
  if (state != candidate) { candidate = state; candidateAt = now; }
  if (now - candidateAt >= 40 && candidate != steady) {
    if (steady >= 0) { motionPending = true; lastIrActivity = now; sampling = false; }
    steady = candidate;
  }

  if (irFirst == 0) {
    if (s1 && !s2)      { irFirst = 1; irFirstAt = now; }
    else if (s2 && !s1) { irFirst = 2; irFirstAt = now; }
  } else if (irFirst == 1 && s2) {
    countItem(true);  irFirst = 3;
  } else if (irFirst == 2 && s1) {
    countItem(false); irFirst = 3;
  } else if (irFirst == 3) {
    if (!s1 && !s2) irFirst = 0;
  } else if (now - irFirstAt > 1500) {
    irFirst = 0;                       // only one sensor saw something: ignore
  }
}

// Events for the sheets counted by the IR pair (used when depth is not available)
void applyIrCounts(bool updateNumbers) {
  if ((txIn + txOut) == 0) return;
  if (updateNumbers && boxLoaded) {
    if (mode == MODE_STORE) leftCount += txIn;
    else { leftCount = max(0, leftCount - txOut); productionTotal += txOut; }
  }
  float h = lastMm > 0 ? heightFromDistance(lastMm) : NAN;
  if (mode == MODE_STORE) {
    if (txIn > 0) sendEvent("store", currentItem, txIn, h, txIn, txOut, "Stored " + String(txIn) + " sheet(s)");
    if (txOut > 0) alertEvent(String(txOut) + " sheet(s) went OUT while in STORE mode", h);
  } else {
    if (txOut > 0) sendEvent("production", currentItem, txOut, h, txIn, txOut, "Sent " + String(txOut) + " sheet(s) to production");
    if (txIn > 0) alertEvent(String(txIn) + " sheet(s) came IN while in PRODUCTION mode", h);
  }
  if (boxLoaded) pushStock();
  txIn = 0; txOut = 0;
}

// Sheets left = sheets on the tag minus how far the top of the stack has moved down
void applyDepth(float m) {
  lastMm = m;
  expectedMm = m;
  int removed = (int)lround((m - baseMm) / ITEM_MM);
  int newLeft = constrain(boxStart - removed, 0, 9999);
  int change = newLeft - leftCount;
  Serial.println("Depth " + String(m, 1) + " mm, at load " + String(baseMm, 1) + " mm, change " + String(change) + " sheet(s)");
  if (change == 0) {
    lastMsg = "Movement seen, no sheet taken";
    txIn = 0; txOut = 0;
    return;
  }
  leftCount = newLeft;
  int n = abs(change);
  float h = heightFromDistance(m);
  if (change < 0) {
    if (mode == MODE_PRODUCTION) {
      productionTotal += n;
      sendEvent("production", currentItem, n, h, txIn, txOut, "Sent " + String(n) + " sheet(s) to production");
    } else alertEvent(String(n) + " sheet(s) went OUT while in STORE mode", h);
  } else {
    if (mode == MODE_STORE) sendEvent("store", currentItem, n, h, txIn, txOut, "Stored " + String(n) + " sheet(s)");
    else alertEvent(String(n) + " sheet(s) came IN while in PRODUCTION mode", h);
  }
  pushStock();
  txIn = 0; txOut = 0;
}

void startSampling(bool forCount) {
  sampling = true;
  samplingForCount = forCount;
  sampleGood = 0; sampleTries = 0;
  sampleNext = millis();
}

void checkStack(float m);

// Takes one reading every 40 ms so the IR sensors keep being watched
void pollSampling() {
  if (!sampling || millis() < sampleNext) return;
  sampleNext = millis() + 40;
  float d = readCm(TRIG1, ECHO1);
  if (d > 0) sampleMm[sampleGood++] = d * 10.0;
  if (++sampleTries < SAMPLES) return;
  sampling = false;
  float m = trimmedAverage(sampleMm, sampleGood);
  if (!samplingForCount) { if (m > 0) checkStack(m); return; }
  motionPending = false;
  if (m > 0) applyDepth(m);
  else {
    Serial.println("Ultrasonic gave no depth: using the IR count");
    applyIrCounts(true);
  }
}

// When the movement has stopped, measure the stack (or use the IR count)
void finishTransaction() {
  if (sampling || (!motionPending && (txIn + txOut) == 0)) return;
  if (millis() - lastIrActivity < COUNT_PAUSE_MS) return;
  if (COUNT_BY_DEPTH && boxLoaded && baseMm > 0) { startSampling(true); return; }
  motionPending = false;
  applyIrCounts(false);       // numbers were already updated in countItem()
}
// Compare the real stack with where it should be
void checkStack(float m) {
  lastMm = m;
  if (expectedMm < 0) { expectedMm = m; return; }
  float diff = m - expectedMm;            // positive = stack got lower = items missing
  // The ultrasonic depth alone gives the number of sheets, even if the IR sensors saw nothing
  if (!boxLoaded || baseMm <= 0 || fabs(diff) <= ITEM_MM * 0.75) { strikes = 0; return; }
  if (++strikes < 2) return;              // must happen 2 checks in a row
  strikes = 0;
  applyDepth(m);
}

// ---------------- buttons ----------------
void loadBox(const String& uid, const String& name, float thickness, int startCount);

void pollButtons() {
  int raw = analogRead(BTN);
  // Pressing STORE loads BOARD 4mm, 10 sheets, and takes the starting depth
  static unsigned long storeHeldFrom = 0;
  static bool manualDone = false;
  if (raw > 3200) {
    if (storeHeldFrom == 0) storeHeldFrom = millis();
    else if (!manualDone && millis() - storeHeldFrom >= 100) {
      manualDone = true;
      mode = MODE_STORE;
      showModeLeds();
      loadBox("MANUAL", "BOARD 4mm", 4.0, 10);
    }
  } else { storeHeldFrom = 0; manualDone = false; }
  int wanted = raw > 3200 ? MODE_STORE : raw > 1500 ? MODE_PRODUCTION : -1;
  static int seen = -1;
  static int seenCount = 0;
  if (wanted == seen) seenCount++; else { seen = wanted; seenCount = 1; }
  if (seen >= 0 && seenCount == 3 && seen != (int)mode) {   // must be steady for 3 loops
    mode = (Mode)seen;
    showModeLeds();
    lastMsg = mode == MODE_STORE ? "Mode: STORE (scan box tag)" : "Mode: PRODUCTION";
    Serial.println(lastMsg);
  }
}

// ---------------- RFID tag ----------------
// Reads thickness (block 4), name (block 5) and starting count (block 6) from the tag.
// Must be called while the tag is still on the reader.
bool readTagData(String &name, float &thicknessMm, int &startCount) {
  MFRC522::MIFARE_Key key;
  for (byte i = 0; i < 6; i++) key.keyByte[i] = 0xFF;

  if (rfid.PCD_Authenticate(MFRC522::PICC_CMD_MF_AUTH_KEY_A, TAG_BLOCK_THICK, &key, &rfid.uid) != MFRC522::STATUS_OK)
    return false;

  byte b4[18], b5[18], b6[18];
  byte len = 18;
  if (rfid.MIFARE_Read(TAG_BLOCK_THICK, b4, &len) != MFRC522::STATUS_OK) return false;
  len = 18;
  if (rfid.MIFARE_Read(TAG_BLOCK_NAME, b5, &len) != MFRC522::STATUS_OK) return false;
  len = 18;
  if (rfid.MIFARE_Read(TAG_BLOCK_COUNT, b6, &len) != MFRC522::STATUS_OK) return false;

  int tenths = (b4[0] << 8) | b4[1];
  thicknessMm = tenths / 10.0;
  startCount = (b6[0] << 8) | b6[1];

  name = "";
  for (byte i = 0; i < 16 && b5[i] != 0; i++) name += (char)b5[i];
  return name.length() > 0 && tenths > 0;
}

void drawScreen();

void loadBox(const String& uid, const String& name, float thickness, int startCount) {
  boxLoaded = true;
  boxUid = uid;
  currentItem = name;
  ITEM_MM = thickness;
  boxStart = startCount;
  leftCount = startCount;
  productionTotal = 0;
  drawScreen();                  // show the box at once; measuring and sending take a few seconds
  float m = readStackMm();
  baseMm = m;
  if (m > 0) { expectedMm = m; lastMm = m; Serial.println("Depth at load: " + String(m, 1) + " mm"); }
  else Serial.println("No depth from ultrasonic: counting with IR only");
  motionPending = false; sampling = false;
  strikes = 0;
  lastMsg = "Box loaded: " + String(startCount) + " sheets of " + String(thickness, 1) + " mm";
  Serial.println(name + " loaded: " + String(startCount) + " sheets, " + String(thickness, 1) + " mm");
  pushStock();
  sendEvent("reading", currentItem, startCount, NAN, -1, -1, String(uid == "MANUAL" ? "Loaded by hand (no tag): " : "Tag scanned: ") + name + ", " + String(thickness, 1) + " mm, " + String(startCount) + " sheets, ID " + uid);
}

// Writes the pending name, thickness and count to the tag that is on the reader.
bool writeTagData() {
  MFRC522::MIFARE_Key key;
  for (byte i = 0; i < 6; i++) key.keyByte[i] = 0xFF;
  if (rfid.PCD_Authenticate(MFRC522::PICC_CMD_MF_AUTH_KEY_A, TAG_BLOCK_THICK, &key, &rfid.uid) != MFRC522::STATUS_OK)
    return false;

  byte thick[16] = {0}, name[16] = {0}, count[16] = {0};
  thick[0] = writeTenths >> 8;  thick[1] = writeTenths & 0xFF;
  strncpy((char*)name, writeName.c_str(), 16);
  count[0] = writeCount >> 8;   count[1] = writeCount & 0xFF;

  return rfid.MIFARE_Write(TAG_BLOCK_THICK, thick, 16) == MFRC522::STATUS_OK &&
         rfid.MIFARE_Write(TAG_BLOCK_NAME, name, 16) == MFRC522::STATUS_OK &&
         rfid.MIFARE_Write(TAG_BLOCK_COUNT, count, 16) == MFRC522::STATUS_OK;
}

void pollRfid() {
  releaseSdBus();
  if (!rfid.PICC_IsNewCardPresent() || !rfid.PICC_ReadCardSerial()) return;
  String uid = "";
  for (byte i = 0; i < rfid.uid.size; i++) {
    if (rfid.uid.uidByte[i] < 16) uid += "0";
    uid += String(rfid.uid.uidByte[i], HEX);
  }
  uid.toUpperCase();

  if (writePending) {
    bool ok = writeTagData();
    rfid.PICC_HaltA();
    rfid.PCD_StopCrypto1();
    if (ok) writePending = false;
    lastMsg = ok ? "Tag written OK" : "Write FAILED, retry";
    Serial.println(ok ? "Written OK. Remove the tag." : "Write FAILED. Hold the tag still and try again (MIFARE Classic 1K only).");
    return;
  }

  String name = "";
  float thickness = 0;
  int startCount = 0;
  bool hasData = readTagData(name, thickness, startCount);
  rfid.PICC_HaltA();
  rfid.PCD_StopCrypto1();
  Serial.println("Tag UID: " + uid);

  if (testMode) {   // only show what is on the tag, change nothing
    testTag = hasData ? name + " " + String(thickness, 1) + "mm x" + String(startCount) : "no data " + uid;
    Serial.println("Tag data: " + testTag);
    return;
  }

  if (!hasData) {
    lastMsg = "Tag has no box data. Write it first";
    return;
  }

  // STORE + scan: always start the box from the tag.
  // PRODUCTION + scan: only load if no box is loaded or it is a different box.
  bool loadNow = (mode == MODE_STORE) || !boxLoaded || uid != boxUid;
  if (loadNow) loadBox(uid, name, thickness, startCount);
  else lastMsg = currentItem + ": " + String(leftCount) + " left";
}

// ---------------- OLED ----------------
void drawScreen() {
  if (!oledOk) return;
  oled.clearDisplay();
  oled.setTextSize(1);
  oled.setTextColor(SSD1306_WHITE);
  // Layout from the sketch: team name, material from the tag, stored, production, Wi-Fi
  oled.setCursor(0, 0);
  oled.println("imaginoromansophilia");
  oled.println(writePending ? String("Place tag to write") : boxLoaded ? currentItem.substring(0, 21) : String("No box - scan tag"));
  oled.println();
  oled.print("STORE : ");
  oled.println(boxLoaded ? String(leftCount) : String("--"));
  oled.print("PRODUCTION : ");
  oled.println(boxLoaded ? String(productionTotal) : String("--"));
  oled.print("WIFI : ");
  oled.println(WiFi.status() == WL_CONNECTED ? "ON" : "OFF");
  oled.display();
}

// ---------------- Serial commands and test mode ----------------
void handleSerial() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  String lower = cmd;
  lower.toLowerCase();

  if (lower == "test") {
    testMode = !testMode;
    testTag = "none";
    if (!testMode) {   // start counting from a clean state
      irFirst = 0; txIn = 0; txOut = 0;
      motionPending = false; sampling = false;
      expectedMm = -1; strikes = 0;
      lastIrActivity = millis();
      showModeLeds();
    }
    Serial.println(testMode ? "TEST MODE ON (no counting, nothing is sent)" : "TEST MODE OFF");
  } else if (lower == "cancel") {
    writePending = false;
    Serial.println("Write cancelled");
  } else if (lower.startsWith("write ")) {
    String args = cmd.substring(6);
    int c2 = args.lastIndexOf(',');
    int c1 = c2 > 0 ? args.lastIndexOf(',', c2 - 1) : -1;
    if (c1 > 0) {
      writeName = args.substring(0, c1);
      writeName.trim();
      writeTenths = (int)round(args.substring(c1 + 1, c2).toFloat() * 10);
      writeCount = args.substring(c2 + 1).toInt();
    }
    if (c1 <= 0 || writeName.length() == 0 || writeName.length() > 16 || writeTenths <= 0 || writeCount <= 0 || writeCount > 9999) {
      writePending = false;
      Serial.println("Use: write NAME,THICKNESS,COUNT   (name up to 16 letters), e.g. write ACRYLIC 3MM,3.0,20");
      return;
    }
    writePending = true;
    Serial.println("Place the tag on the reader to write: " + writeName + ", " + String(writeTenths / 10.0, 1) + " mm, " + String(writeCount) + " sheets");
  } else if (cmd.length()) {
    Serial.println("Commands: test | write NAME,THICKNESS,COUNT | cancel");
  }
}

void runTest() {
  static unsigned long last = 0;
  if (millis() - last < 400) return;
  last = millis();

  bool i1 = digitalRead(IR1) == LOW, i2 = digitalRead(IR2) == LOW, i3 = digitalRead(IR3) == LOW;
  float d1 = readCm(TRIG1, ECHO1); delay(40);
  float d2 = readCm(TRIG2, ECHO2);
  int raw = analogRead(BTN);
  String btn = raw > 3200 ? "STORE" : raw > 1500 ? "PRODUCTION" : "none";
  outPin(LED_GREEN, raw > 3200);
  outPin(LED_RED, raw > 1500 && raw <= 3200);

  String ir = "1:" + String(i1 ? "SEEN" : "clr") + " 2:" + String(i2 ? "SEEN" : "clr") + " 3:" + String(i3 ? "SEEN" : "clr");
  String u1 = "US1: " + (d1 < 0 ? String("no echo") : String(d1, 1) + " cm");
  String u2 = "US2: " + (d2 < 0 ? String("no echo") : String(d2, 1) + " cm");
  String parts = String("RFID ") + (rfidAlive() ? "PASS" : "FAIL");
  String wifi = String("WIFI : ") + (WiFi.status() == WL_CONNECTED ? "ON" : "OFF");
  Serial.println(ir + " | " + u1 + " | " + u2 + " | BTN " + btn + " (" + String(raw) + ") | " + parts + " | " + wifi + " | TAG " + testTag);

  if (!oledOk) return;
  oled.clearDisplay();
  oled.setTextSize(1); oled.setTextColor(SSD1306_WHITE); oled.setCursor(0, 0);
  oled.println("TEST MODE");
  oled.println(ir);
  oled.println(u1);
  oled.println(u2);
  oled.println("Btn: " + btn);
  oled.println(parts);
  oled.println(wifi);
  oled.println(testTag.substring(0, 21));
  oled.display();
}

// ---------------- setup / loop ----------------
void setup() {
  Serial.begin(115200);
  Serial.setTimeout(100);
  delay(1500);
  Serial.println("Commands: test | write NAME,THICKNESS,COUNT | cancel");

  pinMode(IR1, INPUT); pinMode(IR2, INPUT); pinMode(IR3, INPUT);
  pinMode(TRIG1, OUTPUT); pinMode(ECHO1, INPUT);
  pinMode(TRIG2, OUTPUT); pinMode(ECHO2, INPUT);
  pinMode(BTN, INPUT);
  if (LED_GREEN >= 0) pinMode(LED_GREEN, OUTPUT);
  if (LED_RED >= 0) pinMode(LED_RED, OUTPUT);
  if (BUZZER >= 0) { pinMode(BUZZER, OUTPUT); outPin(BUZZER, false); }
  showModeLeds();

  Wire.begin(1, 2);   // PCB: OLED SDA = IO1, SCL = IO2
  oledOk = oled.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  if (!oledOk) Serial.println("OLED FAILED");

  // RFID and SD share one SPI bus (SCK=35, MISO=37, MOSI=36)
  SPI.begin(35, 36, 37);   // PCB: SCK 35, MISO 36, MOSI 37 (found with the reader test)
  pinMode(RFID_CS, OUTPUT); digitalWrite(RFID_CS, HIGH);
  pinMode(SD_CS, OUTPUT);   digitalWrite(SD_CS, HIGH);
  bool rfidOk = startRfid();
  Serial.printf("RFID version 0x%02X -> %s\n", rfid.PCD_ReadRegister(MFRC522::VersionReg), rfidOk ? "PASS" : "FAIL");
  if (USE_SD) {
    sdOk = startSd();
    Serial.println(sdOk ? "SD PASS" : "SD FAIL (events will not be saved offline)");
  }

  if (oledOk) {   // show the result for 2 seconds
    oled.clearDisplay();
    oled.setTextSize(1); oled.setTextColor(SSD1306_WHITE); oled.setCursor(0, 0);
    oled.println("imaginoromansophilia");
    oled.println();
    oled.println(rfidOk ? "RFID : PASS" : "RFID : FAIL");
    oled.display();
    delay(2000);
  }

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) { delay(250); }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("WiFi OK, IP " + WiFi.localIP().toString());
    configTime(TZ_OFFSET_SEC, 0, "pool.ntp.org", "time.nist.gov");
  } else {
    Serial.println("WiFi not connected yet (will keep trying; events are saved on SD)");
  }
  // Starting Wi-Fi draws a burst of current which can upset the RC522, so start it again.
  startRfid();

  float m = readStackMm();
  if (m > 0) { expectedMm = m; lastMm = m; }
  lastIrActivity = millis();
  lastCheck = lastReading = lastPending = millis();
  sendEvent("reading", currentItem, -1, m > 0 ? heightFromDistance(m) : NAN, -1, -1, "Board online");
}

void loop() {
  unsigned long now = millis();

  handleSerial();
  if (testMode) {
    pollRfid();
    runTest();
    delay(5);
    return;
  }

  pollIr();
  pollButtons();
  pollRfid();
  finishTransaction();
  pollSampling();

  bool quiet = (now - lastIrActivity) > IDLE_BEFORE_MEASURE && !sampling && !motionPending && (txIn + txOut) == 0;
  if (quiet && now - lastCheck >= CHECK_EVERY_MS) { lastCheck = millis(); startSampling(false); }
  if (quiet && now - lastReading >= READING_EVERY_MS) {
    lastReading = millis();
    if (lastMm > 0) sendEvent("reading", currentItem, -1, heightFromDistance(lastMm), -1, -1, "Stack height check");
  }
  if (now - lastPending >= RETRY_PENDING_MS) {
    lastPending = millis();
    flushPending();
    // Send the box totals after the queued events, so the totals are the final word.
    if (stockUnsent && !(sdOk && SD.exists("/pending.txt"))) pushStock();
  }

  // Every 10 s, when nothing is moving, restart the reader or card if it stopped answering.
  static unsigned long lastHealth = 0;
  if (quiet && now - lastHealth >= 10000) {
    lastHealth = millis();
    if (!rfidAlive()) Serial.println(startRfid() ? "RFID restarted" : "RFID not answering (check wires)");
    if (sdOk) {
      File root = SD.open("/");
      if (root) root.close(); else { SD.end(); sdOk = false; }
    }
    if (USE_SD && !sdOk) {
      sdOk = SD.begin(SD_CS, SPI);
      if (sdOk) Serial.println("SD restarted"); else SD.end();
    }
  }

  if (buzzerOffAt && now >= buzzerOffAt) { outPin(BUZZER, false); buzzerOffAt = 0; }

  // Alert indication: red LED flashes fast (green off) for a few seconds, then the mode LEDs return.
  static bool wasFlashing = false;
  if (now < alertFlashUntil) {
    wasFlashing = true;
    outPin(LED_GREEN, false);
    outPin(LED_RED, (now / 150) % 2 == 0);
  } else if (wasFlashing) {
    wasFlashing = false;
    showModeLeds();
  }
  if (now - lastDraw >= 300) { lastDraw = now; drawScreen(); }
  delay(5);
}
