/*
  no_imu_test  -  the pointer sketch with BOTH motion sensors switched off (GY-271 compass + MPU6050).

  PURPOSE: find out whether the sensors are what causes "Compass lost, retrying". Everything else is
  copied unchanged from compass_gps_lora.ino: OLED, GPS, LoRa send/receive, target handling, BLE switch,
  serial commands t / g / o / l / p. Nothing in this sketch ever talks to address 0x0D, 0x1E, 0x2C, 0x0C or 0x68.

  WITHOUT A COMPASS the arrow needs another idea of "which way am I facing":
    - While you are MOVING (above ~3.6 km/h) the heading is your GPS course over ground,
      so the arrow is relative to the direction you are walking.
    - While standing still it holds the last heading for 20 s, then falls back to NORTH-UP:
      the dial's "N" is at the top and the arrow shows the true bearing to the target.
    - 'n' forces north-up. The simulated position ('o') is always north-up.

  I2C WATCHDOG (new): once a second the OLED is probed. If it stops answering, Serial prints the time and
  whether LoRa was transmitting at that moment, then the bus is reset (9 clock pulses + STOP) and the
  display restarted. If the OLED never drops out with the sensors off, but "Compass lost" returns with them
  on, the sensors (or their wiring) are the cause. If the OLED drops out at the moment of a LoRa
  transmit, the cause is power sag or RF pickup, not the sensors.

  LORA: this build sends only this device's position (lat,lon,seq); there is no free-text sending.
  Every packet received is printed as  LoRa rx: "..."  with RSSI/SNR and its first 10 characters show on
  the screen for 4 s. A received "lat,lon" packet becomes the target.

  IMPORTANT FOR A TRUE TEST: switching the sensors off in software leaves them powered and wired to the
  same SDA/SCL as the OLED, and a misbehaving I2C chip can hold the bus up even when never addressed.
  For the cleanest result, also unplug (or lift the VCC wire of) the GY-271 and the MPU6050 while testing.
  The I2C scan at start-up shows which devices are still on the bus.

  Pins, libraries and LoRa settings are identical to compass_gps_lora.ino (pin map A, the #define values).
  USE_BLE is kept at the value your original has, so that only the sensors differ. Put this file in a
  folder named  no_imu_test .

  MAGNETOMETER VERSION: this build talks to the GY-271 magnetometer ONLY (QMC5883L 0x0D, HMC5883L 0x1E or
  QMC5883P 0x2C, detected automatically). The MPU6050 at 0x68 is still never addressed. The heading is now
  the compass heading relative to TRUE north, available while standing still. If the compass is missing or
  drops out, the sketch falls back to the GPS-course heading above. There is no accelerometer, so there is
  NO tilt compensation: keep the device level. Serial: k = calibrate (turn it flat for 20 s), m = compass info.
*/

#define USE_BLE 1

#include <Wire.h>
#include <SPI.h>
#include <math.h>
#include <Preferences.h>

#include <LittleFS.h>

#include <TinyGPSPlus.h>
#include <RadioLib.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#if USE_BLE
#include <NimBLEDevice.h>
#endif

// ---------- Pins ----------
#define SDA_PIN  8
#define SCL_PIN  9

#define LORA_SCK  4
#define LORA_MISO 5
#define LORA_MOSI 6
#define LORA_NSS  2
#define LORA_DIO0 1
#define LORA_RST  0

#define GPS_RX_PIN 20   // ESP32 RX <- GPS TX
#define GPS_TX_PIN 21   // ESP32 TX -> GPS RX
#define GPS_BAUD   9600

// ---------- OLED ----------
#define SCREEN_W 128
#define SCREEN_H 64     // the layout below is designed for 128x64
#define C_BLACK SSD1306_BLACK
#define C_WHITE SSD1306_WHITE

// ---------- GPS / target settings ----------
const double DEFAULT_TARGET_LAT = 0.0;   // 0,0 = "not set". Use the 't' serial command instead if you prefer.
const double DEFAULT_TARGET_LON = 0.0;
const int    MIN_SATS    = 4;            // a fix needs at least this many satellites...
const double MAX_HDOP    = 5.0;          // ...and an HDOP below this (lower = better)
const float  NEAR_M      = 10.0f;        // closer than this: show a ring instead of an arrow
const uint32_t FIX_STALE_MS = 10000;     // status shows "Lost" after this long without a good fix

// ---------- LoRa settings (must be identical on both devices) ----------
const float    LORA_FREQ_MHZ  = 868.3;   // UK/EU 868 MHz band. US: 915.0, but check your local rules.
const float    LORA_BW_KHZ    = 125.0;
const uint8_t  LORA_SF        = 9;       // spreading factor 7..12 (higher = longer range, slower, more airtime)
const uint8_t  LORA_CR        = 5;       // coding rate denominator: 5 means 4/5
const uint8_t  LORA_SYNC_WORD = 0x12;    // change it (e.g. 0x42) to keep other LoRa users out of your link
const int8_t   LORA_POWER_DBM = 14;      // 14 dBm = 25 mW, the usual limit in the 868.0-868.6 MHz sub-band
const uint16_t LORA_PREAMBLE  = 8;

const bool     SEND_OWN_POSITION = true;     // broadcast THIS device's position every SEND_INTERVAL_MS (unencrypted!)
const uint32_t SEND_INTERVAL_MS  = 60000;    // how often (plus 0-3 s random jitter so two devices don't stay in step)
const uint32_t TWIN_STALE_MS     = 300000;   // status shows "OLD" if no twin position for this long (5 min)

#if USE_BLE
// ---------- BLE settings (only used when USE_BLE is 1) ----------
const char*    BLE_NAME              = "ESP32-Pointer";
const bool     BLE_SEND_OWN_POSITION = true;   // true: also send THIS device's position to the phone (location data
                                                // leaves the device and goes to your broker, so it is off by default)
const uint32_t BLE_SEND_INTERVAL_MS  = 120000;   // Adafruit IO free tier: max 30 messages/min
#endif

// ---------- Display settings ----------
const float    REDRAW_DEG       = 3.0f;  // only redraw if the arrow / north label moved by this much
const uint32_t DRAW_INTERVAL_MS = 50;

// ---------- Hardware objects ----------
// The clock arguments keep the I2C bus at 400 kHz while the OLED is being refreshed and put it back to
// 200 kHz afterwards for the sensors.
Adafruit_SSD1306 display(SCREEN_W, SCREEN_H, &Wire, -1, 400000UL, 200000UL);
bool    oledOk = false;
uint8_t oledAddr = 0;

// SX1276 on the default SPI bus; the pins are assigned with SPI.begin() in initLora().
SX1276 radio = new Module(LORA_NSS, LORA_DIO0, LORA_RST, RADIOLIB_NC, SPI);

TinyGPSPlus gps;
HardwareSerial gpsSerial(1);

// ---------- Types ----------
// NOTE: keep these above the first function (the Arduino IDE auto-generates prototypes there).
struct V3 { float x, y, z; };
enum ScreenMode { SM_NONE, SM_ARROW, SM_NEAR };
// Everything shown as text on the right of the screen. Each line is at most 10 characters.
struct ScreenText {
  char dist[12];      // e.g. "523 m", "1.2 km"
  char gpsTxt[11];
  char twinTxt[11];
  char infoTxt[11];
  bool loraLink;
  bool bleLink;
};

float wrap180(float a) { while (a > 180) a -= 360; while (a <= -180) a += 360; return a; }
float wrap360(float a) { while (a >= 360) a -= 360; while (a < 0) a += 360; return a; }

// ---------- I2C helpers ----------
bool probe(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}
void writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}
bool readBytes(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

// ---------- OLED ----------
void initOled() {
  if (probe(0x3C)) oledAddr = 0x3C;
  else if (probe(0x3D)) oledAddr = 0x3D;
  // begin(): last argument false = Wire is already started, don't restart it
  if (oledAddr && display.begin(SSD1306_SWITCHCAPVCC, oledAddr, true, false)) {
    oledOk = true;
    display.clearDisplay();
    display.setTextWrap(false);
    display.display();
  } else {
    Serial.println("SSD1306 OLED not found at 0x3C / 0x3D - running without a display.");
  }
}

// ---------- Position and target ----------
bool haveFix = false;                 // a good GPS fix has been seen at least once
double myLat = 0, myLon = 0;          // last GOOD GPS position (kept if the fix is lost)
uint32_t myFixMs = 0;

bool simOn = false;                   // simulated own position, for indoor testing
double simLat = 0, simLon = 0;

bool targetSet = false;
double tgtLat = 0, tgtLon = 0;
Preferences tprefs;
bool targetFromTwin = false;          // true if the current target came from the twin (LoRa or BLE)
const char *targetSrc = "";           // "LoRa", "BLE" or "BLE-old" when targetFromTwin is true
uint32_t targetUpdatedMs = 0;         // when the last twin position arrived
long lastTwinSeq = -1;
bool liveTwinSinceBoot = false;       // true once a LIVE twin position (LoRa or BLE) has arrived since boot.
                                      // "BLE-old" replays from the phone don't count, and are ignored after this.

// Reads GPS characters and keeps the last position that passed the quality check.
void pollGps() {
  while (gpsSerial.available() > 0) gps.encode(gpsSerial.read());
  if (gps.location.isUpdated()) {
    bool good = gps.location.isValid() &&
                gps.satellites.isValid() && (int)gps.satellites.value() >= MIN_SATS &&
                gps.hdop.isValid() && gps.hdop.hdop() < MAX_HDOP;
    if (good) {
      myLat = gps.location.lat();
      myLon = gps.location.lng();
      myFixMs = millis();
      haveFix = true;
    }
  }
}

// Position to point from: the simulated one if enabled, otherwise the last good GPS fix.
bool getOwnPosition(double &la, double &lo, uint32_t &ageMs) {
  if (simOn) { la = simLat; lo = simLon; ageMs = 0; return true; }
  if (!haveFix) return false;
  la = myLat; lo = myLon; ageMs = millis() - myFixMs;
  return true;
}

void saveTarget() {
  tprefs.begin("target", false);
  tprefs.putDouble("lat", tgtLat);
  tprefs.putDouble("lon", tgtLon);
  tprefs.putBool("set", true);
  tprefs.end();
}

void loadTarget() {
  if (tprefs.begin("target", true)) {
    if (tprefs.getBool("set", false)) {
      tgtLat = tprefs.getDouble("lat", 0);
      tgtLon = tprefs.getDouble("lon", 0);
      targetSet = true;
    }
    tprefs.end();
  }
  if (!targetSet && (DEFAULT_TARGET_LAT != 0.0 || DEFAULT_TARGET_LON != 0.0)) {
    tgtLat = DEFAULT_TARGET_LAT;
    tgtLon = DEFAULT_TARGET_LON;
    targetSet = true;
  }
}

// ---------- Screen state ----------
const int CX = 32, CY = 35;       // centre of the compass dial (dial radius 28)
ScreenMode drawnMode = SM_NONE;
float drawnNeedle = 0, drawnNorth = 0;
ScreenText drawnText;
bool forceRedraw = true;
int lastCalSec = -1;             // -1 = not showing the calibration countdown

char statusMsg[24] = "";         // short message shown for 4 s on the bottom text line (max 10 chars fit)
uint32_t statusUntil = 0;
void setStatus(const char *msg) {
  strncpy(statusMsg, msg, sizeof(statusMsg) - 1);
  statusMsg[sizeof(statusMsg) - 1] = 0;
  statusUntil = millis() + 4000;
}

// Called whenever a target is set locally (serial)
void setTarget(double la, double lo, bool save) {
  tgtLat = la; tgtLon = lo; targetSet = true;
  targetFromTwin = false;
  targetSrc = "";
  if (save) saveTarget();
  setStatus("Target set");
}

// Shared by LoRa and BLE: turns "lat,lon" or "lat,lon,seq" text into the new target.
bool applyTwinPosition(const char *text, const char *src) {
  double la = 0, lo = 0;
  long seq = -1;
  int n = sscanf(text, " %lf , %lf , %ld", &la, &lo, &seq);
  bool valid = n >= 2 && fabs(la) <= 90.0 && fabs(lo) <= 180.0 &&
               !(la == 0.0 && lo == 0.0);               // 0,0 is what a GPS with no fix often reports
  if (valid) {
    lastTwinSeq = seq;
    tgtLat = la; tgtLon = lo;
    targetSet = true;
    targetFromTwin = true;
    targetSrc = src;
    targetUpdatedMs = millis();
    if (strcmp(src, "BLE-old") != 0) liveTwinSinceBoot = true;   // a replayed last-known value is not live data
    saveTarget();
    if (n >= 3) Serial.printf("%s rx -> twin position %.6f, %.6f (seq %ld)\n", src, la, lo, seq);
    else        Serial.printf("%s rx -> twin position %.6f, %.6f\n", src, la, lo);
  } else {
    Serial.printf("%s rx ignored (not lat,lon): \"%s\"\n", src, text);
  }
  return valid;
}

// ---------- LoRa (SX1276): the primary link to the twin ----------
volatile bool loraFlag = false;      // set by the DIO0 interrupt: a packet arrived OR a transmit finished
bool     loraOk = false;
bool     loraTransmitting = false;
bool     loraSendNow = false;        // set by the 'l' serial command
uint32_t loraTxStartMs = 0;
uint32_t loraNextSendMs = 0;
bool     loraHeard = false;          // a valid twin packet has been received at least once
uint32_t loraLastRxMs = 0;
float    loraRssi = 0, loraSnr = 0;
uint32_t loraTxCount = 0, loraRxCount = 0;

void IRAM_ATTR onLoraDio0() {
  loraFlag = true;
}

void loraStartRx() {
  int state = radio.startReceive();
  if (state != RADIOLIB_ERR_NONE) Serial.printf("LoRa startReceive failed, code %d\n", state);
}

void initLora() {
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_NSS);
  Serial.print("LoRa init... ");
  int state = radio.begin(LORA_FREQ_MHZ, LORA_BW_KHZ, LORA_SF, LORA_CR, LORA_SYNC_WORD,
                          LORA_POWER_DBM, LORA_PREAMBLE);
  if (state != RADIOLIB_ERR_NONE) {
    Serial.printf("FAILED, code %d (check wiring, 3V3 supply and the NSS/RST/DIO0 pins)\n", state);
    loraOk = false;
    return;
  }
  radio.setPacketReceivedAction(onLoraDio0);   // DIO0 = "RX done" while listening, "TX done" while sending
  loraOk = true;
  Serial.printf("OK  %.1f MHz  BW %.0f kHz  SF%d  CR 4/%d  %d dBm  sync 0x%02X\n",
                LORA_FREQ_MHZ, LORA_BW_KHZ, LORA_SF, LORA_CR, LORA_POWER_DBM, LORA_SYNC_WORD);
  loraStartRx();
}

// Called from loop(): finishes a transmit, or reads a received packet and turns it into the target.
void handleLora() {
  if (!loraOk) return;

  if (loraTransmitting && millis() - loraTxStartMs > 3000) {   // TX-done interrupt never came: recover
    Serial.println("LoRa TX timeout, recovering");
    radio.finishTransmit();
    loraTransmitting = false;
    loraFlag = false;
    loraStartRx();
    return;
  }
  if (!loraFlag) return;
  loraFlag = false;

  if (loraTransmitting) {                 // the interrupt means "transmit finished"
    radio.finishTransmit();
    loraTransmitting = false;
    loraStartRx();
    return;
  }

  // Otherwise a packet has arrived
  char buf[64];
  size_t len = radio.getPacketLength();
  if (len > sizeof(buf) - 1) len = sizeof(buf) - 1;
  int state = radio.readData((uint8_t*)buf, len);
  if (state == RADIOLIB_ERR_NONE) {
    buf[len] = 0;
    float rssi = radio.getRSSI();
    float snr  = radio.getSNR();
    for (size_t i = 0; i < len; i++) if (buf[i] < 32 || buf[i] > 126) buf[i] = '?';   // printable characters only
    loraRssi = rssi; loraSnr = snr;
    loraLastRxMs = millis();
    loraHeard = true;
    loraRxCount++;
    Serial.printf("LoRa rx: \"%s\"  (%u bytes, RSSI %.0f dBm, SNR %.1f dB)\n", buf, (unsigned)len, rssi, snr);
    char shown[11];
    strncpy(shown, buf, sizeof(shown) - 1);
    shown[sizeof(shown) - 1] = 0;
    setStatus(shown);                                    // first 10 characters on the screen for 4 s
    double la = 0, lo = 0;
    if (sscanf(buf, " %lf , %lf", &la, &lo) == 2 && fabs(la) <= 90.0 && fabs(lo) <= 180.0 && !(la == 0.0 && lo == 0.0))
      applyTwinPosition(buf, "LoRa");                    // a lat,lon packet also becomes the target
  } else if (state == RADIOLIB_ERR_CRC_MISMATCH) {
    Serial.println("LoRa rx: CRC error, packet dropped");
  } else {
    Serial.printf("LoRa rx failed, code %d (len=%u, irq=0x%04X)\n", state, (unsigned)len, radio.getIrqFlags());
  }
  loraStartRx();                          // back to listening
}

// Broadcasts this device's position as "lat,lon,seq" every SEND_INTERVAL_MS (or at once after 'l').
void sendOwnPosition() {
  if (!loraOk || loraTransmitting || loraFlag) return;   // loraFlag set = a packet is waiting to be read first

  double la, lo;
  uint32_t age;
  bool have = getOwnPosition(la, lo, age);
  if (loraSendNow) {
    loraSendNow = false;
    if (!have) { Serial.println("LoRa: no position to send yet (wait for a GPS fix, or use 'o')."); return; }
  } else {
    if (!SEND_OWN_POSITION || simOn || !have || age > FIX_STALE_MS) return;   // real, fresh fixes only
    if ((int32_t)(millis() - loraNextSendMs) < 0) return;
  }

  static uint16_t seq = 0;
  char p[40];
  snprintf(p, sizeof(p), "%.6f,%.6f,%u", la, lo, (unsigned)seq++);
  int state = radio.startTransmit((uint8_t*)p, strlen(p));
  if (state == RADIOLIB_ERR_NONE) {
    loraTransmitting = true;
    loraTxStartMs = millis();
    loraTxCount++;
    Serial.printf("LoRa tx: %s\n", p);
  } else {
    Serial.printf("LoRa tx FAILED, code %d\n", state);
    loraStartRx();
  }
  loraNextSendMs = millis() + SEND_INTERVAL_MS + (uint32_t)random(0, 3000);
}

#if USE_BLE
// ---------- BLE (talks to the relay app on the phone) - DISABLED unless USE_BLE is 1 ----------
// Same UUIDs as the relay app (Nordic UART layout).
static const char* SERVICE_UUID = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
static const char* RX_UUID      = "6e400002-b5a3-f393-e0a9-e50e24dcca9e";  // phone -> this device (write)
static const char* TX_UUID      = "6e400003-b5a3-f393-e0a9-e50e24dcca9e";  // this device -> phone (notify)

NimBLECharacteristic* bleTx = nullptr;
volatile bool bleConnected = false;
volatile bool bleSubscribed = false;
volatile bool bleSendNow = false;

// The BLE callbacks run in a different task from loop(), so they only copy the text into this buffer
// and set a flag; loop() does the actual work.
char rxBuf[64];
volatile bool rxPending = false;

class ServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* s, NimBLEConnInfo& connInfo) override {
    bleConnected = true;
  }
  void onDisconnect(NimBLEServer* s, NimBLEConnInfo& connInfo, int reason) override {
    bleConnected = false;
    bleSubscribed = false;
    NimBLEDevice::startAdvertising();
  }
};

class RxCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c, NimBLEConnInfo& connInfo) override {
    NimBLEAttValue v = c->getValue();
    size_t n = v.size();
    if (n == 0 || rxPending) return;          // ignore if the previous message is still unprocessed
    if (n > sizeof(rxBuf) - 1) n = sizeof(rxBuf) - 1;
    memcpy(rxBuf, v.data(), n);
    rxBuf[n] = 0;
    rxPending = true;
  }
};

class TxCallbacks : public NimBLECharacteristicCallbacks {
  void onSubscribe(NimBLECharacteristic* c, NimBLEConnInfo& connInfo, uint16_t subValue) override {
    bleSubscribed = (subValue != 0);
    if (subValue) bleSendNow = true;          // the phone just started listening: send straight away
  }
};

void initBle() {
  NimBLEDevice::init(BLE_NAME);

  NimBLEServer* server = NimBLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());

  NimBLEService* svc = server->createService(SERVICE_UUID);

  // The relay app requires BOTH characteristics to exist, even if this device never sends anything.
  bleTx = svc->createCharacteristic(TX_UUID, NIMBLE_PROPERTY::NOTIFY);
  bleTx->setCallbacks(new TxCallbacks());

  NimBLECharacteristic* rx = svc->createCharacteristic(
      RX_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
  rx->setCallbacks(new RxCallbacks());

  server->start();

  // The 128-bit UUID and the name do not both fit in one advertising packet:
  // UUID in the advert, name in the scan response.
  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();

  NimBLEAdvertisementData advData;
  advData.setFlags(BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP);
  advData.addServiceUUID(SERVICE_UUID);
  adv->setAdvertisementData(advData);

  NimBLEAdvertisementData scanData;
  scanData.setName(BLE_NAME);
  adv->setScanResponseData(scanData);
  adv->enableScanResponse(true);

  adv->start();
}

// Called from loop(): turns a received "lat,lon[,seq]" message into the new target.
// A message starting "L:" is the phone replaying the twin's last-known position from the MQTT broker.
// That value may be old, so it is only used until the first live twin packet (LoRa or BLE) has arrived
// since boot; after that it is ignored, so an old broker value can never replace live data.
void handleBleWrite() {
  if (!rxPending) return;
  char local[64];
  memcpy(local, rxBuf, sizeof(local));
  rxPending = false;
  if (local[0] == 'L' && local[1] == ':') {
    if (liveTwinSinceBoot) {
      Serial.println("BLE-old rx ignored (live twin data already received since boot)");
      return;
    }
    applyTwinPosition(local + 2, "BLE-old");
    return;
  }
  applyTwinPosition(local, "BLE");
}

// Optional: send this device's own position to the phone as "lat,lon,seq".
void bleSendOwnPosition() {
  if (!BLE_SEND_OWN_POSITION || !bleSubscribed || simOn || !haveFix) return;
  if (millis() - myFixMs > FIX_STALE_MS) return;        // only send a fresh fix
  static uint32_t lastSend = 0;
  static uint16_t seq = 0;
  if (!bleSendNow && millis() - lastSend < BLE_SEND_INTERVAL_MS) return;

  char p[40];
  snprintf(p, sizeof(p), "%.6f,%.6f,%u", myLat, myLon, (unsigned)seq++);
  bleTx->setValue((uint8_t*)p, strlen(p));
  bool ok = bleTx->notify();
  Serial.printf("BLE tx: %s [%s]\n", p, ok ? "ok" : "FAILED");
  lastSend = millis();
  bleSendNow = false;
}
#endif  // USE_BLE

// ---------- Screen drawing (128x64 OLED, buffered: clear, draw everything, push) ----------
void printCentered(const char *s, int y, int size) {
  int w = (int)strlen(s) * 6 * size;
  int x = (SCREEN_W - w) / 2;
  if (x < 0) x = 0;
  display.setTextSize(size);
  display.setTextColor(C_WHITE);
  display.setCursor(x, y);
  display.print(s);
}

void showMessage(const char *l1, const char *l2) {
  if (!oledOk) return;
  bool big = strlen(l1) <= 10 && strlen(l2) <= 10;
  display.clearDisplay();
  printCentered(l1, big ? 16 : 22, big ? 2 : 1);
  printCentered(l2, big ? 38 : 36, big ? 2 : 1);
  display.display();
}

void showCalMessage(int secLeft) {
  if (!oledOk) return;
  char buf[16];
  snprintf(buf, sizeof(buf), "%d s left", secLeft);
  display.clearDisplay();
  printCentered("Spin flat", 14, 2);
  printCentered(buf, 38, 2);
  display.display();
}

// Dial: ring, ticks every 30 degrees, and a fixed triangle at the top = the way the device faces
void drawDial() {
  display.drawCircle(CX, CY, 28, C_WHITE);
  for (int a = 0; a < 360; a += 30) {
    float r = a * PI / 180.0f;
    display.drawLine(CX + (int)lroundf(25 * sinf(r)), CY - (int)lroundf(25 * cosf(r)),
                     CX + (int)lroundf(28 * sinf(r)), CY - (int)lroundf(28 * cosf(r)), C_WHITE);
  }
  display.fillTriangle(CX, 0, CX - 4, 6, CX + 4, 6, C_WHITE);
}

// Arrow pointing along screenAngleDeg (clockwise from screen-up): solid head, outlined tail
void drawNeedle(float screenAngleDeg) {
  float r = screenAngleDeg * PI / 180.0f;
  float sx = sinf(r), cy = cosf(r);            // direction of the tip on screen
  float px = cy, py = sx;                      // perpendicular (for the base width)
  const int LEN_N = 17, LEN_S = 10, HALF_W = 5;

  int tx  = CX + (int)lroundf(LEN_N * sx),  ty  = CY - (int)lroundf(LEN_N * cy);    // tip
  int sxp = CX - (int)lroundf(LEN_S * sx),  syp = CY + (int)lroundf(LEN_S * cy);    // tail end
  int b1x = CX + (int)lroundf(HALF_W * px), b1y = CY + (int)lroundf(HALF_W * py);
  int b2x = CX - (int)lroundf(HALF_W * px), b2y = CY - (int)lroundf(HALF_W * py);

  display.fillTriangle(tx, ty, b1x, b1y, b2x, b2y, C_WHITE);     // head: solid
  display.drawTriangle(sxp, syp, b1x, b1y, b2x, b2y, C_WHITE);   // tail: outline only
  display.fillCircle(CX, CY, 2, C_WHITE);
}

void drawNorthLabel(float angleDeg) {
  float r = angleDeg * PI / 180.0f;
  int lx = CX + (int)lroundf(22 * sinf(r)) - 3;
  int ly = CY - (int)lroundf(22 * cosf(r)) - 4;
  display.setTextSize(1);
  display.setTextColor(C_WHITE, C_BLACK);      // black background keeps it readable over the ticks
  display.setCursor(lx, ly);
  display.print("N");
}

// Right-hand side: link indicators, distance and three short status lines
void drawTexts(const ScreenText &t) {
  const int X0 = 66;
  display.setTextWrap(false);
  display.setTextColor(C_WHITE);
  display.setTextSize(1);

  display.setCursor(X0, 0);
  display.print("LoRa");
  if (t.loraLink) display.fillCircle(X0 + 30, 3, 3, C_WHITE);   // filled = twin heard recently
  else            display.drawCircle(X0 + 30, 3, 3, C_WHITE);
#if USE_BLE
  display.setCursor(X0 + 38, 0);
  display.print("BT");
  if (t.bleLink) display.fillCircle(X0 + 57, 3, 3, C_WHITE);    // filled = phone connected
  else           display.drawCircle(X0 + 57, 3, 3, C_WHITE);
#endif

  if (t.dist[0]) {
    char num[12];
    strncpy(num, t.dist, sizeof(num) - 1);
    num[sizeof(num) - 1] = 0;
    const char *unit = "";
    char *sp = strchr(num, ' ');
    if (sp) { *sp = 0; unit = sp + 1; }
    int nl = (int)strlen(num), ul = (int)strlen(unit);
    int sz = (nl * 12 + 4 + ul * 6 <= SCREEN_W - X0) ? 2 : 1;   // big digits if they fit
    display.setTextSize(sz);
    display.setCursor(X0, sz == 2 ? 14 : 22);
    display.print(num);
    display.setTextSize(1);
    display.setCursor(X0 + nl * 6 * sz + 4, 22);
    display.print(unit);
  }

  display.setTextSize(1);
  display.setCursor(X0, 34); display.print(t.gpsTxt);
  display.setCursor(X0, 44); display.print(t.twinTxt);
  display.setCursor(X0, 54); display.print(t.infoTxt);
}

void renderScreen(ScreenMode mode, float needleAngle, float northAngle, const ScreenText &t) {
  if (!oledOk) return;
  display.clearDisplay();
  drawDial();
  if (mode == SM_ARROW) {
    drawNeedle(needleAngle);
  } else if (mode == SM_NEAR) {
    display.drawCircle(CX, CY, 10, C_WHITE);
    display.drawCircle(CX, CY, 9, C_WHITE);
    display.fillCircle(CX, CY, 2, C_WHITE);
  }
  drawNorthLabel(northAngle);                  // drawn after the arrow so it is always visible
  drawTexts(t);
  display.display();
}

void fmtDist(char *out, size_t n, float m) {
  if (m < 1000.0f)       snprintf(out, n, "%d m", (int)(m + 0.5f));
  else if (m < 10000.0f) snprintf(out, n, "%.1f km", m / 1000.0f);
  else                   snprintf(out, n, "%d km", (int)(m / 1000.0f + 0.5f));
}

// Short age text: "42s", "7m", "3h"
void fmtAge(char *out, size_t n, uint32_t ms) {
  uint32_t sec = ms / 1000;
  if (sec < 100)       snprintf(out, n, "%lus", (unsigned long)sec);
  else if (sec < 6000) snprintf(out, n, "%lum", (unsigned long)(sec / 60));
  else                 snprintf(out, n, "%luh", (unsigned long)(sec / 3600));
}

// Fills the three status lines (max 10 characters each, so they fit beside the dial)
void buildScreenText(ScreenText &t, bool haveOwn, uint32_t ageMs, const char *dist) {
  memset(&t, 0, sizeof(t));
  strncpy(t.dist, dist, sizeof(t.dist) - 1);
  int sats = gps.satellites.isValid() ? (int)gps.satellites.value() : 0;

  // line 1: GPS
  if (simOn)                                              snprintf(t.gpsTxt, sizeof(t.gpsTxt), "SIMULATED");
  else if (gps.charsProcessed() < 10 && millis() > 3000)  snprintf(t.gpsTxt, sizeof(t.gpsTxt), "GPS: none");
  else if (!haveOwn)                                      snprintf(t.gpsTxt, sizeof(t.gpsTxt), "No fix s%d", sats);
  else if (ageMs > FIX_STALE_MS)                          snprintf(t.gpsTxt, sizeof(t.gpsTxt), "Lost %lus", (unsigned long)(ageMs / 1000));
  else                                                    snprintf(t.gpsTxt, sizeof(t.gpsTxt), "GPS %dsat", sats);

  // line 2: where the target came from
  if (!targetSet) {
    snprintf(t.twinTxt, sizeof(t.twinTxt), "No target");
  } else if (targetFromTwin) {
    char age[8];
    uint32_t a = millis() - targetUpdatedMs;
    fmtAge(age, sizeof(age), a);
    snprintf(t.twinTxt, sizeof(t.twinTxt), "%s %s", a > TWIN_STALE_MS ? "OLD" : "Twin", age);
  } else {
    snprintf(t.twinTxt, sizeof(t.twinTxt), "Manual tgt");
  }

  // line 3: a short message, otherwise the LoRa state
  if (millis() < statusUntil)  snprintf(t.infoTxt, sizeof(t.infoTxt), "%s", statusMsg);
  else if (!loraOk)            snprintf(t.infoTxt, sizeof(t.infoTxt), "LoRa FAIL");
  else if (!loraHeard)         snprintf(t.infoTxt, sizeof(t.infoTxt), "LoRa wait");
  else                         snprintf(t.infoTxt, sizeof(t.infoTxt), "RSSI %.0f", loraRssi);

  t.loraLink = loraOk && loraHeard && (millis() - loraLastRxMs < TWIN_STALE_MS);
#if USE_BLE
  t.bleLink = bleConnected;
#else
  t.bleLink = false;
#endif
}

// ---------- Magnetometer (GY-271 module, magnetometer only) ----------
const bool     USE_MAG              = true;    // false = go back to the GPS-course heading only
const float    MAG_DECLINATION_DEG  = 0.0f;    // magnetic -> TRUE north, east positive. Look yours up (UK: small, ~0-1 deg)
const float    MAG_MOUNT_OFFSET_DEG = -90.0f;    // added to the heading if the module's X axis is not the device's "forward"
const bool     MAG_REVERSE          = true;   // set true if the heading goes DOWN when you turn clockwise
const uint32_t MAG_READ_MS          = 50;      // 20 reads per second
const uint32_t MAG_CAL_MS           = 20000;   // length of the calibration spin
const int      MAG_FAIL_LIMIT       = 10;      // this many failed reads in a row = "Compass lost"

enum MagType { MAG_NONE, MAG_QMC5883L, MAG_HMC5883L, MAG_QMC5883P };
MagType  magType = MAG_NONE;
uint8_t  magAddr = 0;
bool     magOk = false;                 // the chip is answering
bool     magHeadingValid = false;       // at least one sample has been turned into a heading
float    magHeadingSm = 0;              // smoothed heading, degrees clockwise from true north
float    magRawX = 0, magRawY = 0;
int      magFails = 0;
uint32_t magLastReadMs = 0, magLastInitMs = 0;

struct MagCal { float ox, oy, sx, sy; bool valid; };
MagCal   magCal = {0, 0, 1, 1, false};  // hard-iron offsets and soft-iron scale, set by the 'k' command
bool     magCalActive = false;
uint32_t magCalStartMs = 0;
float    calMinX = 0, calMaxX = 0, calMinY = 0, calMaxY = 0;
Preferences mprefs;

const char *magName() {
  switch (magType) {
    case MAG_QMC5883L: return "QMC5883L";
    case MAG_HMC5883L: return "HMC5883L";
    case MAG_QMC5883P: return "QMC5883P";
    default:           return "none";
  }
}

// Finds the chip (only the magnetometer addresses are ever used) and starts continuous measurement.
bool magInit() {
  magLastInitMs = millis();
  magType = MAG_NONE;
  magAddr = 0;
  if (probe(0x0D)) {                       // QMC5883L: reset, then 8 G range, 200 Hz, continuous
    magType = MAG_QMC5883L; magAddr = 0x0D;
    writeReg(magAddr, 0x0B, 0x01);
    writeReg(magAddr, 0x09, 0x1D);
  } else if (probe(0x1E)) {                // HMC5883L: 8 samples averaged, 15 Hz, 1.3 Ga, continuous
    magType = MAG_HMC5883L; magAddr = 0x1E;
    writeReg(magAddr, 0x00, 0x70);
    writeReg(magAddr, 0x01, 0x20);
    writeReg(magAddr, 0x02, 0x00);
  } else if (probe(0x2C)) {                // QMC5883P: 8 G range with set/reset on, 200 Hz, continuous
    magType = MAG_QMC5883P; magAddr = 0x2C;
    writeReg(magAddr, 0x0B, 0x08);
    writeReg(magAddr, 0x0A, 0xCF);
  }
  magOk = (magType != MAG_NONE);
  magFails = 0;
  magHeadingValid = false;
  return magOk;
}

// Returns 1 = new sample in x,y; 0 = nothing new yet; -1 = I2C error.
int magReadRaw(float &x, float &y) {
  uint8_t b[7];
  switch (magType) {
    case MAG_QMC5883L:
      if (!readBytes(magAddr, 0x00, b, 7)) return -1;      // X,Y,Z little-endian, then the status byte
      if (!(b[6] & 0x01)) return 0;                        // DRDY bit
      x = (int16_t)(b[0] | (b[1] << 8));
      y = (int16_t)(b[2] | (b[3] << 8));
      return 1;
    case MAG_HMC5883L: {
      if (!readBytes(magAddr, 0x03, b, 6)) return -1;      // order is X, Z, Y, big-endian
      int16_t rx = (int16_t)((b[0] << 8) | b[1]);
      int16_t ry = (int16_t)((b[4] << 8) | b[5]);
      if (rx == -4096 || ry == -4096) return 0;            // the chip's "overflow" marker
      x = rx; y = ry;
      return 1;
    }
    case MAG_QMC5883P: {
      uint8_t st;
      if (!readBytes(magAddr, 0x09, &st, 1)) return -1;
      if (!(st & 0x01)) return 0;
      if (!readBytes(magAddr, 0x01, b, 6)) return -1;      // X,Y,Z little-endian
      x = (int16_t)(b[0] | (b[1] << 8));
      y = (int16_t)(b[2] | (b[3] << 8));
      return 1;
    }
    default:
      return -1;
  }
}

float magComputeHeading(float x, float y) {
  float cx = (x - magCal.ox) * magCal.sx;
  float cy = (y - magCal.oy) * magCal.sy;
  float h = atan2f(cy, cx) * 180.0f / PI;
  if (MAG_REVERSE) h = -h;
  return wrap360(h + MAG_MOUNT_OFFSET_DEG + MAG_DECLINATION_DEG);
}

void loadMagCal() {
  if (mprefs.begin("magcal", true)) {
    if (mprefs.getBool("ok", false)) {
      magCal.ox = mprefs.getFloat("ox", 0);
      magCal.oy = mprefs.getFloat("oy", 0);
      magCal.sx = mprefs.getFloat("sx", 1);
      magCal.sy = mprefs.getFloat("sy", 1);
      magCal.valid = true;
    }
    mprefs.end();
  }
}

void saveMagCal() {
  mprefs.begin("magcal", false);
  mprefs.putFloat("ox", magCal.ox);
  mprefs.putFloat("oy", magCal.oy);
  mprefs.putFloat("sx", magCal.sx);
  mprefs.putFloat("sy", magCal.sy);
  mprefs.putBool("ok", true);
  mprefs.end();
}

void magCalStart() {
  if (!magOk) { Serial.println("No compass found - nothing to calibrate."); return; }
  magCalActive = true;
  magCalStartMs = millis();
  lastCalSec = -1;
  calMinX = calMinY = 1e9f;
  calMaxX = calMaxY = -1e9f;
  Serial.println("Compass calibration: hold the device LEVEL and turn it slowly through two full circles for 20 s.");
}

// Called every loop: shows the countdown, and at the end turns the recorded min/max into offsets.
void magCalTick() {
  if (!magCalActive) return;
  if (!magOk) {
    magCalActive = false; forceRedraw = true;
    Serial.println("Calibration aborted: compass lost.");
    return;
  }
  uint32_t el = millis() - magCalStartMs;
  if (el < MAG_CAL_MS) {
    int left = (int)((MAG_CAL_MS - el + 999) / 1000);
    if (left != lastCalSec) { lastCalSec = left; showCalMessage(left); }
    return;
  }
  magCalActive = false; lastCalSec = -1; forceRedraw = true;
  float rx = calMaxX - calMinX, ry = calMaxY - calMinY;
  if (rx < 40.0f || ry < 40.0f) {
    Serial.printf("Calibration failed: range X %.0f, Y %.0f is too small. Turn it through full circles, level.\n", rx, ry);
    setStatus("Cal failed");
    return;
  }
  magCal.ox = (calMaxX + calMinX) / 2.0f;
  magCal.oy = (calMaxY + calMinY) / 2.0f;
  float avg = (rx + ry) / 4.0f;            // average half-range
  magCal.sx = avg / (rx / 2.0f);
  magCal.sy = avg / (ry / 2.0f);
  magCal.valid = true;
  saveMagCal();
  Serial.printf("Calibration saved: offset %.0f, %.0f   scale %.3f, %.3f   (range X %.0f, Y %.0f)\n",
                magCal.ox, magCal.oy, magCal.sx, magCal.sy, rx, ry);
  setStatus("Cal saved");
}

void pollMag() {
  if (!USE_MAG) return;
  uint32_t now = millis();
  if (!magOk) {                            // missing or lost: look for it again every 2 s
    if (now - magLastInitMs >= 2000 && magInit()) {
      Serial.printf("Compass found: %s at 0x%02X\n", magName(), magAddr);
      setStatus("Compass ok");
    }
    return;
  }
  if (now - magLastReadMs < MAG_READ_MS) return;
  magLastReadMs = now;

  float x = 0, y = 0;
  int r = magReadRaw(x, y);
  if (r < 0) {
    if (++magFails >= MAG_FAIL_LIMIT) {
      magOk = false;
      magHeadingValid = false;
      magLastInitMs = now;
      Serial.println("Compass lost, retrying (GPS course is used meanwhile)");
      setStatus("Compass lost");
    }
    return;
  }
  magFails = 0;
  if (r == 0) return;

  magRawX = x; magRawY = y;
  if (magCalActive) {
    if (x < calMinX) calMinX = x;
    if (x > calMaxX) calMaxX = x;
    if (y < calMinY) calMinY = y;
    if (y > calMaxY) calMaxY = y;
  }
  float h = magComputeHeading(x, y);
  if (!magHeadingValid) { magHeadingSm = h; magHeadingValid = true; }
  else magHeadingSm = wrap360(magHeadingSm + 0.2f * wrap180(h - magHeadingSm));   // circular smoothing
}

void printMagStatus() {
  if (!USE_MAG) { Serial.println("  compass: disabled (USE_MAG is false)"); return; }
  if (!magOk) { Serial.println("  compass: NOT found / lost (looking for 0x0D, 0x1E, 0x2C)"); return; }
  Serial.printf("  compass: %s at 0x%02X   raw X %.0f Y %.0f   heading %.1f deg true\n",
                magName(), magAddr, magRawX, magRawY, magHeadingValid ? magHeadingSm : -1.0f);
  if (magCal.valid)
    Serial.printf("  calibration: offset %.0f, %.0f   scale %.3f, %.3f\n", magCal.ox, magCal.oy, magCal.sx, magCal.sy);
  else
    Serial.println("  calibration: NONE - send 'k' and turn the device flat for 20 s");
}

// ---------- Heading: compass when available, otherwise GPS course ----------
const float    HEADING_MIN_SPEED_MPS = 1.0f;     // GPS course is only trusted above this speed
const uint32_t HEADING_HOLD_MS       = 20000;    // keep the last heading this long after stopping

bool     forceNorthUp = false;
float    headingSm = 0;
bool     gHeadingValid = false;
bool     gHeadingFromMag = false;
uint32_t headingMs = 0;
float    gHeadingDeg = 0;      // direction the user is facing, degrees clockwise from true north
float    gBearingDeg = 0;      // bearing to target
float    gDistanceM = 0;       // distance to target

void updateHeading() {
  // 1) Compass: works standing still. 'n' (north-up) and the simulated position still override it.
  if (USE_MAG && magOk && magHeadingValid && !forceNorthUp && !simOn) {
    if (!gHeadingValid || !gHeadingFromMag) setStatus("Compass");
    headingSm = magHeadingSm;
    gHeadingValid = true;
    gHeadingFromMag = true;
    headingMs = millis();
    gHeadingDeg = headingSm;
    return;
  }
  gHeadingFromMag = false;

  // 2) Fallback: GPS course over ground while moving, held for 20 s after stopping, then north-up.
  bool ok = !forceNorthUp && !simOn && gps.course.isValid() && gps.speed.isValid() && gps.course.age() < 3000;
  if (ok && gps.speed.mps() >= HEADING_MIN_SPEED_MPS) {
    if (!gHeadingValid || gps.course.isUpdated()) {
      float c = (float)gps.course.deg();
      if (!gHeadingValid) { headingSm = c; setStatus("GPS hdg"); }
      else headingSm = wrap360(headingSm + 0.4f * wrap180(c - headingSm));
    }
    gHeadingValid = true;
    headingMs = millis();
  } else if (gHeadingValid && (forceNorthUp || simOn || millis() - headingMs > HEADING_HOLD_MS)) {
    gHeadingValid = false;
    setStatus("North-up");
  }
  gHeadingDeg = gHeadingValid ? headingSm : 0;
}

// ---------- I2C watchdog (OLED only) ----------
void i2cRecover() {
  Wire.end();
  pinMode(SCL_PIN, OUTPUT_OPEN_DRAIN);
  pinMode(SDA_PIN, INPUT_PULLUP);
  digitalWrite(SCL_PIN, HIGH);
  for (int i = 0; i < 9; i++) {                 // a slave stuck mid-byte releases SDA after up to 9 clocks
    digitalWrite(SCL_PIN, LOW);  delayMicroseconds(6);
    digitalWrite(SCL_PIN, HIGH); delayMicroseconds(6);
    if (digitalRead(SDA_PIN)) break;
  }
  pinMode(SDA_PIN, OUTPUT_OPEN_DRAIN);          // then a STOP condition
  digitalWrite(SDA_PIN, LOW);  delayMicroseconds(6);
  digitalWrite(SCL_PIN, HIGH); delayMicroseconds(6);
  digitalWrite(SDA_PIN, HIGH); delayMicroseconds(6);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
}

void i2cWatch() {
  static uint32_t last = 0, failSince = 0;
  static bool wasOk = true;
  if (!oledOk || millis() - last < 1000) return;
  last = millis();
  bool ok = probe(oledAddr);
  if (ok != wasOk) {
    Serial.printf("[%lu s] I2C: OLED %s (LoRa is %s)\n", (unsigned long)(millis() / 1000),
                  ok ? "answering again" : "STOPPED answering", loraTransmitting ? "transmitting right now" : "idle");
    wasOk = ok;
    if (!ok) failSince = millis();
  }
  if (!ok && millis() - failSince > 3000) {
    Serial.println("I2C: still no answer after 3 s - resetting the bus and the display");
    i2cRecover();
    failSince = millis();
    if (probe(oledAddr)) {
      display.begin(SSD1306_SWITCHCAPVCC, oledAddr, true, false);
      forceRedraw = true;
    }
  }
}

// ---------- Serial commands ----------
void printHelp() {
  Serial.println("t lat,lon : set target   g : target = here   o lat,lon : simulate position (o = off)");
  Serial.println("p : GPS/target/LoRa status   n : toggle forced north-up   h : this help");
  Serial.println("l : send my position over LoRa now. Own position is also sent every 30 s once there is a GPS fix.");
  Serial.println("k : calibrate compass (hold LEVEL, turn through full circles for 20 s)   m : compass info");
  Serial.println("A received 'lat,lon' packet also sets the target.");
}

void printGpsStatus() {
  double la, lo;
  uint32_t age;
  bool have = getOwnPosition(la, lo, age);
  Serial.printf("GPS: %lu chars, %d sats, hdop %.1f, fix %s%s\n",
                (unsigned long)gps.charsProcessed(),
                gps.satellites.isValid() ? (int)gps.satellites.value() : 0,
                gps.hdop.isValid() ? gps.hdop.hdop() : 0.0,
                have ? "yes" : "no", simOn ? " (SIMULATED)" : "");
  if (have) Serial.printf("  me     %.6f, %.6f  (%lu s old)\n", la, lo, (unsigned long)(age / 1000));
  if (targetSet) {
    if (targetFromTwin) Serial.printf("  target %.6f, %.6f (from %s, %lu s ago)\n", tgtLat, tgtLon, targetSrc, (unsigned long)((millis() - targetUpdatedMs) / 1000));
    else Serial.printf("  target %.6f, %.6f (set locally)\n", tgtLat, tgtLon);
  } else {
    Serial.println("  target not set (send: t 51.507351,-0.127758)");
  }
  Serial.printf("  LoRa: %s   tx %lu   rx %lu\n", loraOk ? "ready" : "NOT READY (check wiring/antenna)",
                (unsigned long)loraTxCount, (unsigned long)loraRxCount);
  if (loraHeard) Serial.printf("  last twin packet %lu s ago, RSSI %.0f dBm, SNR %.1f dB\n",
                (unsigned long)((millis() - loraLastRxMs) / 1000), loraRssi, loraSnr);
#if USE_BLE
  Serial.printf("  BLE: %s%s\n", bleConnected ? "phone connected" : "no phone", bleSubscribed ? ", notifications on" : "");
#endif
  Serial.printf("  heading: %s (%.0f deg)   OLED: %s\n", gHeadingValid ? (gHeadingFromMag ? "from compass" : "from GPS course") : "none, north-up", gHeadingDeg,
                oledOk ? "ok" : "not found");
  if (have && targetSet)
    Serial.printf("  distance %.1f m, bearing %.1f deg true\n", gDistanceM, gBearingDeg);
  printMagStatus();
}

void processLine(char *line) {
  while (*line == ' ') line++;
  if (!*line) return;

  const char *rest = line + 1;
  switch (line[0]) {
    case 'n': forceNorthUp = !forceNorthUp; Serial.println(forceNorthUp ? "north-up forced" : "heading from compass (or GPS when moving)"); break;
    case 'l': loraSendNow = true; Serial.println("LoRa: sending my position now..."); break;
    case 'h': printHelp(); break;
    case 'p': printGpsStatus(); break;
    case 'k': magCalStart(); break;
    case 'm': printMagStatus(); break;

    // GEMINI
    case 'r': dumpLogOverSerial(); break;
    case 'c': clearLogFile(); break;
    // GEMINI

    case 't': {
      double la, lo;
      if (sscanf(rest, " %lf , %lf", &la, &lo) == 2 && fabs(la) <= 90.0 && fabs(lo) <= 180.0) {
        setTarget(la, lo, true);
        Serial.printf("Target set and saved: %.6f, %.6f\n", la, lo);
      } else {
        Serial.println("Usage: t 51.507351,-0.127758");
      }
      break;
    }
    case 'g': {
      double la, lo;
      uint32_t age;
      if (getOwnPosition(la, lo, age)) {
        setTarget(la, lo, true);
        Serial.printf("Target = current position: %.6f, %.6f\n", la, lo);
      } else {
        Serial.println("No position yet - wait for a GPS fix (or use 'o').");
      }
      break;
    }
    case 'o': {
      double la, lo;
      if (sscanf(rest, " %lf , %lf", &la, &lo) == 2 && fabs(la) <= 90.0 && fabs(lo) <= 180.0) {
        simLat = la; simLon = lo; simOn = true;
        Serial.printf("Simulating own position: %.6f, %.6f  (send 'o' alone to switch off)\n", la, lo);
      } else {
        simOn = false;
        Serial.println("Simulation off.");
      }
      break;
    }
    default:
      Serial.println("Unknown command ('h' for help)");
      break;
  }
}

// Commands are read as whole lines. A line with no newline is processed after 0.4 s of silence,
// so the Serial Monitor's "No line ending" setting works too.
char lineBuf[160];
int lineLen = 0;
uint32_t lastCharMs = 0;

void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    lastCharMs = millis();
    if (c == '\r') continue;
    if (c == '\n') { lineBuf[lineLen] = 0; processLine(lineBuf); lineLen = 0; continue; }
    if (lineLen < (int)sizeof(lineBuf) - 1) lineBuf[lineLen++] = c;
  }
  if (lineLen > 0 && millis() - lastCharMs > 400) { lineBuf[lineLen] = 0; processLine(lineBuf); lineLen = 0; }
}

// GEMINI
// ---------- Flash Logging (LittleFS) ----------
bool fsOk = false;
const char* LOG_PATH = "/journey.csv";
const char* LOG_OLD_PATH = "/journey_old.csv";   // an old-format log is moved here at start-up
const uint32_t LOG_INTERVAL_MS = 10000;  // log every 10 seconds

// The one and only copy of the CSV header. Keep it in step with the printf in logJourneyPoint().
// twin_via = how the current target arrived: LoRa, BLE, BLE-old (last-known value replayed by the phone,
// may be old), manual (set locally / loaded from flash) or none.
const char* LOG_HEADER = "uptime_s,my_lat,my_lon,partner_lat,partner_lon,heading_deg,bearing_to_partner_deg,rssi,snr,twin_seq,twin_via";

void writeLogHeader() {
  File f = LittleFS.open(LOG_PATH, FILE_WRITE);
  if (f) {
    f.println(LOG_HEADER);
    f.close();
  }
}

void initLogger() {
  if (!LittleFS.begin(true)) {  // 'true' auto-formats the partition on first use
    Serial.println("LittleFS mount failed");
    return;
  }
  fsOk = true;

  // If a log from an older version exists (different header), keep it as a backup instead of mixing columns.
  if (LittleFS.exists(LOG_PATH)) {
    File f = LittleFS.open(LOG_PATH, FILE_READ);
    String first = f ? f.readStringUntil('\n') : String("");
    if (f) f.close();
    first.trim();
    if (first != LOG_HEADER) {
      LittleFS.remove(LOG_OLD_PATH);               // drop any earlier backup
      LittleFS.rename(LOG_PATH, LOG_OLD_PATH);
      Serial.printf("Old-format log moved to %s\n", LOG_OLD_PATH);
    }
  }
  if (!LittleFS.exists(LOG_PATH)) writeLogHeader();
  Serial.printf("LittleFS ready (%lu / %lu bytes used)\n",
                (unsigned long)LittleFS.usedBytes(),
                (unsigned long)LittleFS.totalBytes());
}

void logJourneyPoint() {
  if (!fsOk || simOn || !haveFix) return;
  if (millis() - myFixMs > FIX_STALE_MS) return;

  static uint32_t lastLog = 0;
  if (millis() - lastLog < LOG_INTERVAL_MS) return;
  lastLog = millis();

  double pLat = targetSet ? tgtLat : 0.0;
  double pLon = targetSet ? tgtLon : 0.0;
  float hdg   = gHeadingValid ? gHeadingDeg : -1.0f;
  float brng  = targetSet ? (float)TinyGPSPlus::courseTo(myLat, myLon, tgtLat, tgtLon) : -1.0f;
  float rssi  = loraHeard ? loraRssi : 0.0f;
  float snr   = loraHeard ? loraSnr  : 0.0f;
  // Link that delivered the current target. targetSrc is only set by applyTwinPosition(), and is
  // cleared by setTarget(), so a locally-set or flash-loaded target reads as "manual".
  const char *via = !targetSet ? "none" : ((targetFromTwin && targetSrc[0]) ? targetSrc : "manual");

  File f = LittleFS.open(LOG_PATH, FILE_APPEND);
  if (f) {
    f.printf("%lu,%.6f,%.6f,%.6f,%.6f,%.1f,%.1f,%.0f,%.1f,%ld,%s\n",
         (unsigned long)(millis() / 1000), myLat, myLon, pLat, pLon, hdg, brng, rssi, snr, lastTwinSeq, via);
    f.close();
  }
}

void dumpLogOverSerial() {
  if (!fsOk || !LittleFS.exists(LOG_PATH)) {
    Serial.println("No log file found.");
    return;
  }
  Serial.println("--- BEGIN CSV ---");
  File f = LittleFS.open(LOG_PATH, FILE_READ);
  while (f && f.available()) {
    Serial.write(f.read());
  }
  if (f) f.close();
  Serial.println("--- END CSV ---");
}

void clearLogFile() {
  if (!fsOk) return;
  LittleFS.remove(LOG_PATH);
  writeLogHeader();
  Serial.println("Log cleared.");
}
// GEMINI

// ---------- Setup ----------
void setup() {
  Serial.begin(115200);
  Serial.println("\n*** POINTER: GY-271 magnetometer + GPS (MPU6050 not used) ***");
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  delay(100);

  initOled();
  delay(200);

  gpsSerial.setRxBufferSize(1024);
  gpsSerial.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  delay(200);

  Serial.println("I2C scan (sensors listed here are still wired in; only the OLED, 0x3C/0x3D, is used):");
  for (uint8_t a = 1; a < 127; a++)
    if (probe(a)) Serial.printf("  found 0x%02X\n", a);
  if (oledOk) Serial.printf("SSD1306 OLED detected at 0x%02X\n", oledAddr);

  if (USE_MAG) {
    loadMagCal();
    if (magInit()) {
      Serial.printf("Compass: %s at 0x%02X\n", magName(), magAddr);
      if (!magCal.valid) {
        Serial.println("Compass is NOT calibrated yet: send 'k', then hold the device level and turn it through full circles.");
        setStatus("Cal: send k");
      }
    } else {
      Serial.println("No GY-271 found at 0x0D / 0x1E / 0x2C - heading will come from GPS course. (Retrying every 2 s.)");
    }
  }

  loadTarget();
  if (targetSet) Serial.printf("Target: %.6f, %.6f\n", tgtLat, tgtLon);
  else Serial.println("No target set. Send: t 51.507351,-0.127758   (or 'h' for all commands)");

  // GEMINI
  initLogger();
  // GEMINI

  delay(300);
  initLora();
  if (!loraOk) setStatus("LoRa FAIL");
  else Serial.println("LoRa is listening. Own position is broadcast automatically.");
#if USE_BLE
  initBle();
  Serial.printf("BLE advertising as %s\n", BLE_NAME);
#endif

  showMessage("Pointer", magOk ? "Compass" : "GPS only");
  delay(3000);
}

// ---------- Main loop ----------
void loop() {
  handleSerial();
  pollGps();
  handleLora();
  sendOwnPosition();   // broadcast my position (needs a fresh GPS fix, or send 'l')
#if USE_BLE
  handleBleWrite();
  bleSendOwnPosition();
#endif
  pollMag();
  magCalTick();
  updateHeading();

  // GEMINI
  logJourneyPoint();
  // GEMINI

  i2cWatch();

  static uint32_t lastDraw = 0;
  if (!magCalActive && millis() - lastDraw >= DRAW_INTERVAL_MS) {   // the calibration countdown owns the screen
    lastDraw = millis();

    double la, lo;
    uint32_t age = 0;
    bool haveOwn = getOwnPosition(la, lo, age);
    ScreenMode mode = SM_NONE;
    float needleAngle = 0;
    float northAngle = wrap180(-gHeadingDeg);   // where true north is on the dial
    char distText[12] = "";
    if (haveOwn && targetSet) {
      float dist = (float)TinyGPSPlus::distanceBetween(la, lo, tgtLat, tgtLon);
      float bearing = (float)TinyGPSPlus::courseTo(la, lo, tgtLat, tgtLon);
      gDistanceM = dist;
      gBearingDeg = bearing;
      fmtDist(distText, sizeof(distText), dist);
      if (dist < NEAR_M) {
        mode = SM_NEAR;
      } else {
        mode = SM_ARROW;
        needleAngle = wrap180(bearing - gHeadingDeg);
      }
    }
    ScreenText cur;
    buildScreenText(cur, haveOwn, age, distText);

    bool gfxChanged = forceRedraw || mode != drawnMode ||
                      (mode == SM_ARROW && fabsf(wrap180(needleAngle - drawnNeedle)) >= REDRAW_DEG) ||
                      fabsf(wrap180(northAngle - drawnNorth)) >= REDRAW_DEG;
    bool textChanged = forceRedraw || memcmp(&cur, &drawnText, sizeof(cur)) != 0;

    if (gfxChanged || textChanged) {
      renderScreen(mode, needleAngle, northAngle, cur);
      drawnMode = mode;
      drawnNeedle = needleAngle;
      drawnNorth = northAngle;
      drawnText = cur;
      forceRedraw = false;
    }
  }
  delay(10);
}
