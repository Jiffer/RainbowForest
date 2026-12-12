/*
  tcs_column_test.ino -- Rainbow Forest v2, single-column bring-up + color capture

  Hardware under test:
    ESP32-DevKitC (classic ESP32-WROOM-32 / WROOM-32E)
    -> DFRobot DFR0576 I2C mux (TCA9548A, address 0x70)
       -> 7x DFRobot SEN0212 (TCS34725, address 0x29), one per mux port 0..6
    7 individual LED-enable lines, one GPIO per sensor.

  What this does: proves the wiring, and captures colors so the ranges for each
  note color can be worked out. No WiFi, no OSC, no classification yet.
  Open the serial monitor at 115200 baud, line ending "Newline", and type "?".

  The old-hardware twin is isl_column_test: same commands (s r c k p x n ?) and the
  same output layout, so captures from both can be compared directly.

  Arduino IDE setup:
    Board:           ESP32 Dev Module   (arduino-esp32 core 3.x)
    No extra libraries needed: Wire only. The TCS34725 is driven directly
    through its registers so the sensor stays behind a few small functions
    (tcsInit / tcsReadRaw) and can be swapped if the chip is discontinued.
    rf_capture.h must sit next to this file (it is shared with isl_column_test).

  Row r (note C..B) lives on mux port r. Port 7 is unused.

  LED behavior: like the old columns, each sensor's LED is lit only while that sensor
  is being read ("flash mode", default). Use 'f 0' to leave every LED on instead
  (needed if the LED wires are not connected yet: flashing then just wastes ~100 ms
  per sensor).
*/

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include "rf_capture.h"

// ------------------------------------------------------------------ pins
// Classic ESP32-DevKitC (ESP32-WROOM-32).
// Avoided on purpose: 6-11 (flash), 34-39 (input only), 0/2/5/12/15 (strapping), 1/3 (USB serial).
#define PIN_SDA        21
#define PIN_SCL        22
#define PIN_MUX_RESET  23     // TCA9548A /RESET, active low. Set to -1 if not wired.

// One GPIO per sensor LED-enable line, row 0..6. Use -1 for a row with no LED wire.
static const int8_t LED_PINS[7] = {13, 14, 25, 26, 27, 32, 33};

// ------------------------------------------------------------------ constants
#define NUM_ROWS       7
#define MUX_ADDR       0x70
#define TCS_ADDR       0x29
#define I2C_HZ         100000UL   // star-wired cables: stay at 100 kHz, not 400

#define TCS_CMD        0x80
#define TCS_CMD_AUTO   0x20       // auto-increment on multi-byte reads
#define REG_ENABLE     0x00
#define REG_ATIME      0x01
#define REG_CONTROL    0x0F
#define REG_ID         0x12
#define REG_CDATAL     0x14       // C, R, G, B as little-endian 16-bit, in that order
#define ENABLE_PON     0x01
#define ENABLE_AEN     0x02
#define ID_TCS34725    0x44
#define ID_TCS34727    0x4D

// ------------------------------------------------------------------ state
static uint8_t g_atime = 0xEB;    // 21 cycles * 2.4 ms = ~50 ms integration
static uint8_t g_gain  = 0x00;    // 0=1x 1=4x 2=16x 3=60x
static bool    g_present[8];
static uint8_t g_chipId[8];
static bool    g_ledOn[NUM_ROWS];
static bool    g_flash = true;    // LED lit only while its sensor is read
static bool    g_continuous = false;
static uint32_t g_lastRead  = 0;

// ------------------------------------------------------------------ mux
// ch 0..7 selects one port; ch < 0 disconnects all ports.
static bool muxSelect(int8_t ch) {
  Wire.beginTransmission(MUX_ADDR);
  Wire.write(ch < 0 ? (uint8_t)0x00 : (uint8_t)(1u << ch));
  return Wire.endTransmission() == 0;
}

static void muxReset() {
  if (PIN_MUX_RESET < 0) return;
  pinMode(PIN_MUX_RESET, OUTPUT);
  digitalWrite(PIN_MUX_RESET, LOW);
  delay(2);
  digitalWrite(PIN_MUX_RESET, HIGH);
  delay(2);
}

// ------------------------------------------------------------------ TCS34725
static bool tcsWrite8(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(TCS_ADDR);
  Wire.write((uint8_t)(TCS_CMD | reg));
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool tcsRead(uint8_t reg, uint8_t *buf, uint8_t n) {
  uint8_t cmd = TCS_CMD | (n > 1 ? TCS_CMD_AUTO : 0) | reg;
  Wire.beginTransmission(TCS_ADDR);
  Wire.write(cmd);
  if (Wire.endTransmission() != 0) return false;
  if (Wire.requestFrom((uint8_t)TCS_ADDR, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

// Mux port must already be selected.
static bool tcsInit() {
  uint8_t id = 0;
  if (!tcsRead(REG_ID, &id, 1)) return false;
  if (id != ID_TCS34725 && id != ID_TCS34727) return false;
  if (!tcsWrite8(REG_ATIME, g_atime)) return false;
  if (!tcsWrite8(REG_CONTROL, g_gain)) return false;
  if (!tcsWrite8(REG_ENABLE, ENABLE_PON)) return false;
  delay(3);                                          // oscillator start-up
  return tcsWrite8(REG_ENABLE, ENABLE_PON | ENABLE_AEN);
}

// Mux port must already be selected. The sensor free-runs after tcsInit(),
// so this returns the most recently completed integration.
static bool tcsReadRaw(RfSample &s) {
  uint8_t b[8];
  s.ok = tcsRead(REG_CDATAL, b, 8);
  if (!s.ok) return false;
  s.c = (uint16_t)(b[0] | (b[1] << 8));
  s.r = (uint16_t)(b[2] | (b[3] << 8));
  s.g = (uint16_t)(b[4] | (b[5] << 8));
  s.b = (uint16_t)(b[6] | (b[7] << 8));
  s.hasC = true;
  return true;
}

static float integrationMs() { return (256 - g_atime) * 2.4f; }

static uint32_t maxCount() {
  uint32_t m = (uint32_t)(256 - g_atime) * 1024UL;
  return m > 65535UL ? 65535UL : m;
}

static const char *gainName() {
  switch (g_gain & 0x03) {
    case 0: return "1x";
    case 1: return "4x";
    case 2: return "16x";
    default: return "60x";
  }
}

// ------------------------------------------------------------------ LEDs
// SEN0212 LED pad is active-high and ON when left unconnected, so:
//   on  -> release the pin (INPUT, floating)
//   off -> drive it LOW
// Never drives the pad high, so nothing here can fight the board's own pull-up.
static void ledSet(uint8_t row, bool on) {
  if (row >= NUM_ROWS || LED_PINS[row] < 0) return;
  if (on) {
    pinMode(LED_PINS[row], INPUT);
  } else {
    pinMode(LED_PINS[row], OUTPUT);
    digitalWrite(LED_PINS[row], LOW);
  }
  g_ledOn[row] = on;
}

// Resting state: dark in flash mode, lit otherwise.
static void ledsIdle() {
  for (uint8_t i = 0; i < NUM_ROWS; i++) ledSet(i, !g_flash);
}

// ------------------------------------------------------------------ hooks used by rf_capture.h
const char *hwName() { return "tcs"; }
uint8_t hwDefaultReads() { return 5; }

bool hwRowPresent(uint8_t row) { return row < NUM_ROWS && g_present[row]; }

bool hwSaturated(const RfSample &s) { return s.c >= maxCount() - 8; }

// Average of nReads from one sensor. In flash mode the LED is lit for the whole burst, after
// waiting two full integrations so the first result is not a mix of dark and lit.
bool hwReadRow(uint8_t row, RfSample &out, uint8_t nReads) {
  out.ok = false;
  if (!hwRowPresent(row) || !muxSelect(row)) return false;
  if (g_flash) {
    ledSet(row, true);
    delay((uint32_t)(integrationMs() * 2.0f) + 5);
  }
  uint32_t c = 0, r = 0, g = 0, b = 0;
  uint8_t got = 0;
  for (uint8_t i = 0; i < nReads; i++) {
    if (i) delay((uint32_t)integrationMs() + 2);      // wait for a fresh integration
    RfSample s;
    if (tcsReadRaw(s)) { c += s.c; r += s.r; g += s.g; b += s.b; got++; }
  }
  if (g_flash) ledSet(row, false);
  muxSelect(-1);
  if (!got) return false;
  out.c = (c + got / 2) / got;
  out.r = (r + got / 2) / got;
  out.g = (g + got / 2) / got;
  out.b = (b + got / 2) / got;
  out.hasC = true;
  out.ok = true;
  return true;
}

// ------------------------------------------------------------------ actions
static void scanBus() {
  Serial.println("--- scan ---");
  muxSelect(-1);

  bool muxFound = false;
  for (uint8_t a = 0x70; a <= 0x77; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf("mux acknowledged at 0x%02X%s\n", a, a == MUX_ADDR ? "" : "  <-- expected 0x70, check the address switches");
      if (a == MUX_ADDR) muxFound = true;
    }
  }
  if (!muxFound) {
    Serial.printf("NO MUX at 0x70. Check SDA/SCL (GPIO %d/%d), mux power, and that RESET is not held low.\n", PIN_SDA, PIN_SCL);
  }

  for (int8_t ch = 0; ch < 8; ch++) {
    g_present[ch] = false;
    g_chipId[ch] = 0;
    if (!muxFound || !muxSelect(ch)) { Serial.printf("port %d: mux select failed\n", ch); continue; }
    uint8_t id = 0;
    bool got = tcsRead(REG_ID, &id, 1);
    g_chipId[ch] = id;
    if (got && (id == ID_TCS34725 || id == ID_TCS34727)) {
      g_present[ch] = true;
      Serial.printf("port %d: TCS3472x  ID=0x%02X  OK\n", ch, id);
    } else if (got) {
      Serial.printf("port %d: device answered at 0x29 but ID=0x%02X is not a TCS3472x\n", ch, id);
    } else {
      Serial.printf("port %d: nothing at 0x29%s\n", ch, ch < NUM_ROWS ? "" : "  (unused)");
    }
  }
  muxSelect(-1);
}

static void initAll() {
  int n = 0;
  for (int8_t ch = 0; ch < 8; ch++) {
    if (!g_present[ch]) continue;
    if (muxSelect(ch) && tcsInit()) n++;
    else { g_present[ch] = false; Serial.printf("port %d: init failed\n", ch); }
  }
  muxSelect(-1);
  delay((uint32_t)(integrationMs() * 1.5f) + 5);   // let the first integration finish
  Serial.printf("%d sensor(s) running: gain %s, integration %.1f ms (counts saturate at %lu)\n",
                n, gainName(), integrationMs(), (unsigned long)maxCount());
}

static void applySettings() {
  for (int8_t ch = 0; ch < 8; ch++) {
    if (!g_present[ch]) continue;
    if (muxSelect(ch)) { tcsWrite8(REG_ATIME, g_atime); tcsWrite8(REG_CONTROL, g_gain); }
  }
  muxSelect(-1);
  delay((uint32_t)(integrationMs() * 2.0f) + 5);   // old integration must flush
  Serial.printf("gain %s, integration %.1f ms (counts saturate at %lu)\n",
                gainName(), integrationMs(), (unsigned long)maxCount());
}

static void readAll() {
  uint32_t t0 = millis();
  RfSample s[NUM_ROWS];
  for (uint8_t row = 0; row < NUM_ROWS; row++) {
    s[row].ok = false;
    if (g_present[row]) hwReadRow(row, s[row], 1);
  }
  uint32_t dt = millis() - t0;

  Serial.printf("--- read all (%lu ms for %d ports, LED %s) ---\n", (unsigned long)dt, NUM_ROWS, g_flash ? "flash" : "manual");
  for (uint8_t row = 0; row < NUM_ROWS; row++) {
    if (!s[row].ok) {
      Serial.printf("row %u | %s\n", row, g_present[row] ? "READ FAILED" : "absent");
      continue;
    }
    char tail[40];
    snprintf(tail, sizeof(tail), "%s%s",
             g_flash ? "" : (g_ledOn[row] ? " | LED on" : " | LED off"),
             hwSaturated(s[row]) ? " | SATURATED" : "");
    rfPrintSample(row, s[row], tail);
  }
}

static void printHelp() {
  Serial.print(
    "commands (end with Enter):\n"
    "  s            scan mux + sensors\n"
    "  r            read all 7 once\n"
    "  c            toggle continuous read\n"
    "  f <0|1>      LED mode: 1 = flash each LED only while its sensor is read (default),\n"
    "               0 = leave LEDs as they are (all on unless set with 'l')\n"
    "  l <n|a> <0|1>  LED row n (0-6) or all, 0=off 1=on (switches to manual LED mode)\n"
    "  g <0-3>      gain 1x / 4x / 16x / 60x\n"
    "  t <ms>       integration time, 2.4 - 614 ms\n");
  Serial.print(RF_HELP_CAPTURE);
  Serial.println("  ?            this help");
}

static void handleLine(const char *line) {
  if (rfHandleCommon(line)) return;
  switch (line[0]) {
    case 's': scanBus(); initAll(); break;
    case 'r': readAll(); break;
    case 'c':
      g_continuous = !g_continuous;
      Serial.printf("continuous %s\n", g_continuous ? "on" : "off");
      break;
    case 'f': {
      int v = -1;
      if (sscanf(line + 1, " %d", &v) != 1 || (v != 0 && v != 1)) { Serial.println("usage: f <0|1>"); break; }
      g_flash = (v == 1);
      if (g_flash) ledsIdle();
      else for (uint8_t i = 0; i < NUM_ROWS; i++) ledSet(i, true);
      Serial.printf("LED mode: %s\n", g_flash ? "flash while reading" : "manual (all on)");
      break;
    }
    case 'l': {
      char which = 0; int v = 0;
      if (sscanf(line + 1, " %c %d", &which, &v) != 2 || (v != 0 && v != 1)) { Serial.println("usage: l <0-6|a> <0|1>"); break; }
      g_flash = false;
      if (which == 'a') { for (uint8_t i = 0; i < NUM_ROWS; i++) ledSet(i, v == 1); }
      else if (which >= '0' && which <= '6') ledSet(which - '0', v == 1);
      else { Serial.println("row must be 0-6 or a"); break; }
      Serial.println("ok (LED mode is now manual; 'f 1' returns to flashing)");
      break;
    }
    case 'g': {
      int v = -1;
      if (sscanf(line + 1, " %d", &v) != 1 || v < 0 || v > 3) { Serial.println("usage: g <0-3>"); break; }
      g_gain = (uint8_t)v;
      applySettings();
      break;
    }
    case 't': {
      float ms = 0;
      if (sscanf(line + 1, " %f", &ms) != 1 || ms < 2.4f || ms > 614.4f) { Serial.println("usage: t <2.4-614 ms>"); break; }
      int cycles = (int)(ms / 2.4f + 0.5f);
      if (cycles < 1) cycles = 1;
      if (cycles > 256) cycles = 256;
      g_atime = (uint8_t)(256 - cycles);
      applySettings();
      break;
    }
    case '?': printHelp(); break;
    default:  Serial.println("unknown command, '?' for help"); break;
  }
}

// ------------------------------------------------------------------ Arduino entry points
void setup() {
  Serial.begin(115200);
  delay(800);   // let the USB-serial bridge settle so the banner is not lost

  ledsIdle();

  muxReset();
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(I2C_HZ);
  Wire.setTimeOut(50);   // ms; a dead port must not stall the loop

  Serial.println("\nRainbow Forest v2 -- column bring-up (TCS34725)");
  scanBus();
  initAll();
  printHelp();
}

void loop() {
  rfPollSerial(handleLine);

  // In flash mode a full read already takes ~1 s, so this runs back to back.
  if (g_continuous && millis() - g_lastRead >= 250) {
    readAll();
    g_lastRead = millis();
  }
}
