/*
  isl_column_test.ino -- Rainbow Forest, original-hardware column bring-up + color capture

  Hardware under test: original column (ESP32 Wrover, 7x ISL29125 powered one at a time
  through a WS2811 chain on GPIO 18). Each read lights that sensor's own white LED for
  about half a second, so the LED "flash" happens automatically.

  Same commands and output layout as tcs_column_test (the new hardware), so captures
  from both can be compared directly:
    s  scan / test each sensor      r  read all once      c  continuous
    k <label> [row]  capture       p  summary            x  clear        n <1-50>  reads per k
  The new-hardware-only commands (f, l, g, t) print "not supported" here.

  Arduino IDE setup:
    Board:    ESP32 Wrover Kit (all versions)
    Core:     ESP32 core 3.3.2 (not 3.10.x)
    Library:  FastLED 3.9.20
    rf_capture.h must sit next to this file (it is shared with tcs_column_test).

  Notes carried over from the working setup:
    - I2C is Wire.begin(23, 22).
    - FastLED addLeds() must come before sensors.begin().
    - A red value of 65535 means no sensor on that row.
*/

#include <Wire.h>
#include <FastLED.h>
#include "src/components/sensor/sensor.h"
#include "rf_capture.h"

#define COLUMN_LEN 7
#define DATA_PIN 18

SensorString sensors(COLUMN_LEN, DATA_PIN, &Wire);

static bool     g_present[COLUMN_LEN];   // set by the last scan; all true until then
static bool     g_continuous = false;
static uint32_t g_lastRead = 0;

// ------------------------------------------------------------------ hooks used by rf_capture.h
const char *hwName() { return "isl"; }
uint8_t hwDefaultReads() { return 1; }   // each read already takes ~0.5 s per sensor

bool hwRowPresent(uint8_t row) { return row < COLUMN_LEN && g_present[row]; }

// 16-bit counts: treat anything within a whisker of full scale as saturated.
bool hwSaturated(const RfSample &s) {
  return s.r >= 65000 || s.g >= 65000 || s.b >= 65000;
}

// Average of nReads from one sensor. Each node->read() lights the LED, waits ~500 ms, reads,
// and turns the sensor off again.
bool hwReadRow(uint8_t row, RfSample &out, uint8_t nReads) {
  out.ok = false;
  if (row >= COLUMN_LEN) return false;
  SensorNode *node = sensors[row];
  if (!node) return false;

  uint32_t r = 0, g = 0, b = 0;
  uint8_t got = 0;
  for (uint8_t i = 0; i < nReads; i++) {
    node->read();
    unsigned int rr = node->getRed();
    if (rr == 65535) return false;               // no sensor on this row
    r += rr; g += node->getGreen(); b += node->getBlue();
    got++;
  }
  if (!got) return false;
  out.c = 0;
  out.hasC = false;
  out.r = (r + got / 2) / got;
  out.g = (g + got / 2) / got;
  out.b = (b + got / 2) / got;
  out.ok = true;
  return true;
}

// ------------------------------------------------------------------ actions
static void scanSensors() {
  Serial.println("--- scan (reads each sensor once, ~0.5 s each) ---");
  for (uint8_t row = 0; row < COLUMN_LEN; row++) g_present[row] = true;   // let hwReadRow try every row
  for (uint8_t row = 0; row < COLUMN_LEN; row++) {
    RfSample s;
    if (hwReadRow(row, s, 1)) {
      g_present[row] = true;
      Serial.printf("row %u: sensor OK (R %lu G %lu B %lu)\n", row, (unsigned long)s.r, (unsigned long)s.g, (unsigned long)s.b);
    } else {
      g_present[row] = false;
      Serial.printf("row %u: no sensor (red = 65535)\n", row);
    }
  }
}

static void readAll() {
  uint32_t t0 = millis();
  RfSample s[COLUMN_LEN];
  for (uint8_t row = 0; row < COLUMN_LEN; row++) {
    s[row].ok = false;
    if (g_present[row]) hwReadRow(row, s[row], 1);
  }
  uint32_t dt = millis() - t0;

  Serial.printf("--- read all (%lu ms for %d sensors) ---\n", (unsigned long)dt, COLUMN_LEN);
  for (uint8_t row = 0; row < COLUMN_LEN; row++) {
    if (!s[row].ok) {
      Serial.printf("row %u | %s\n", row, g_present[row] ? "NO SENSOR / READ FAILED" : "absent");
      continue;
    }
    rfPrintSample(row, s[row], hwSaturated(s[row]) ? " | SATURATED" : "");
  }
}

static void printHelp() {
  Serial.print(
    "commands (end with Enter):\n"
    "  s            scan: read each sensor once and report which answer\n"
    "  r            read all 7 once\n"
    "  c            toggle continuous read\n"
    "  f, l, g, t   not supported on this hardware (each sensor's LED flashes by itself while it is read)\n");
  Serial.print(RF_HELP_CAPTURE);
  Serial.println("  ?            this help");
}

static void handleLine(const char *line) {
  if (rfHandleCommon(line)) return;
  switch (line[0]) {
    case 's': scanSensors(); break;
    case 'r': readAll(); break;
    case 'c':
      g_continuous = !g_continuous;
      Serial.printf("continuous %s\n", g_continuous ? "on" : "off");
      break;
    case 'f': case 'l': case 'g': case 't':
      Serial.println("not supported on this hardware");
      break;
    case '?': printHelp(); break;
    default:  Serial.println("unknown command, '?' for help"); break;
  }
}

// ------------------------------------------------------------------ Arduino entry points
void setup() {
  Serial.begin(115200);
  delay(1000);
  Wire.begin(23, 22);
  FastLED.addLeds<WS2811, DATA_PIN, RGB>(sensors.getControl(), sensors.getNumControlElements());
  SensorStatus_e ret = sensors.begin();
  Serial.printf("\nRainbow Forest -- original column bring-up (ISL29125); sensors.begin() returned: %d\n", ret);

  scanSensors();
  printHelp();
}

void loop() {
  rfPollSerial(handleLine);

  if (g_continuous && millis() - g_lastRead >= 1000) {
    readAll();
    g_lastRead = millis();
  }
}
