/*
  udp_osc_test.ino -- Rainbow Forest v2: mock column that sends OSC over UDP

  A bare ESP32 (no sensors needed) that pretends to be ONE column and sends the message
  defined in OSC_PROTOCOL.md:   /rf/col <column> <row0> ... <row6>

  The ESP32 is its own WiFi access point, so no router is needed:
    1. Upload this sketch.
    2. On the computer, join the WiFi network  "rainbow-forest-test"  (password below).
       The computer will say "no internet"; that is fine.
    3. In Pd:  [netreceive -u -b 8000] -> [oscparse] -> [list trim] -> [route rf] -> [route col]
       (see OSC_PROTOCOL.md), or in Max:  [udpreceive 8000] -> [route /rf/col]

  What it sends:
    - A fixed column state, re-sent every REFRESH_MS (3 s).
    - In random mode, one cell (TOGGLE_ROW) changes to a random color every CHANGE_MS and is
      sent immediately, so you can see updates arrive between refreshes.

  Serial monitor (115200 baud, "Newline"):
    m          toggle random mode on/off (default: off = fixed state only)
    <row> <c>  set a cell, e.g. "3 5" puts blue on row 3 (colors 0-5); sent immediately
    p          send now
    ?          help

  Arduino IDE: Board "ESP32 Dev Module". No extra libraries (WiFi and WiFiUdp ship with the core).

  Notes:
    - An ESP32 access point only serves a few devices (4 by default). That is enough for one
      mock column plus a computer; it is a test rig, not the museum network.
    - Packets go to the broadcast address of the access point's subnet, so the computer's
      address does not need to be known.
*/

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>

// ------------------------------------------------------------------ settings
static const char *AP_SSID     = "rainbow-forest-test";
static const char *AP_PASSWORD = "rainbowforest";      // 8 characters or more
static const uint16_t OSC_PORT = 8000;

#define COLUMN_NUMBER  0
#define NUM_ROWS       7
#define REFRESH_MS     3000    // full state re-sent this often
#define CHANGE_MS      2000    // random mode: how often the toggling cell changes
#define TOGGLE_ROW     0       // random mode: which row changes
#define MAX_COLOR      5       // 0 empty, 1 red, 2 yellow, 3 green, 4 cyan, 5 blue

// Starting state: C empty, D red, E empty, F green, G empty, A cyan, B blue
static uint8_t g_state[NUM_ROWS] = {0, 1, 0, 3, 0, 4, 5};

// ------------------------------------------------------------------ state
static WiFiUDP  g_udp;
static IPAddress g_dest(192, 168, 4, 255);
static bool     g_random = false;
static uint32_t g_lastRefresh = 0;
static uint32_t g_lastChange  = 0;
static uint32_t g_sent = 0;

// ------------------------------------------------------------------ OSC encoding
// OSC strings are null-terminated and padded with nulls to a multiple of 4 bytes.
static size_t oscPutString(uint8_t *buf, size_t pos, const char *s) {
  size_t n = strlen(s) + 1;
  memcpy(buf + pos, s, n);
  pos += n;
  while (pos % 4) buf[pos++] = 0;
  return pos;
}

// int32, big-endian
static size_t oscPutInt(uint8_t *buf, size_t pos, int32_t v) {
  buf[pos++] = (uint8_t)(v >> 24);
  buf[pos++] = (uint8_t)(v >> 16);
  buf[pos++] = (uint8_t)(v >> 8);
  buf[pos++] = (uint8_t)v;
  return pos;
}

// Builds "/rf/col <column> <row0>..<row6>" and sends it as one UDP packet.
static void sendColumn(const char *why) {
  uint8_t buf[96];
  size_t pos = 0;
  pos = oscPutString(buf, pos, "/rf/col");
  pos = oscPutString(buf, pos, ",iiiiiiii");          // 8 int32 arguments
  pos = oscPutInt(buf, pos, COLUMN_NUMBER);
  for (uint8_t r = 0; r < NUM_ROWS; r++) pos = oscPutInt(buf, pos, g_state[r]);

  g_udp.beginPacket(g_dest, OSC_PORT);
  g_udp.write(buf, pos);
  bool ok = g_udp.endPacket();
  g_sent++;
  g_lastRefresh = millis();                           // any send counts as a refresh

  Serial.printf("[%lu] %-7s /rf/col %d", (unsigned long)(millis() / 1000), why, COLUMN_NUMBER);
  for (uint8_t r = 0; r < NUM_ROWS; r++) Serial.printf(" %u", g_state[r]);
  Serial.printf("   (%u bytes, %s, clients %d)\n", (unsigned)pos, ok ? "sent" : "SEND FAILED", WiFi.softAPgetStationNum());
}

// ------------------------------------------------------------------ serial commands
static void printHelp() {
  Serial.println(
    "commands (end with Enter):\n"
    "  m          toggle random mode (one cell changes color every few seconds)\n"
    "  <row> <c>  set a cell, row 0-6 and color 0-5, e.g. '3 5'\n"
    "  p          send now\n"
    "  ?          this help");
}

static void handleLine(const char *line) {
  if (line[0] == 'm') {
    g_random = !g_random;
    Serial.printf("random mode %s\n", g_random ? "on" : "off");
    return;
  }
  if (line[0] == 'p') { sendColumn("manual"); return; }
  if (line[0] == '?') { printHelp(); return; }

  int row = -1, col = -1;
  if (sscanf(line, "%d %d", &row, &col) == 2 && row >= 0 && row < NUM_ROWS && col >= 0 && col <= MAX_COLOR) {
    g_state[row] = (uint8_t)col;
    sendColumn("change");
    return;
  }
  Serial.println("unknown command, '?' for help");
}

static void pollSerial() {
  static char line[24];
  static uint8_t len = 0;
  while (Serial.available()) {
    int ch = Serial.read();
    if (ch < 0 || ch == '\r') continue;
    if (ch == '\n') {
      line[len] = 0;
      if (len) handleLine(line);
      len = 0;
    } else if (len < sizeof(line) - 1) {
      line[len++] = (char)ch;
    }
  }
}

// ------------------------------------------------------------------ Arduino entry points
void setup() {
  Serial.begin(115200);
  delay(800);

  WiFi.mode(WIFI_AP);
  bool ok = WiFi.softAP(AP_SSID, AP_PASSWORD);
  delay(300);
  Serial.printf("\nRainbow Forest v2 -- UDP/OSC mock column %d\n", COLUMN_NUMBER);
  Serial.printf("access point '%s' (password '%s') %s, ESP32 at %s\n",
                AP_SSID, AP_PASSWORD, ok ? "started" : "FAILED TO START", WiFi.softAPIP().toString().c_str());
  Serial.printf("sending to %s:%u every %d ms (and on change)\n", g_dest.toString().c_str(), OSC_PORT, REFRESH_MS);
  randomSeed(esp_random());

  g_udp.begin(OSC_PORT + 1);       // local port; we only send
  printHelp();
  sendColumn("startup");
  g_lastChange = millis();
}

void loop() {
  pollSerial();

  uint32_t now = millis();

  if (g_random && now - g_lastChange >= CHANGE_MS) {
    g_lastChange = now;
    uint8_t c;
    do { c = (uint8_t)random(0, MAX_COLOR + 1); } while (c == g_state[TOGGLE_ROW]);
    g_state[TOGGLE_ROW] = c;
    sendColumn("change");
  }

  if (now - g_lastRefresh >= REFRESH_MS) {
    sendColumn("refresh");
  }
}
