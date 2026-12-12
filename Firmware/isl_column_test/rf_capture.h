/*
  rf_capture.h -- Rainbow Forest v2: shared bring-up / color-capture code

  This file is IDENTICAL in Firmware/tcs_column_test/ and Firmware/isl_column_test/
  (an Arduino sketch can only include files from its own folder). If you change one,
  copy it to the other.

  It handles everything that does not depend on the sensor chip:
    - reading serial commands
    - turning a raw R/G/B reading into hardware-neutral numbers
        rn  = R / (R+G+B)     red share
        gn  = G / (R+G+B)     green share   (blue share bn = 1 - rn - gn)
        sum = R+G+B           brightness in raw counts
    - the capture commands k / p / x / n, and the statistics behind them

  Each sketch supplies the five hw* functions declared below.
*/
#ifndef RF_CAPTURE_H
#define RF_CAPTURE_H

#include <Arduino.h>
#include <math.h>
#include <string.h>

#define RF_ROWS        7
#define RF_MAX_LABELS  8
#define RF_LABEL_LEN   12

// One (possibly averaged) measurement of one sensor, in that chip's raw counts.
struct RfSample {
  uint32_t c, r, g, b;
  bool ok;
  bool hasC;     // true when the chip has a clear channel (TCS34725)
};

// ---- supplied by each sketch -------------------------------------------------
bool        hwRowPresent(uint8_t row);                                // sensor found on this row?
bool        hwReadRow(uint8_t row, RfSample &out, uint8_t nReads);    // average of nReads, flashing the LED if that is the mode
bool        hwSaturated(const RfSample &s);
const char *hwName();                                                 // "tcs" or "isl"
uint8_t     hwDefaultReads();                                         // reads averaged per 'k' unless 'n' changes it

// ---- color numbers -----------------------------------------------------------
static inline bool rfFeatures(const RfSample &s, float &rn, float &gn, float &sum) {
  sum = (float)s.r + (float)s.g + (float)s.b;
  if (sum < 1.0f) return false;          // no light at all: ratios are meaningless
  rn = (float)s.r / sum;
  gn = (float)s.g / sum;
  return true;
}

// Hue in degrees (same formula family as the original firmware). NAN when there is no chroma.
static inline float hueDeg(float r, float g, float b) {
  float mx = fmaxf(r, fmaxf(g, b));
  float mn = fminf(r, fminf(g, b));
  float d = mx - mn;
  if (d < 1e-6f || mx <= 0.0f) return NAN;
  float h;
  if (mx == r)      h = (g - b) / d;
  else if (mx == g) h = 2.0f + (b - r) / d;
  else              h = 4.0f + (r - g) / d;
  h *= 60.0f;
  if (h < 0.0f) h += 360.0f;
  return h;
}

// One line per sensor, same layout on both hardware types. `tail` is appended (e.g. " | SATURATED").
static void rfPrintSample(uint8_t row, const RfSample &s, const char *tail) {
  float rn, gn, sum;
  bool feat = rfFeatures(s, rn, gn, sum);
  Serial.printf("row %u | ", row);
  if (s.hasC) Serial.printf("C %5lu ", (unsigned long)s.c);
  Serial.printf("R %5lu G %5lu B %5lu | sum %6.0f | ",
                (unsigned long)s.r, (unsigned long)s.g, (unsigned long)s.b, feat ? sum : 0.0f);
  if (feat) {
    float h = hueDeg((float)s.r, (float)s.g, (float)s.b);
    Serial.printf("rn %.3f gn %.3f bn %.3f | hue ", rn, gn, 1.0f - rn - gn);
    if (isnan(h)) Serial.print("  -- "); else Serial.printf("%5.1f", h);
  } else {
    Serial.print("dark (no light)");
  }
  Serial.println(tail ? tail : "");
}

// ---- statistics per label and row -------------------------------------------
struct RfAcc {
  uint16_t n;
  double sx, sxx, sy, syy, ss;
  float minx, maxx, miny, maxy, mins, maxs;
};

static void rfAccReset(RfAcc &a) {
  memset(&a, 0, sizeof(a));
  a.minx = a.miny = a.mins = 1e30f;
  a.maxx = a.maxy = a.maxs = -1e30f;
}

static void rfAccAdd(RfAcc &a, float x, float y, float s) {
  a.n++;
  a.sx += x; a.sxx += (double)x * x;
  a.sy += y; a.syy += (double)y * y;
  a.ss += s;
  if (x < a.minx) a.minx = x;
  if (x > a.maxx) a.maxx = x;
  if (y < a.miny) a.miny = y;
  if (y > a.maxy) a.maxy = y;
  if (s < a.mins) a.mins = s;
  if (s > a.maxs) a.maxs = s;
}

static void rfAccMerge(RfAcc &dst, const RfAcc &src) {
  if (!src.n) return;
  dst.n += src.n;
  dst.sx += src.sx; dst.sxx += src.sxx;
  dst.sy += src.sy; dst.syy += src.syy;
  dst.ss += src.ss;
  if (src.minx < dst.minx) dst.minx = src.minx;
  if (src.maxx > dst.maxx) dst.maxx = src.maxx;
  if (src.miny < dst.miny) dst.miny = src.miny;
  if (src.maxy > dst.maxy) dst.maxy = src.maxy;
  if (src.mins < dst.mins) dst.mins = src.mins;
  if (src.maxs > dst.maxs) dst.maxs = src.maxs;
}

struct RfStats { double mx, my, ms, sdx, sdy; };

static RfStats rfAccStats(const RfAcc &a) {
  RfStats t = {0, 0, 0, 0, 0};
  if (!a.n) return t;
  double n = a.n;
  t.mx = a.sx / n;  t.my = a.sy / n;  t.ms = a.ss / n;
  t.sdx = sqrt(fmax(0.0, a.sxx / n - t.mx * t.mx));
  t.sdy = sqrt(fmax(0.0, a.syy / n - t.my * t.my));
  return t;
}

static char    g_rfLabels[RF_MAX_LABELS][RF_LABEL_LEN];
static uint8_t g_rfNumLabels = 0;
static RfAcc   g_rfAcc[RF_MAX_LABELS][RF_ROWS];
static uint8_t g_rfReads = 0;          // 0 = use hwDefaultReads()

static void rfClear() {
  g_rfNumLabels = 0;
  for (uint8_t l = 0; l < RF_MAX_LABELS; l++) {
    g_rfLabels[l][0] = 0;
    for (uint8_t r = 0; r < RF_ROWS; r++) rfAccReset(g_rfAcc[l][r]);
  }
}

static int rfLabelIndex(const char *label, bool create) {
  for (uint8_t i = 0; i < g_rfNumLabels; i++) {
    if (strncmp(g_rfLabels[i], label, RF_LABEL_LEN - 1) == 0) return i;
  }
  if (!create || g_rfNumLabels >= RF_MAX_LABELS) return -1;
  strncpy(g_rfLabels[g_rfNumLabels], label, RF_LABEL_LEN - 1);
  g_rfLabels[g_rfNumLabels][RF_LABEL_LEN - 1] = 0;
  for (uint8_t r = 0; r < RF_ROWS; r++) rfAccReset(g_rfAcc[g_rfNumLabels][r]);   // min/max start from sentinels, not zero
  return g_rfNumLabels++;
}

static uint16_t rfLabelCount(uint8_t li) {
  uint16_t n = 0;
  for (uint8_t r = 0; r < RF_ROWS; r++) n += g_rfAcc[li][r].n;
  return n;
}

// ---- k : capture -------------------------------------------------------------
// row < 0 means every row that has a sensor.
static void rfCapture(const char *label, int row) {
  int li = rfLabelIndex(label, true);
  if (li < 0) { Serial.printf("already %d labels; 'x' clears them all\n", RF_MAX_LABELS); return; }
  uint8_t nReads = g_rfReads ? g_rfReads : hwDefaultReads();
  uint8_t r0 = row < 0 ? 0 : (uint8_t)row;
  uint8_t r1 = row < 0 ? RF_ROWS - 1 : (uint8_t)row;
  uint8_t used = 0, sat = 0, dark = 0, fail = 0;

  Serial.printf("--- capture '%s' (%s, %u reads averaged per sensor) ---\n", g_rfLabels[li], hwName(), nReads);
  for (uint8_t r = r0; r <= r1; r++) {
    if (!hwRowPresent(r)) { Serial.printf("row %u | absent\n", r); continue; }
    RfSample s;
    if (!hwReadRow(r, s, nReads) || !s.ok) { Serial.printf("row %u | READ FAILED\n", r); fail++; continue; }
    if (hwSaturated(s)) { rfPrintSample(r, s, " | SATURATED, not counted (lower gain / shorter time)"); sat++; continue; }
    float rn, gn, sum;
    if (!rfFeatures(s, rn, gn, sum)) { rfPrintSample(r, s, " | not counted"); dark++; continue; }
    rfAccAdd(g_rfAcc[li][r], rn, gn, sum);
    rfPrintSample(r, s, "");
    used++;
  }
  Serial.printf("added %u sample(s) to '%s' (%u saturated, %u dark, %u failed). '%s' has %u in total.\n",
                used, g_rfLabels[li], sat, dark, fail, g_rfLabels[li], rfLabelCount(li));
}

// ---- p : summary -------------------------------------------------------------
static void rfPrintStatsLine(const char *name, const RfAcc &a) {
  RfStats t = rfAccStats(a);
  Serial.printf("%-4s | n %3u | rn %.3f (%.3f-%.3f) sd %.3f | gn %.3f (%.3f-%.3f) sd %.3f | sum %.0f (%.0f-%.0f)\n",
                name, a.n, t.mx, a.minx, a.maxx, t.sdx, t.my, a.miny, a.maxy, t.sdy, t.ms, a.mins, a.maxs);
}

static void rfPrintSummary() {
  if (!g_rfNumLabels) { Serial.println("nothing captured yet. Try: k red"); return; }
  Serial.printf("=== summary (%s). rn/gn = red/green share of R+G+B; blue share = 1-rn-gn ===\n", hwName());

  RfAcc pooled[RF_MAX_LABELS];
  for (uint8_t l = 0; l < g_rfNumLabels; l++) {
    rfAccReset(pooled[l]);
    Serial.printf("--- %s ---\n", g_rfLabels[l]);
    for (uint8_t r = 0; r < RF_ROWS; r++) {
      if (!g_rfAcc[l][r].n) continue;
      char nm[8]; snprintf(nm, sizeof(nm), "row%u", r);
      rfPrintStatsLine(nm, g_rfAcc[l][r]);
      rfAccMerge(pooled[l], g_rfAcc[l][r]);
    }
    if (pooled[l].n) rfPrintStatsLine("ALL", pooled[l]);
  }

  if (g_rfNumLabels > 1) {
    Serial.println("--- distance between label centers (rn,gn plane) vs. their spread ---");
    for (uint8_t i = 0; i < g_rfNumLabels; i++) {
      for (uint8_t j = i + 1; j < g_rfNumLabels; j++) {
        if (!pooled[i].n || !pooled[j].n) continue;
        RfStats a = rfAccStats(pooled[i]), b = rfAccStats(pooled[j]);
        double d  = sqrt((a.mx - b.mx) * (a.mx - b.mx) + (a.my - b.my) * (a.my - b.my));
        double ra = sqrt(a.sdx * a.sdx + a.sdy * a.sdy);
        double rb = sqrt(b.sdx * b.sdx + b.sdy * b.sdy);
        Serial.printf("%s vs %s: %.3f apart | spread %.3f + %.3f\n", g_rfLabels[i], g_rfLabels[j], d, ra, rb);
      }
    }
  }
}

// ---- command handling --------------------------------------------------------
// Returns true when the line was one of k / p / x / n.
static bool rfHandleCommon(const char *line) {
  switch (line[0]) {
    case 'k': {
      char label[RF_LABEL_LEN] = {0};
      int row = -1;
      int n = sscanf(line + 1, " %11s %d", label, &row);
      if (n < 1) { Serial.println("usage: k <label> [row]   e.g. 'k red', 'k empty', 'k blue 3'"); return true; }
      if (n == 1) row = -1;
      else if (row < 0 || row >= RF_ROWS) { Serial.println("row must be 0-6"); return true; }
      rfCapture(label, row);
      return true;
    }
    case 'p': rfPrintSummary(); return true;
    case 'x': rfClear(); Serial.println("cleared all captured samples"); return true;
    case 'n': {
      int v = 0;
      if (sscanf(line + 1, " %d", &v) != 1 || v < 1 || v > 50) { Serial.println("usage: n <1-50>  reads averaged per 'k'"); return true; }
      g_rfReads = (uint8_t)v;
      Serial.printf("each 'k' now averages %d read(s) per sensor\n", v);
      return true;
    }
    default: return false;
  }
}

static const char *RF_HELP_CAPTURE =
  "  k <label> [row]  capture: average the reads, print them, add to the summary\n"
  "                   e.g. 'k red'  'k empty'  'k blue 3' (row 3 only). Repeat while moving the note.\n"
  "  p            print summary per label and row (mean, min-max, spread) + distances between labels\n"
  "  x            clear all captured samples\n"
  "  n <1-50>     reads averaged per 'k'\n";

// ---- serial input ------------------------------------------------------------
static void rfPollSerial(void (*handler)(const char *)) {
  static char line[40];
  static uint8_t len = 0;
  while (Serial.available()) {
    int ch = Serial.read();
    if (ch < 0 || ch == '\r') continue;
    if (ch == '\n') {
      line[len] = 0;
      if (len) handler(line);
      len = 0;
    } else if (len < sizeof(line) - 1) {
      line[len++] = (char)ch;
    }
  }
}

#endif // RF_CAPTURE_H
