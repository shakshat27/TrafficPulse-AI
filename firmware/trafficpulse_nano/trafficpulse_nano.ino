// TrafficPulse signal controller for an Arduino Nano (ATmega328P).
//
// The board owns the lights and every safety rule. The PC only *requests* a
// phase over serial; the board decides when a change is allowed.
//
//   - minimum green before any change            MIN_GREEN_MS
//   - every change: green -> yellow -> all red -> next green
//   - maximum green while another phase exists   MAX_GREEN_MS
//   - no phase red longer than                   MAX_RED_MS (served next once overdue)
//   - no valid message for HEARTBEAT_TIMEOUT_MS -> fixed-time cycle, FIXED_GREEN_MS per phase
//   - power-up: all red for STARTUP_ALL_RED_MS, then phase 0 in fixed-time mode
//
// This file mirrors src/trafficpulse/sequencer.py; tests/test_firmware_sync.py
// checks that the constants match. Protocol: see src/trafficpulse/protocol.py.
//
// Wiring: phase p drives red on pin 2+3p, yellow on 3+3p, green on 4+3p
// (2 phases: D2..D7; 4 phases: D2..D13). Use LEDs with resistors, or a
// driver board, never mains lamps directly.
//
// NOT YET RUN ON HARDWARE. Verified only by the Python model and by compiling.

#include <Arduino.h>

#ifndef NUM_PHASES
#define NUM_PHASES 2
#endif

const unsigned long MIN_GREEN_MS = 7000;
const unsigned long MAX_GREEN_MS = 60000;
const unsigned long YELLOW_MS = 3000;
const unsigned long ALL_RED_MS = 2000;
const unsigned long FIXED_GREEN_MS = 25000;
const unsigned long MAX_RED_MS = 120000;
const unsigned long HEARTBEAT_TIMEOUT_MS = 3000;
const unsigned long STARTUP_ALL_RED_MS = 3000;
const unsigned long STATUS_EVERY_MS = 500;
const uint8_t MAX_LINE = 64;

enum Interval : char { GREEN = 'G', YELLOW = 'Y', ALL_RED = 'R' };

uint8_t phase = 0;           // green/yellow phase, or the last green during all-red
Interval interval = ALL_RED;
unsigned long intervalStart = 0;
uint8_t target = 0;
bool starting = true;
bool heard = false;          // any valid message yet?
unsigned long lastMsg = 0;
int8_t requested = -1;
unsigned long redSince[NUM_PHASES];
unsigned long lastStatus = 0;
unsigned int lastSeq = 0;

char line[MAX_LINE + 1];
uint8_t lineLen = 0;
bool lineOverflow = false;

static_assert(NUM_PHASES >= 2 && NUM_PHASES <= 4, "NUM_PHASES must be 2..4");
static_assert(MIN_GREEN_MS <= FIXED_GREEN_MS && FIXED_GREEN_MS <= MAX_GREEN_MS, "timing");
static_assert(MAX_RED_MS >= MAX_GREEN_MS + YELLOW_MS + ALL_RED_MS, "timing");

uint8_t pinRed(uint8_t p) { return 2 + 3 * p; }
uint8_t pinYellow(uint8_t p) { return 3 + 3 * p; }
uint8_t pinGreen(uint8_t p) { return 4 + 3 * p; }

bool adaptive(unsigned long now) { return heard && (now - lastMsg) <= HEARTBEAT_TIMEOUT_MS; }

void showLamps() {
  for (uint8_t p = 0; p < NUM_PHASES; p++) {
    char lamp = 'R';
    if (!starting && p == phase && interval != ALL_RED) lamp = (char)interval;
    // Red first, then the others: never two colours lit on one head, even briefly.
    digitalWrite(pinRed(p), lamp == 'R' ? HIGH : LOW);
    digitalWrite(pinYellow(p), lamp == 'Y' ? HIGH : LOW);
    digitalWrite(pinGreen(p), lamp == 'G' ? HIGH : LOW);
  }
}

void startGreen(uint8_t p, unsigned long now) {
  phase = p;
  interval = GREEN;
  intervalStart = now;
  if (requested == (int8_t)p) requested = -1;
}

// The phase that has waited longest, if it has waited MAX_RED_MS or more; else -1.
int8_t overduePhase(unsigned long now) {
  int8_t best = -1;
  unsigned long longest = 0;
  for (uint8_t p = 0; p < NUM_PHASES; p++) {
    if (p == phase) continue;
    unsigned long w = now - redSince[p];
    if (best < 0 || w > longest) { longest = w; best = p; }
  }
  return longest >= MAX_RED_MS ? best : -1;
}

uint8_t wantedPhase(unsigned long now, unsigned long e) {
  uint8_t nxt = (phase + 1) % NUM_PHASES;
  int8_t overdue = overduePhase(now);  // fairness backstop
  if (overdue >= 0) return (uint8_t)overdue;
  if (!adaptive(now)) return e >= FIXED_GREEN_MS ? nxt : phase;
  uint8_t want = requested >= 0 ? (uint8_t)requested : phase;
  if (e >= MAX_GREEN_MS && want == phase) return nxt;
  return want;
}

void tick(unsigned long now) {
  unsigned long e = now - intervalStart;
  if (starting) {
    if (e >= STARTUP_ALL_RED_MS) {
      starting = false;
      startGreen(0, now);
    }
    return;
  }
  if (interval == GREEN) {
    uint8_t want = wantedPhase(now, e);
    if (want != phase && e >= MIN_GREEN_MS) {
      target = want;
      interval = YELLOW;
      intervalStart = now;
    }
  } else if (interval == YELLOW) {
    if (e >= YELLOW_MS) {
      interval = ALL_RED;
      intervalStart = now;
      redSince[phase] = now;
    }
  } else if (e >= ALL_RED_MS) {
    // Re-check at the last moment: a phase may have become overdue mid-change.
    int8_t overdue = overduePhase(now);
    startGreen(overdue >= 0 ? (uint8_t)overdue : target, now);
  }
}

// ---------------------------------------------------------------- protocol

uint8_t checksum(const char *s, uint8_t n) {
  uint8_t cs = 0;
  for (uint8_t i = 0; i < n; i++) cs ^= (uint8_t)s[i];
  return cs;
}

void sendStatus(unsigned long now) {
  char body[48];
  char iv = starting ? 'R' : (char)interval;
  snprintf(body, sizeof body, "STA,%u,%c,%u,%c,%lu", lastSeq, adaptive(now) ? 'A' : 'F', phase, iv, now - intervalStart);
  char out[56];
  snprintf(out, sizeof out, "$%s*%02X\n", body, checksum(body, strlen(body)));
  Serial.print(out);
  lastStatus = now;
}

bool parseUInt(const char *s, const char *end, unsigned long *out) {
  if (s >= end) return false;
  unsigned long v = 0;
  for (const char *c = s; c < end; c++) {
    if (*c < '0' || *c > '9') return false;
    v = v * 10 + (*c - '0');
    if (v > 100000UL) return false;
  }
  *out = v;
  return true;
}

int hexDigit(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

void handleLine(char *s, uint8_t n, unsigned long now) {
  // $BODY*HH
  if (n < 4 || s[0] != '$') return;
  char *star = (char *)memchr(s, '*', n);
  if (!star || (s + n) - star != 3) return;
  uint8_t bodyLen = star - (s + 1);
  int hi = hexDigit(star[1]), lo = hexDigit(star[2]);
  if (hi < 0 || lo < 0 || (uint8_t)(hi * 16 + lo) != checksum(s + 1, bodyLen)) return;

  const char *body = s + 1, *end = star;
  const char *c1 = (const char *)memchr(body, ',', end - body);
  if (!c1) return;
  unsigned long seq;
  if (c1 - body == 3 && strncmp(body, "REQ", 3) == 0) {
    const char *c2 = (const char *)memchr(c1 + 1, ',', end - (c1 + 1));
    unsigned long p;
    if (!c2 || !parseUInt(c1 + 1, c2, &seq) || !parseUInt(c2 + 1, end, &p) || p >= NUM_PHASES) return;
    requested = (int8_t)p;
  } else if (c1 - body == 2 && strncmp(body, "HB", 2) == 0) {
    if (!parseUInt(c1 + 1, end, &seq)) return;
  } else {
    return;
  }
  heard = true;
  lastMsg = now;
  lastSeq = (unsigned int)seq;
  sendStatus(now);
}

void readSerial(unsigned long now) {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') {
      if (!lineOverflow) handleLine(line, lineLen, now);
      lineLen = 0;
      lineOverflow = false;
    } else if (lineLen < MAX_LINE) {
      line[lineLen++] = ch;
    } else {
      lineOverflow = true;  // drop the whole line
    }
  }
}

// ---------------------------------------------------------------- main

void setup() {
  for (uint8_t p = 0; p < NUM_PHASES; p++) {
    pinMode(pinRed(p), OUTPUT);
    pinMode(pinYellow(p), OUTPUT);
    pinMode(pinGreen(p), OUTPUT);
    redSince[p] = 0;
  }
  starting = true;
  interval = ALL_RED;
  intervalStart = millis();
  showLamps();
  Serial.begin(9600);
}

void loop() {
  unsigned long now = millis();
  readSerial(now);
  tick(now);
  showLamps();
  if (now - lastStatus >= STATUS_EVERY_MS) sendStatus(now);
}
