// Runs the real sketch with a fake clock, pins and serial port.
//
// harness <start_ms>
//   Differential mode. stdin: one line per loop(): "<dt_ms> <hex bytes the PC sent>".
//   stdout, per loop: "<ms since start> <lamps> <serial output>" ('|' = newline).
// harness <start_ms> flood <seconds> <hex message>
//   The PC repeats the message back to back on a timed 9600-baud line.
//   stdout: "<ms> <lamps>" at each lamp change, then "end <longest loop ms> <serial output>".
//   Prints "HANG" and exits with 3 if one loop() takes over a second.
//
// Lamps: one letter per phase. '?' = a head without exactly one lamp lit after loop().
// '!' = at some digitalWrite, a head had two lamps lit or two phases were not red.
#include "Arduino.h"
#include <iostream>
#include <sstream>

uint32_t g_millis = 0;
FakeSerial Serial;

// The wiring table from the README, written out independently of the sketch.
static const int HEADS[4][3] = {{2, 3, 4}, {5, 6, 7}, {8, 9, 10}, {11, 12, 14}};
static int g_pins[32] = {0}, g_modes[32] = {0};
static bool g_glitch = false;

#include "../trafficpulse_nano/trafficpulse_nano.ino"

void pinMode(uint8_t pin, uint8_t mode) { g_modes[pin] = mode; }

void digitalWrite(uint8_t pin, uint8_t v) {
  g_pins[pin] = v;
  int open = 0;
  for (int p = 0; p < NUM_PHASES; p++) {
    int r = g_pins[HEADS[p][0]], y = g_pins[HEADS[p][1]], g = g_pins[HEADS[p][2]];
    if (r + y + g > 1) g_glitch = true;
    if (y || g) open++;
  }
  if (open > 1) g_glitch = true;
}

static std::string g_wire;  // message repeated in flood mode
static size_t g_wirePos = 0;
static uint32_t g_loopStart = 0;

static void passTime() {  // one ms on a timed line
  g_millis++;
  if (Serial.txPending) Serial.txPending--;
  char c = g_wire[g_wirePos++ % g_wire.size()];
  if (Serial.in.size() < FakeSerial::BUF) Serial.in += c;  // else lost, as in the UART
  if (g_millis - g_loopStart > 1000) {
    std::cout << "HANG\n" << std::flush;
    exit(3);
  }
}

void FakeSerial::print(const char *s) {
  for (; *s; s++) {
    if (timed) {
      while (txPending >= BUF) passTime();
      txPending++;
    }
    out += *s;
  }
}

static std::string unhex(const std::string &h) {
  std::string o;
  for (size_t i = 0; i + 1 < h.size(); i += 2) o += (char)strtol(h.substr(i, 2).c_str(), nullptr, 16);
  return o;
}

static std::string lamps() {
  std::string s;
  for (int p = 0; p < NUM_PHASES; p++) {
    int r = g_pins[HEADS[p][0]], y = g_pins[HEADS[p][1]], g = g_pins[HEADS[p][2]];
    s += (r + y + g != 1) ? '?' : (g ? 'G' : (y ? 'Y' : 'R'));
  }
  return g_glitch ? s + "!" : s;
}

static std::string takeOutput() {
  std::string o;
  for (char c : Serial.out) o += (c == '\n') ? '|' : c;
  Serial.out.clear();
  return o;
}

int main(int argc, char **argv) {
  const uint32_t start = argc > 1 ? (uint32_t)strtoul(argv[1], nullptr, 10) : 0;
  g_millis = start;
  setup();
  for (int p = 0; p < NUM_PHASES; p++)
    for (int pin : HEADS[p])
      if (g_modes[pin] != OUTPUT) { std::cout << "pin " << pin << " is not an output\n"; return 2; }

  if (argc > 4 && std::string(argv[2]) == "flood") {
    const uint32_t ms = (uint32_t)atoi(argv[3]) * 1000;
    g_wire = unhex(argv[4]);
    Serial.timed = true;
    std::string last;
    uint32_t longest = 0;
    while (g_millis - start < ms) {
      g_loopStart = g_millis;
      loop();
      uint32_t took = g_millis - g_loopStart;
      if (took > longest) longest = took;
      if (lamps() != last) { last = lamps(); std::cout << (g_millis - start) << ' ' << last << '\n'; }
      passTime();
    }
    std::cout << "end " << longest << ' ' << takeOutput() << '\n';
    return 0;
  }

  std::string l;
  uint32_t t = 0;
  while (std::getline(std::cin, l)) {
    std::istringstream f(l);
    uint32_t dt = 0;
    std::string hex;
    f >> dt >> hex;
    g_millis += dt;
    t += dt;
    Serial.in += unhex(hex);
    loop();
    std::cout << t << ' ' << lamps() << ' ' << takeOutput() << '\n';
  }
}
