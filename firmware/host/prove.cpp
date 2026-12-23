// Visits every state the real sketch can reach, whatever the PC sends, and checks the safety
// rules on each step. It includes the .ino itself: the code checked is the code that is flashed.
// At each step the PC may be silent, send a heartbeat or request any phase, as real framed lines
// through handleLine(). usage: prove <step_ms> <max_states>
#include "Arduino.h"
uint32_t g_millis = 0;
FakeSerial Serial;
static uint8_t g_pins[32] = {0};
void pinMode(uint8_t, uint8_t) {}
void digitalWrite(uint8_t pin, uint8_t v) { g_pins[pin] = v; }
void FakeSerial::print(const char *) {}
#include "../trafficpulse_nano/trafficpulse_nano.ino"
#include <chrono>
#include <cstdlib>
#include <vector>

static const uint32_t NOW = 100000000u;
static uint32_t STEP = 1000;
static const int N = NUM_PHASES;

struct Set {  // open addressing, 64-bit keys, 0 = empty
  std::vector<uint64_t> k; uint64_t mask; size_t n = 0;
  explicit Set(size_t bits) : k(size_t(1) << bits), mask((uint64_t(1) << bits) - 1) {}
  static uint64_t mix(uint64_t x) { x ^= x >> 31; x *= 0x7fb5d329728ea185ull; x ^= x >> 27; x *= 0x81dadef4bc2dd44dull; return x ^ (x >> 33); }
  bool add(uint64_t v) {
    for (uint64_t i = mix(v) & mask;; i = (i + 1) & mask) {
      if (k[i] == v) return false;
      if (!k[i]) { k[i] = v; n++; return true; }
    }
  }
};

static bool lit(uint8_t p) { return !starting && p == phase && interval != ALL_RED; }

static uint64_t freeze(uint32_t now) {
  uint64_t v = 1;  // never 0
  auto put = [&](uint64_t x, int bits) {
    if (x >> bits) { printf("ERROR state does not fit\n"); exit(2); }
    v = (v << bits) | x;
  };
  bool live = adaptive(now);
  put(phase, 2); put(interval == GREEN ? 0 : interval == YELLOW ? 1 : 2, 2);
  put((now - intervalStart) / STEP, 8); put(interval == GREEN ? 0 : target, 2);
  put(live ? (now - lastMsg) / STEP + 1 : 0, 4); put(live ? requested + 1 : 0, 3); put(starting, 1);
  for (int p = 0; p < N; p++) if (p != phase || !lit(p)) { if (p != phase) put((now - redSince[p]) / STEP, 10); }
  if (!lit(phase)) put((now - redSince[phase]) / STEP, 10);
  return v;
}

static void thaw(uint64_t v, uint32_t now) {
  auto get = [&](int bits) { uint64_t x = v & ((uint64_t(1) << bits) - 1); v >>= bits; return uint32_t(x); };
  // the order of put() reversed; whether the current phase's red age is present shows in the top bits
  uint64_t w = v; int len = 0; while (w >> (len + 1)) len++;
  int base = 22 + 10 * (N - 1); bool own = len > base;
  uint32_t ownRed = own ? get(10) : 0, reds[N];
  for (int i = N - 2; i >= 0; i--) reds[i] = get(10);
  starting = get(1); int8_t rq = int8_t(get(3)) - 1; uint32_t m = get(4);
  target = get(2); uint32_t e = get(8), iv = get(2); phase = get(2);
  interval = iv == 0 ? GREEN : iv == 1 ? YELLOW : ALL_RED;
  intervalStart = now - e * STEP; heard = m > 0; lastMsg = m ? now - (m - 1) * STEP : now - 1000000; requested = rq;
  int i = 0; for (int p = 0; p < N; p++) if (p != phase) redSince[p] = now - reds[i++] * STEP;
  redSince[phase] = now - ownRed * STEP;
}

// Read from the pins the sketch drives, by the README's wiring table, not from its variables.
static const uint8_t HEADS[4][3] = {{2, 3, 4}, {5, 6, 7}, {8, 9, 10}, {11, 12, 14}};
static char lampOf(uint8_t p) {
  int r = g_pins[HEADS[p][0]], y = g_pins[HEADS[p][1]], g = g_pins[HEADS[p][2]];
  return r + y + g != 1 ? '?' : r ? 'R' : y ? 'Y' : 'G';
}

int main(int argc, char **argv) {
  if (argc > 1) STEP = atoi(argv[1]);
  size_t maxStates = argc > 2 ? strtoull(argv[2], nullptr, 10) : 100000000;
  size_t bits = 16; while ((size_t(1) << bits) < maxStates * 3 / 2) bits++;
  char msg[N + 1][32];
  for (int a = 0; a <= N; a++) {
    char body[24]; if (a == 0) snprintf(body, sizeof body, "HB,1"); else snprintf(body, sizeof body, "REQ,1,%d", a - 1);
    snprintf(msg[a], sizeof msg[a], "$%s*%02X", body, checksum(body, strlen(body)));
  }
  const uint32_t change = YELLOW_MS + ALL_RED_MS;
  const uint32_t bound = MAX_RED_MS + (N - 1) * (MIN_GREEN_MS + change) + change + N * STEP;
  uint32_t now = NOW; phase = 0; interval = ALL_RED; intervalStart = now; target = 0; starting = true; heard = false; requested = -1;
  for (int p = 0; p < N; p++) redSince[p] = now;
  Set seen(bits); std::vector<uint64_t> cur, nxt; uint64_t first = freeze(now); seen.add(first); cur.push_back(first);
  uint64_t trans = 0; uint32_t longRed = 0, longGreen = 0; const char *bad = nullptr; auto t0 = std::chrono::steady_clock::now(); bool full = false;
  while (!cur.empty() && !bad && !full) {
    nxt.clear();
    for (uint64_t s : cur) {
      for (int a = -1; a <= N && !bad; a++) {
        now = NOW; thaw(s, now);
        if (a == -1 && freeze(now) != s) { printf("ERROR state encoding\n"); return 2; }
        showLamps(); char before[N]; for (int p = 0; p < N; p++) before[p] = lampOf(p);
        uint32_t e = now - intervalStart + STEP; bool wasStarting = starting;
        if (a >= 0) { char line[32]; strcpy(line, msg[a]); handleLine(line, strlen(line), now); }
        now += STEP; tick(now); showLamps(); trans++;
        int out = 0;
        for (int p = 0; p < N; p++) {
          char x = before[p], y = lampOf(p); out += y != 'R'; if (x == '?' || y == '?') { bad = "a head without exactly one lamp"; break; }
          if (x != y) {
            if (!((x == 'G' && y == 'Y') || (x == 'Y' && y == 'R') || (x == 'R' && y == 'G'))) bad = "a lamp skipped a step";
            else if (x == 'G' && e < MIN_GREEN_MS) bad = "green too short";
            else if (x == 'Y' && e < YELLOW_MS) bad = "yellow too short";
            else if (y == 'G' && e < (wasStarting ? STARTUP_ALL_RED_MS : ALL_RED_MS)) bad = "all-red too short";
          }
          if (y == 'R') { uint32_t w = now - redSince[p]; if (w > longRed) longRed = w; if (w > bound) bad = "red too long"; }
          if (y == 'G') { uint32_t g = now - intervalStart; if (g > longGreen) longGreen = g; if (g > MAX_GREEN_MS) bad = "green too long"; }
        }
        if (out > 1) bad = "two phases out of red";
        uint64_t n = freeze(now); if (seen.add(n)) nxt.push_back(n);
      }
      if (bad) break;
      if (seen.n > maxStates) { full = true; break; }
    }
    cur.swap(nxt);
  }
  double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  printf("{\"phases\":%d,\"step_ms\":%u,\"proven\":%s,\"violation\":\"%s\",\"states\":%zu,\"transitions\":%llu,\"longest_red_ms\":%u,\"longest_green_ms\":%u,\"red_bound_ms\":%u,\"seconds\":%.1f}\n",
         N, STEP, (!bad && !full) ? "true" : "false", bad ? bad : full ? "state limit reached" : "", seen.n, (unsigned long long)trans, longRed, longGreen, bound, sec);
  return bad ? 1 : full ? 3 : 0;
}
