// Runs the real sketch with a fake clock and serial port.
// stdin: one line per 100 ms step, holding the bytes the PC sends in that step
//        (escaped: \\n for newline, \\\\ for backslash), or empty.
// stdout: per step, "<millis> <lamps> <serial output, escaped>".
#include "Arduino.h"
#include <iostream>

unsigned long g_millis = 0;
int g_pins[32] = {0};
FakeSerial Serial;

#include "../trafficpulse_nano/trafficpulse_nano.ino"

static std::string unescape(const std::string &s) {
  std::string o;
  for (size_t i = 0; i < s.size(); i++) {
    if (s[i] == '\\' && i + 1 < s.size() && s[i + 1] == 'n') { o += '\n'; i++; }
    else if (s[i] == '\\' && i + 1 < s.size() && s[i + 1] == '\\') { o += '\\'; i++; }
    else o += s[i];
  }
  return o;
}

int main() {
  setup();
  std::string l;
  while (std::getline(std::cin, l)) {
    if (!l.empty() && l.back() == '\r') l.pop_back();
    g_millis += 100;
    Serial.in += unescape(l);
    loop();
    std::string lamps;
    for (int p = 0; p < NUM_PHASES; p++) {
      int r = g_pins[2 + 3 * p], y = g_pins[3 + 3 * p], g = g_pins[4 + 3 * p];
      if (r + y + g != 1) lamps += '?';  // never exactly one lamp lit: a fault
      else lamps += g ? 'G' : (y ? 'Y' : 'R');
    }
    std::string out;
    for (char c : Serial.out) out += (c == '\n') ? std::string("|") : std::string(1, c);
    Serial.out.clear();
    std::cout << g_millis << ' ' << lamps << ' ' << out << '\n';
  }
}
