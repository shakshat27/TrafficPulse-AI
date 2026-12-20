// Minimal Arduino API for compiling the sketch on a PC (tests only).
#pragma once
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string>

#define HIGH 1
#define LOW 0
#define OUTPUT 1

extern unsigned long g_millis;
extern int g_pins[32];
inline unsigned long millis() { return g_millis; }
inline void pinMode(uint8_t, uint8_t) {}
inline void digitalWrite(uint8_t pin, uint8_t v) { g_pins[pin] = v; }

struct FakeSerial {
  std::string in, out;
  void begin(unsigned long) {}
  int available() { return (int)in.size(); }
  int read() { if (in.empty()) return -1; int c = (unsigned char)in[0]; in.erase(0, 1); return c; }
  void print(const char *s) { out += s; }
};
extern FakeSerial Serial;
