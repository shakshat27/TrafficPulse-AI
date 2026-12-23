// Minimal Arduino API for compiling the sketch on a PC (tests only).
#pragma once
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string>

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define A0 14  // as on a Nano

extern uint32_t g_millis;  // 32 bits, as on the AVR, whatever the PC's `long` is
inline unsigned long millis() { return g_millis; }
void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t v);

// Two modes. Instant (default): whatever the test queued is readable at once and
// prints never block. Timed: 64-byte buffers and about 1 byte per ms each way
// (9600 baud); print() blocks while the transmit buffer is full, as on the AVR.
struct FakeSerial {
  static const size_t BUF = 63;
  bool timed = false;
  std::string in, out;
  size_t txPending = 0;
  void begin(unsigned long) {}
  int available() { return (int)in.size(); }
  int read() { if (in.empty()) return -1; int c = (unsigned char)in[0]; in.erase(0, 1); return c; }
  int availableForWrite() { return (int)(BUF - txPending); }
  void print(const char *s);
};
extern FakeSerial Serial;
