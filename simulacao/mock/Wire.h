#pragma once
#include "Arduino.h"
struct WireMock {
  uint8_t reg = 0; bool first = true; uint8_t buf[16]; int n = 0, pos = 0;
  void begin() {}
  void beginTransmission(int) { first = true; }
  void write(int v) { if (first) { reg = v; first = false; } }
  int endTransmission() { return 0; }
  int requestFrom(int addr, int count);
  int available() { return n - pos; }
  int read() { return pos < n ? buf[pos++] : -1; }
};
extern WireMock Wire;
