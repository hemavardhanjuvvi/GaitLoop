// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// An I2C bus with nothing on it: every transaction reports "no device".
#pragma once
#include "Arduino.h"
class TwoWire {
 public:
  void begin(int = 0) {}
  void setClock(uint32_t) {}
  void beginTransmission(int) {}
  size_t write(uint8_t) { return 1; }
  size_t write(const uint8_t*, size_t n) { return n; }
  size_t send(const uint8_t*, size_t n) { return n; }
  uint8_t endTransmission(bool = true) { return 2; }
  uint8_t requestFrom(int, int, bool = true) { return 0; }
  int available() { return 0; }
  int read() { return -1; }
};
extern TwoWire Wire, Wire1, Wire2;
