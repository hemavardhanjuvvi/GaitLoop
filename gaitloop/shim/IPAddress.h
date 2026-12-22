// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
#pragma once
#include "Arduino.h"
class IPAddress {
 public:
  IPAddress() = default;
  IPAddress(uint8_t a, uint8_t b, uint8_t c, uint8_t d) : b_{a, b, c, d} {}
  uint8_t& operator[](int i) { return b_[i]; }
 private:
  uint8_t b_[4] = {0, 0, 0, 0};
};
