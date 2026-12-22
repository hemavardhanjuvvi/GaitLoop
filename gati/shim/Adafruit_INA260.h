// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
#pragma once
#include "Wire.h"
struct Adafruit_INA260 {
  bool begin(uint8_t = 0x40, TwoWire* = nullptr) { return false; }
  float readBusVoltage() { return 0; }
  float readCurrent() { return 0; }
  float readPower() { return 0; }
};
