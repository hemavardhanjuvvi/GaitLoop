// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// An IMU that is never detected, matching a device without the optional sensor.
#pragma once
#include "Arduino.h"
#include "Wire.h"
#include "utility/imumaths.h"
struct sensors_event_t { struct { float x = 0, y = 0, z = 0; } orientation, acceleration, gyro; };
class Adafruit_BNO055 {
 public:
  enum { VECTOR_EULER = 0x1A, VECTOR_LINEARACCEL = 0x28, VECTOR_GRAVITY = 0x2E };
  Adafruit_BNO055(int32_t = -1, uint8_t = 0x28, TwoWire* = nullptr) {}
  bool begin(int = 0) { return false; }
  void setExtCrystalUse(bool) {}
  bool getEvent(sensors_event_t*) { return false; }
  void getCalibration(uint8_t*, uint8_t*, uint8_t*, uint8_t*) {}
};
