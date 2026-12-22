// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
#pragma once
class Servo {
 public:
  int attach(int) { return 0; }
  int attach(int, int, int) { return 0; }
  void detach() {}
  void write(int v) { v_ = v; }
  void writeMicroseconds(int) {}
  int read() { return v_; }
  bool attached() { return false; }
 private:
  int v_ = 0;
};
