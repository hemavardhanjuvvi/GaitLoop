// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// CAN bus stand-in. Frames written by the firmware go to the simulated motors;
// their replies queue up for the firmware to read.
#pragma once
#include <cstdint>
#include <deque>

struct CAN_message_t {
  uint32_t id = 0;
  uint16_t timestamp = 0;
  struct { bool extended = 0, remote = 0, overrun = 0, reserved = 0; } flags;
  uint8_t len = 8;
  uint8_t buf[8] = {0};
  int8_t mb = 0;
  uint8_t bus = 0;
  bool seq = 0;
};
enum CAN_DEV_TABLE { CAN0 = 0, CAN1 = 1, CAN2 = 2, CAN3 = 3 };
enum { RX_SIZE_256 = 256, TX_SIZE_16 = 16 };

namespace gaitloop {
struct Bus {
  std::deque<CAN_message_t> rx;
  bool dead = false;
};
Bus& bus();
void on_can_frame(const CAN_message_t& msg);
}  // namespace gaitloop

template <CAN_DEV_TABLE B, int RX, int TX>
class FlexCAN_T4 {
 public:
  void begin() {}
  void setBaudRate(uint32_t) {}
  int write(const CAN_message_t& m) { gaitloop::on_can_frame(m); return 1; }
  int read(CAN_message_t& m) {
    auto& q = gaitloop::bus().rx;
    if (q.empty()) { m.len = 0; return 0; }
    m = q.front();
    q.pop_front();
    return 1;
  }
};
