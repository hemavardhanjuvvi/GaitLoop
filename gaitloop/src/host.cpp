// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Runs the unmodified OpenExo control firmware on a host computer.
//
// The firmware's own classes are constructed and polled the way ExoCode.ino's
// loop() does it. This file owns everything outside the microcontroller: the
// clock, the ADC, the SD card and the motor drivers on the CAN bus.
#include "Arduino.h"
#include "FlexCAN_T4.h"
#include "SD.h"
#include "SPI.h"
#include "Servo.h"
#include "Wire.h"

#include "Board.h"
#include "Exo.h"
#include "ExoData.h"
#include "ParamsFromSD.h"
#include "ParseIni.h"
#include "UARTHandler.h"
#include "UART_msg_t.h"
#include "uart_commands.h"

namespace gaitloop {
Board& board() { static Board b; return b; }
Bus& bus() { static Bus b; return b; }
std::string& sd_root() { static std::string s; return s; }
}  // namespace gaitloop

HardwareSerial Serial(true), Serial1, Serial2, Serial3, Serial4, Serial5, Serial6, Serial7, Serial8;
TwoWire Wire, Wire1, Wire2;
SPIClass SPI;
SDClass SD;

// ExoCode.ino defines this array; some sources refer to it.
namespace config_info { uint8_t(config_to_send)[ini_config::number_of_keys]; }

namespace {

struct Drive {
  uint8_t id = 0;
  bool v3 = false, powered = false;
  float i_max = 0, v_max = 0;
  // Last decoded command.
  float p_des = 0, v_des = 0, kp = 0, kd = 0, i_ff = 0;
  uint64_t last_cmd_us = 0;
  uint32_t commands = 0;
  // State the plant reports back.
  float p = 0, v = 0, i = 0;
};
Drive drives[2];

constexpr float kP = 12.5f, kKp = 500.0f, kKd = 5.0f;

float unpack(uint32_t x, float lo, float hi, int bits) { return lo + (hi - lo) * float(x) / float((1u << bits) - 1); }
uint32_t pack(float x, float lo, float hi, int bits) {
  x = std::min(std::max(x, lo), hi);
  return uint32_t(std::lround((x - lo) * double((1u << bits) - 1) / (hi - lo)));
}

void reply(const Drive& d) {
  if (gaitloop::bus().dead) return;
  CAN_message_t m;
  uint32_t p = pack(d.p, -kP, kP, 16), v = pack(d.v, -d.v_max, d.v_max, 12), i = pack(d.i, -d.i_max, d.i_max, 12);
  if (d.v3) {
    m.flags.extended = 1;
    m.id = (0x29u << 8) | d.id;
    m.buf[0] = p >> 8; m.buf[1] = p & 0xFF;
    m.buf[2] = v >> 8; m.buf[3] = v & 0xFF;
    m.buf[4] = i >> 8; m.buf[5] = i & 0xFF;
  } else {
    m.id = 0;
    m.buf[0] = d.id;
    m.buf[1] = p >> 8; m.buf[2] = p & 0xFF;
    m.buf[3] = v >> 4; m.buf[4] = ((v & 0xF) << 4) | (i >> 8);
    m.buf[5] = i & 0xFF;
  }
  if (gaitloop::bus().rx.size() < 256) gaitloop::bus().rx.push_back(m);
}

ExoData* data = nullptr;
Exo* exo = nullptr;

SideData& side(int s) { return s == 0 ? data->left_side : data->right_side; }

}  // namespace

void gaitloop::on_can_frame(const CAN_message_t& m) {
  if (gaitloop::bus().dead) return;
  for (Drive& d : drives) {
    if (!d.id || (m.id & 0xFF) != d.id) continue;
    bool special = true;
    for (int k = 0; k < 7; ++k) special &= m.buf[k] == 0xFF;
    if (special && m.buf[7] >= 0xFC) {
      if (m.buf[7] == 0xFC) d.powered = true;
      if (m.buf[7] == 0xFD) { d.powered = false; d.i_ff = d.kp = d.kd = 0; }
    } else {
      const uint8_t* b = m.buf;
      uint32_t p, v, kp, kd, i;
      if (d.v3) {
        kp = (b[0] << 4) | (b[1] >> 4); kd = ((b[1] & 0xF) << 8) | b[2];
        p = (b[3] << 8) | b[4]; v = (b[5] << 4) | (b[6] >> 4); i = ((b[6] & 0xF) << 8) | b[7];
        d.powered = true;  // v3 drives need no enable frame
      } else {
        p = (b[0] << 8) | b[1]; v = (b[2] << 4) | (b[3] >> 4);
        kp = ((b[3] & 0xF) << 8) | b[4]; kd = (b[5] << 4) | (b[6] >> 4); i = ((b[6] & 0xF) << 8) | b[7];
      }
      d.p_des = unpack(p, -kP, kP, 16);
      d.v_des = unpack(v, -d.v_max, d.v_max, 12);
      d.kp = unpack(kp, 0, kKp, 12);
      d.kd = unpack(kd, 0, kKd, 12);
      d.i_ff = unpack(i, -d.i_max, d.i_max, 12);
      d.last_cmd_us = gaitloop::board().now_us;
      ++d.commands;
    }
    reply(d);
  }
}

#ifdef _WIN32
#define API extern "C" __declspec(dllexport)
#else
#define API extern "C" __attribute__((visibility("default")))
#endif

// Per-side view of the firmware's state. Keep in step with gaitloop/firmware.py.
struct SideState {
  float percent_gait, percent_stance, toe_fsr, heel_fsr;
  float setpoint, ff_setpoint, torque_reading, filtered_torque, torque_offset;
  float step_duration, stance_duration, kf, kt, gearing;
  float motor_i_des, motor_kp, motor_kd;
  int32_t toe_stance, ground_strike, motor_enabled, drive_powered, timeout_count, controller;
  uint32_t commands;
  uint64_t command_age_us;
};

API int gaitloop_init(const char* sd_root, uint64_t start_us, float i_max, float v_max) {
  if (data) return -1;  // the firmware keeps static state: one instance per loaded library
  gaitloop::sd_root() = sd_root;
  gaitloop::board().now_us = start_us;
  ini_parser(config_info::config_to_send);
  // Function-local statics, as in ExoCode.ino. Zeroed storage matters: some
  // members (step and stance timers) are never given a starting value.
  static ExoData static_data(config_info::config_to_send);
  static Exo static_exo(&static_data);
  data = &static_data;
  exo = &static_exo;
  for (int s = 0; s < 2; ++s) {
    JointData& j = side(s).ankle;
    if (!j.is_used) return -2;
    drives[s].id = uint8_t(j.motor.id);
    drives[s].v3 = j.motor.motor_type == uint8_t(config_defs::motor::AK60v3);
    drives[s].i_max = i_max;
    drives[s].v_max = v_max;
    // As in ExoCode.ino's first pass through loop().
    j.motor.is_on = true;
    j.motor.kp = j.motor.kd = 0;
  }
  data->set_status(status_defs::messages::motor_start_up);
  return 0;
}

// Same entry point the Bluetooth board uses, so app commands follow the real path.
API void gaitloop_command(uint8_t command, uint8_t joint, const float* values, uint8_t n) {
  UART_msg_t m{};
  m.command = command;
  m.joint_id = joint;
  m.len = n;
  for (int i = 0; i < n; ++i) m.data[i] = values[i];
  UART_command_utils::handle_msg(UARTHandler::get_instance(), data, m);
}

API void gaitloop_set_controller(int s, uint8_t id, const float* params, int n) {
  ControllerData& c = side(s).ankle.controller;
  c.controller = id;
  for (int i = 0; i < n && i < controller_defs::max_parameters; ++i) c.parameters[i] = params[i];
}

API int gaitloop_set_controller_from_sd(int s, uint8_t id, uint8_t set) {
  JointData& j = side(s).ankle;
  j.controller.controller = id;
  return set_controller_params(uint8_t(j.id), id, set, data);
}

// Polls the superloop until one control tick runs or budget_us elapses.
// Returns the microseconds consumed, negated if no tick ran.
API int64_t gaitloop_tick(uint32_t budget_us, uint32_t poll_us) {
  auto& b = gaitloop::board();
  const uint64_t t0 = b.now_us;
  gaitloop::bus().rx.size() > 64 ? gaitloop::bus().rx.clear() : void();
  while (b.now_us - t0 < budget_us) {
    b.now_us += poll_us;
    if (exo->run()) return int64_t(b.now_us - t0);
  }
  return -int64_t(b.now_us - t0);
}

API uint64_t gaitloop_now() { return gaitloop::board().now_us; }
API void gaitloop_set_analog(int pin, int counts) {
  if (pin >= 0 && pin < gaitloop::kPins) gaitloop::board().analog[pin] = uint16_t(std::min(std::max(counts, 0), 4095));
}
API void gaitloop_set_bus_dead(int dead) { gaitloop::bus().dead = dead != 0; }
API void gaitloop_set_motor(int s, float p, float v, float i) { drives[s].p = p; drives[s].v = v; drives[s].i = i; }
API int gaitloop_status() { return data->get_status(); }
API int gaitloop_calibrating() {
  int n = 0;
  for (int s = 0; s < 2; ++s) {
    SideData& d = side(s);
    n += d.ankle.calibrate_torque_sensor || d.do_calibration_toe_fsr || d.do_calibration_heel_fsr ||
         d.do_calibration_refinement_toe_fsr || d.do_calibration_refinement_heel_fsr;
  }
  return n;
}

// Pins: left heel, left toe, left torque, right heel, right toe, right torque.
API void gaitloop_pins(int* out) {
  using namespace logic_micro_pins;
  const int p[6] = {int(fsr_sense_left_heel_pin),  int(fsr_sense_left_toe_pin),  int(torque_sensor_left[0]),
                    int(fsr_sense_right_heel_pin), int(fsr_sense_right_toe_pin), int(torque_sensor_right[0])};
  std::copy(p, p + 6, out);
}

// Signs that turn a joint-frame torque into the raw sensor and motor frames.
API void gaitloop_signs(int s, int* sensor, int* motor) {
  JointData& j = side(s).ankle;
  *sensor = j.flip_direction ? -1 : 1;
  *motor = j.motor.flip_direction ? -1 : 1;
}

API void gaitloop_get(int s, SideState* o) {
  SideData& d = side(s);
  JointData& j = d.ankle;
  const Drive& m = drives[s];
  *o = SideState{d.percent_gait, d.percent_stance, d.toe_fsr, d.heel_fsr,
                 j.controller.setpoint, j.controller.ff_setpoint, j.torque_reading,
                 j.controller.filtered_torque_reading, j.torque_offset_reading,
                 d.expected_step_duration, d.expected_stance_duration, j.controller.kf, j.motor.kt, j.motor.gearing,
                 m.powered ? m.i_ff : 0.0f, m.kp, m.kd,
                 d.toe_stance, d.ground_strike, j.motor.enabled, m.powered, int32_t(j.motor.timeout_count),
                 j.controller.controller, m.commands, gaitloop::board().now_us - m.last_cmd_us};
}

API int gaitloop_serial(char* out, int n) {
  auto& s = gaitloop::board().serial;
  int k = std::min<int>(n - 1, int(s.size()));
  std::memcpy(out, s.data(), size_t(k));
  out[k] = 0;
  s.clear();
  return k;
}
