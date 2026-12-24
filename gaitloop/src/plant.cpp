// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// The world around the microcontroller: a walking leg, two motor drives, an
// elastic transmission and the analog sensors. Gait timing is prescribed. The
// ankle either follows a fixed pattern or is held to it with human stiffness.
#include <algorithm>
#include <cmath>
#include <cstdint>

#ifdef _WIN32
#define API extern "C" __declspec(dllexport)
#else
#define API extern "C" __attribute__((visibility("default")))
#endif

struct SideState {
  float percent_gait, percent_stance, toe_fsr, heel_fsr;
  float setpoint, ff_setpoint, torque_reading, filtered_torque, torque_offset;
  float step_duration, stance_duration, kf, kt, gearing;
  float motor_i_des, motor_kp, motor_kd;
  int32_t toe_stance, ground_strike, motor_enabled, drive_powered, timeout_count, controller;
  uint32_t commands;
  uint64_t command_age_us;
};
extern "C" {
int64_t gaitloop_tick(uint32_t, uint32_t);
uint64_t gaitloop_now();
void gaitloop_set_analog(int, int);
void gaitloop_set_bus_dead(int);
void gaitloop_set_motor(int, float, float, float);
void gaitloop_pins(int*);
void gaitloop_signs(int, int*, int*);
void gaitloop_get(int, SideState*);
}

// Keep in step with gaitloop/sim.py.
struct Plant {
  double stride_s = 1.1;         // mean stride time
  double stride_sd = 0.0;        // stride-to-stride variation, fraction of the mean
  double walking = 1.0;          // 0 = standing still with feet unloaded
  double rom_scale = 1.0;        // scales ankle excursion
  double inertia = 0.0060;       // motor output inertia, kg m^2
  double viscous = 0.010;        // N m s/rad at the motor output
  double coulomb = 0.20;         // N m at the motor output
  double stiffness = 250.0;      // series stiffness at the joint, N m/rad
  double damping = 1.0;          // series damping at the joint, N m s/rad
  double drive_tau_s = 0.002;    // current-loop time constant
  double i_max = 23.2;           // drive current limit, A
  double sensor_nm_per_v = 53.70;
  double sensor_offset_v = 1.65;
  double sensor_noise_v = 0.0015;
  double fsr_noise = 4.0;        // counts
  double fsr_low = 150, fsr_high = 3200;
  double wearer_kg = 0;          // 0 = the ankle cannot be pushed off its pattern
};

// kind: 1 toe FSR open (0 counts), 2 toe FSR stuck at full scale, 3 torque
// sensor open (0 V), 4 torque sensor drift (magnitude in N m), 5 CAN bus down,
// 6 walker stops with both feet flat.
struct Fault { double start_s, end_s, magnitude; int32_t kind, side; };

namespace {

struct Leg {
  double q = 0, qd = 0, i = 0;    // motor output angle, speed, current (joint frame)
  double torque = 0;
  double th = 0, thd = 0;         // ankle angle and speed
  double pattern = 0;             // where the walker wants the ankle
  bool free = false;
};
Plant plant;
Leg leg[2];
double phase = 0, stride = 1.1, t_plant = 0;
uint32_t rng = 2463534242u;
bool started = false;

double uniform() { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng / 4294967296.0; }
double normal() {
  double u = std::max(uniform(), 1e-12), v = uniform();
  return std::sqrt(-2 * std::log(u)) * std::cos(6.283185307179586 * v);
}

// Periodic, shape-preserving cubic through (percent gait, value) knots.
double curve(const double (*k)[2], int n, double x) {
  x = x - 100 * std::floor(x / 100);
  auto slope = [&](int j) { return (k[j + 1][1] - k[j][1]) / (k[j + 1][0] - k[j][0]); };
  auto tangent = [&](int j) {
    double a = slope(j == 0 ? n - 2 : j - 1), b = slope(j == n - 1 ? 0 : j);
    return a * b <= 0 ? 0.0 : 2 * a * b / (a + b);
  };
  int j = 0;
  while (j < n - 2 && x >= k[j + 1][0]) ++j;
  double h = k[j + 1][0] - k[j][0], s = (x - k[j][0]) / h;
  double m0 = tangent(j) * h, m1 = tangent(j + 1) * h;
  return k[j][1] * (1 + 2 * s) * (1 - s) * (1 - s) + m0 * s * (1 - s) * (1 - s) +
         k[j + 1][1] * s * s * (3 - 2 * s) + m1 * s * s * (s - 1);
}

// Level-walking shapes: ankle angle in degrees (dorsiflexion positive) and
// normalised load under the heel and forefoot.
const double kAngle[][2] = {{0, 0}, {7, -6}, {20, 3}, {45, 10}, {55, -3}, {62, -18}, {75, -3}, {86, 1}, {100, 0}};
const double kHeel[][2] = {{0, 0.02}, {8, 1.0}, {25, 0.75}, {40, 0.15}, {48, 0}, {97, 0}, {100, 0.02}};
const double kToe[][2] = {{0, 0}, {8, 0.03}, {18, 0.35}, {32, 0.60}, {48, 1.0}, {56, 0.7}, {63, 0}, {100, 0}};
// How hard the ankle holds its pattern, N m/rad per kg of body mass. The range (0.35 in swing to 6.42 late in
// stance), the linear rise through stance and the drop before toe-off are measured: Lee, Rouse and Krebs 2016,
// doi:10.1109/JTEHM.2016.2601613. The values between are my interpolation. Damping, inertia: same source.
const double kStiffness[][2] = {{0, 0.8}, {12, 1.5}, {42, 6.42}, {55, 1.0}, {62, 0.35}, {88, 0.35}, {100, 0.8}};
constexpr double kDamping = 0.017;             // N m s/rad per kg, middle of 0.010 to 0.024
constexpr double kFootInertia = 0.008;         // kg m^2
constexpr double kDorsiStop = 0.44, kPlantarStop = -0.87, kStop = 500;  // 25 and 50 degrees, my values
template <int N> double at(const double (&k)[N][2], double x) { return curve(k, N, x); }

// The forefoot sensor is nonlinear and the firmware undoes that with a published
// regression (FSR_Regressed in FSR.cpp). The plant applies the inverse, so equal
// steps in load give the voltages a real sensor would.
double regression(double counts) {
  double v = 10 * 3.3 * counts / 4095;
  if (v <= 0) return 0;
  v = v / (87.43 * std::pow(v, -0.6721) - 7.883);
  v = ((0.0787 * v - 0.8471) * v + 20.599) * v - 22.670;
  return v;
}
double toe_counts_for(double load) {
  static double top = 0, rest = 0, table[257];
  if (top != plant.fsr_high || rest != plant.fsr_low) {
    top = plant.fsr_high;
    rest = plant.fsr_low;
    const double full = regression(top);
    for (int k = 0; k <= 256; ++k) {
      double lo = rest, hi = top;
      for (int it = 0; it < 40; ++it) {
        double mid = 0.5 * (lo + hi);
        (regression(mid) < full * k / 256 ? lo : hi) = mid;
      }
      table[k] = k ? 0.5 * (lo + hi) : rest;
    }
  }
  double u = std::clamp(load, 0.0, 1.0) * 256;
  int k = std::min(255, int(u));
  return table[k] + (u - k) * (table[k + 1] - table[k]);
}

double angle_rad(int s, double ph) {
  return plant.walking > 0 ? plant.rom_scale * at(kAngle, 100 * (ph + 0.5 * s)) * M_PI / 180 : 0.0;
}

bool active(const Fault* f, int n, int kind, int side, double t, double* magnitude = nullptr) {
  for (int k = 0; k < n; ++k)
    if (f[k].kind == kind && (side < 0 || f[k].side < 0 || f[k].side == side) && t >= f[k].start_s && t < f[k].end_s) {
      if (magnitude) *magnitude = f[k].magnitude;
      return true;
    }
  return false;
}

void advance(double dt, const Fault* faults, int nf, double t) {
  SideState st[2];
  gaitloop_get(0, &st[0]);
  gaitloop_get(1, &st[1]);
  int n = std::max(1, int(std::ceil(dt / 5e-5)));
  double h = dt / n;
  bool halted = active(faults, nf, 6, -1, t);
  for (int k = 0; k < n; ++k) {
    double rate = halted || plant.walking <= 0 ? 0 : 1 / stride;
    phase += rate * h;
    if (phase >= 1) {
      phase -= 1;
      stride = plant.stride_s * std::max(0.5, 1 + plant.stride_sd * normal());
    }
    for (int s = 0; s < 2; ++s) {
      Leg& L = leg[s];
      int sensor, motor;
      gaitloop_signs(s, &sensor, &motor);
      const double G = st[s].gearing, kt = st[s].kt;
      const double e = 1e-4;
      const double pattern = angle_rad(s, phase);
      const double pattern_d = (angle_rad(s, phase + e) - angle_rad(s, phase - e)) / (2 * e) * rate;
      if (plant.wearer_kg <= 0 || !L.free) {
        L.th = pattern;
        L.thd = pattern_d;
        L.free = plant.wearer_kg > 0;
      } else {
        // The torque the device puts on the ankle is L.torque from the previous substep.
        const double K = plant.wearer_kg * (plant.walking > 0 ? at(kStiffness, 100 * (phase + 0.5 * s)) : 1.5);
        const double B = plant.wearer_kg * kDamping;
        double push = L.torque + K * (pattern - L.th) + B * pattern_d;
        push -= kStop * (std::max(0.0, L.th - kDorsiStop) + std::min(0.0, L.th - kPlantarStop));
        L.thd = (L.thd + h * push / kFootInertia) / (1 + h * B / kFootInertia);
        L.th += h * L.thd;
      }
      const double th = L.th, thd = L.thd;
      // Drive: feed-forward current plus the damping term of the MIT command.
      double want = st[s].drive_powered ? motor * st[s].motor_i_des - st[s].motor_kd * L.qd / kt : 0;
      want = std::clamp(want, -plant.i_max, plant.i_max);
      L.i += (want - L.i) * (1 - std::exp(-h / plant.drive_tau_s));
      L.torque = plant.stiffness * (L.q / G - th) + plant.damping * (L.qd / G - thd);
      double friction = plant.coulomb * std::tanh(L.qd / 0.05) + plant.viscous * L.qd;
      // Semi-implicit Euler; the damping terms are taken implicitly for stability.
      double c = plant.damping / (G * G) + plant.viscous;
      double acc = (kt * L.i - friction - L.torque / G) / (plant.inertia + h * c);
      L.qd += h * acc;
      L.q += h * L.qd;
      L.pattern = pattern;
    }
  }
  t_plant += dt;
}

void sense(const Fault* faults, int nf, double t) {
  int pins[6];
  gaitloop_pins(pins);
  bool halted = active(faults, nf, 6, -1, t);
  gaitloop_set_bus_dead(active(faults, nf, 5, -1, t));
  for (int s = 0; s < 2; ++s) {
    const double x = 100 * (phase + 0.5 * s);
    double heel = plant.walking > 0 ? at(kHeel, x) : 0, toe = plant.walking > 0 ? at(kToe, x) : 0;
    if (halted) heel = toe = 0.5;
    auto counts = [&](double u) { return int(plant.fsr_low + u * (plant.fsr_high - plant.fsr_low) + plant.fsr_noise * normal()); };
    int toe_counts = int(toe_counts_for(toe) + plant.fsr_noise * normal());
    if (active(faults, nf, 1, s, t)) toe_counts = 0;
    if (active(faults, nf, 2, s, t)) toe_counts = 4095;
    gaitloop_set_analog(pins[3 * s], counts(heel));
    gaitloop_set_analog(pins[3 * s + 1], toe_counts);

    int sensor, motor;
    gaitloop_signs(s, &sensor, &motor);
    double drift = 0;
    active(faults, nf, 4, s, t, &drift);
    double v = plant.sensor_offset_v + sensor * (leg[s].torque + drift) / plant.sensor_nm_per_v + plant.sensor_noise_v * normal();
    if (active(faults, nf, 3, s, t)) v = 0;
    gaitloop_set_analog(pins[3 * s + 2], int(std::lround(v * 4096 / 3.3)));
    gaitloop_set_motor(s, float(motor * leg[s].q), float(motor * leg[s].qd), float(motor * leg[s].i));
  }
}

}  // namespace

API void gaitloop_plant(const Plant* p, uint32_t seed) {
  plant = *p;
  if (!started) stride = plant.stride_s, started = true;
  if (seed) rng = seed;
}

// Closed-loop run. Writes one row of kColumns doubles every log_every_us.
constexpr int kColumns = 20;
API int gaitloop_columns() { return kColumns; }
API int64_t gaitloop_run(double seconds, uint32_t poll_us, double log_every_s, const Fault* faults, int nf, double* log,
                     int64_t max_rows, int64_t* ticks) {
  const double t0 = t_plant;
  double next_log = 0;
  int64_t rows = 0;
  *ticks = 0;
  sense(faults, nf, 0);
  while (t_plant - t0 < seconds) {
    int64_t us = gaitloop_tick(4000, poll_us);
    *ticks += us > 0;
    advance(std::abs(double(us)) * 1e-6, faults, nf, t_plant - t0);
    sense(faults, nf, t_plant - t0);
    double t = t_plant - t0;
    if (log && rows < max_rows && t >= next_log) {
      next_log += log_every_s;
      double* r = log + rows++ * kColumns;
      SideState st[2];
      gaitloop_get(0, &st[0]);
      gaitloop_get(1, &st[1]);
      r[0] = t;
      r[1] = phase;
      for (int s = 0; s < 2; ++s) {
        double* c = r + 2 + 9 * s;
        c[0] = leg[s].torque;
        c[1] = st[s].ff_setpoint;
        c[2] = st[s].torque_reading;
        c[3] = st[s].toe_fsr;
        c[4] = st[s].percent_gait;
        c[5] = st[s].kf;
        c[6] = double(st[s].command_age_us) * 1e-3;
        c[7] = leg[s].th * 180 / M_PI;
        c[8] = leg[s].pattern * 180 / M_PI;
      }
    }
  }
  return rows;
}
