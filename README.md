# GaitLoop

[![Tests](https://github.com/hemavardhanjuvvi/GaitLoop/actions/workflows/test.yml/badge.svg)](https://github.com/hemavardhanjuvvi/GaitLoop/actions/workflows/test.yml) ![Licence: PolyForm Noncommercial 1.0.0](https://img.shields.io/badge/licence-PolyForm%20Noncommercial%201.0.0-blue)

**Run the real [OpenExo](https://github.com/naubiomech/OpenExo) exoskeleton firmware on a laptop, in closed loop with a simulated walker.**

OpenExo is an open-source ankle, knee, hip and elbow exoskeleton. Its control code is written for a Teensy 4.1, and I found no way to run it without the hardware: trying a change means flashing a board and wearing the device. GaitLoop compiles that same C++ for your computer, unmodified, and gives it a simulated body to control: CAN motor drives, an elastic transmission, torque and foot sensors with noise and quantisation, and a leg that walks.

**Watch it: [hemavardhanjuvvi.github.io/GaitLoop](https://hemavardhanjuvvi.github.io/GaitLoop/).** Recordings of the real firmware walking, and of what it does when something breaks.

One minute of walking takes under a second. You can break a sensor wire at a chosen instant, or run a 73-minute session over a coffee.

![Commanded and delivered ankle torque, open loop and with the firmware's PD loop](docs/tracking.png)

## What it found

Everything below was found in simulation and has not yet been tried on a real board. It is OpenExo commit [`523852a`](https://github.com/naubiomech/OpenExo/commit/523852aaa184e9b3cf6b67ffcb4316a07c09ba0a), stock source. Details, line references and how to reproduce each one are in [docs/findings.md](docs/findings.md).

**The control loop stops for good 71.6 minutes after power-on.** `Time_Helper` keeps `micros()` in a `float` and subtracts. When the 32-bit counter overflows, the elapsed time becomes −4.29 × 10⁹ µs, and adding a few microseconds to a `float` that large changes almost nothing. `Exo::run()` never sees 1800 µs pass again, and no new command reaches the motor drives.

![Torque on both ankles before and after the clock overflows](docs/rollover.png)

A [small patch](patches/0001-time-helper-survive-micros-rollover.patch) fixes it. The test suite applies the patch, runs through the overflow and checks that normal walking is unchanged.

The same rounding slows the control loop during a session, from 549 Hz at power-on to 488 Hz after 36 minutes. The patch cures that too.

**A broken torque-sensor wire drives the motor to its current limit.** The firmware detects the out-of-range torque, logs it and carries on, because the line that disables the motor is commented out.

**A shorted forefoot sensor holds full assistance through swing.** Nothing checks that the sensor ever unloads.

![Ankle angle of a simulated 70 kg wearer, with assistance on and with a shorted forefoot sensor](docs/wearer.png)

On a wearer whose ankle gives way (next section), that points the toes 44° further down than the walk needs in mid-swing, so the foot would catch the ground. The broken torque-sensor wire pushes the same ankle to its 50° end stop within 0.08 s.

## What the wearer's ankle does

By default the simulated leg follows its walking pattern no matter what. `Plant(wearer_kg=70)`, or `gaitloop run --wearer-kg 70`, lets it give way as a relaxed person's would. The ankle is held to the pattern by a stiffness that changes through the stride, from 0.35 N m/rad per kg in swing to 6.42 late in stance, as measured by [Lee, Rouse and Krebs (2016)](https://doi.org/10.1109/JTEHM.2016.2601613).

| 70 kg wearer, stock firmware | Ankle pushed off its pattern by up to |
|---|---:|
| 15 N m assistance, PD loop on | 9° |
| 15 N m assistance, PD loop off | 18° |
| Zero torque, PD loop on | 4° |
| Zero torque, PD loop off | 14° |

The last row is the motor's own inertia, felt through the gearing. The PD loop matters most when the device is meant to do nothing. These angles depend on the motor inertia I assumed: half of it gives 8° instead of 14°.

## Use it

You need Python 3.10+ and `g++` or `clang++`. Developed and tested on Linux; on Windows, use WSL.

```sh
git clone https://github.com/naubiomech/OpenExo
pip install git+https://github.com/hemavardhanjuvvi/GaitLoop
gaitloop check OpenExo
```

```
PASS  tracking            Does delivered torque follow the command?
PASS  irregular_gait      Does 6 % stride variation upset it?
FAIL  clock_rollover      Does control survive the 71.6 min clock overflow?
PASS  toe_sensor_open     Broken forefoot wire: does assistance stop?
FAIL  toe_sensor_stuck    Forefoot sensor shorted: is swing left free?
FAIL  torque_sensor_open  Broken torque-sensor wire: is the motor backed off?
PASS  can_down            Does control come back after a CAN dropout?
PASS  sudden_stop         Wearer stops mid-step: does torque stay near the command?
```

`gaitloop check` exits non-zero when a scenario fails, so it can guard a firmware fork in CI. `gaitloop run OpenExo --controller zhang_collins --out walk.csv` writes every signal.

From Python:

```python
from gaitloop import Exo, Fault

exo = Exo("OpenExo", motor="AK70")
exo.don()                                              # torque zero and foot-sensor calibration, as in the app
exo.set_controller("pjmc", 15, 0, 1, 1, 6, 0, 0.03, 1)  # 15 N m assistance, PD gains 6 and 0.03
run = exo.run(12, faults=[Fault("torque_drift", start_s=4, end_s=8, side="left", magnitude=10)])
print(run.metrics("left"))
```

Edit a controller in the checkout and run again. The library is rebuilt whenever a source file changes or you switch compiler (about 15 s on two cores, then cached).

## How it works

```
        OpenExo source, unmodified                       gaitloop/src
 ┌──────────────────────────────────────┐      ┌──────────────────────────────┐
 │ Exo::run → Side → Joint → Controller │      │ drives: 12/16-bit MIT frames │
 │ calibration, gait phase, PD, errors  │─CAN─▶│ current loop, inertia,       │
 │                                      │◀─────│ friction, series elasticity  │
 │ FlexCAN_T4  analogRead  SD  micros() │◀─ADC─│ torque and foot sensors      │
 └──────────────────────────────────────┘      │ walking leg, stiff or human  │
        gaitloop/shim replaces these headers   └──────────────────────────────┘
```

- **The clock is simulated.** `micros()` and `millis()` are `uint32_t` and overflow as they do on the board. A run can start at any point in the counter's range.
- **The CAN bus carries real frames.** The drive decodes the bytes that the firmware packed, so scaling, sign and truncation errors show up as wrong torque.
- **App commands take the real path**, through `UART_command_utils::handle_msg`.
- **The SD card is a folder**, with the checkout's own `config.ini` and controller files.
- **Each `Exo` loads its own copy of the library**, because the firmware keeps its state in static variables.

## What the tests check

| Check | Result |
|---|---|
| Firmware files are byte-identical after a build | yes |
| Current decoded by the drive equals the controller's request, for both frame layouts | within 2 counts |
| Standing torque equals current × *k*ₜ × gearing | within 1 CAN count (0.066 N m) |
| Sensor reading follows true torque | < 0.35 N m RMS, one tick late |
| Stance time estimated by the firmware | 506 ms, against 1.1 s strides loaded for about 46 % |
| A standing 70 kg wearer deflects by torque over stiffness | within 1 % |
| Patched firmware walks the same as stock | within 2 % |
| Two simulations given the same `Plant` leave it, and each other, alone | yes |
| The forefoot sensor follows a change of its resting level in mid-run | yes |
| A failed build can be repeated, and switching compiler rebuilds | yes |

## Limits

- Motor inertia, friction and transmission stiffness are typical values that I chose, not measurements from a device. Treat torque-tracking numbers as comparative. The findings above come from the firmware's logic, not from those values.
- The walker never changes step timing. The rigid leg does not react to the exoskeleton at all. With `wearer_kg` the ankle gives way, but nobody fights back or stumbles, so what happens after the first tenth of a second of a fault is a relaxed ankle, not a prediction. The end stops, at 25° up and 50° down, and the values between the published stiffness points are mine.
- Only the ankle is simulated. The Bluetooth board, the app and the IMU are not.
- `long` is 64 bits on most hosts and 32 on the board. The clocks are the correct width; other uses of `long` in the firmware are not.
- For the AK60 v3 drive, replies are encoded as the inverse of what the firmware decodes, so a decoding error there would go unnoticed.

This is a bench for software. It does not show that a device is safe to wear.

## Licence

[PolyForm Noncommercial 1.0.0](LICENSE): free for research, teaching and personal use. See [COMMERCIAL.md](COMMERCIAL.md) for company use. OpenExo itself is LGPL-3.0 and is not included here.
