# Findings in OpenExo 523852a

All of these can be reproduced with an untouched checkout. They were found and tested in simulation; none has been tried on a real board yet. File references are to `ExoCode/src`.

## 1. Control stops permanently when `micros()` overflows

**Where:** `Time_Helper.cpp`, `tick()` and `peek()`; used by `Exo::run()` in `Exo.cpp`.

`tick()` stores the 32-bit `micros()` value in a `float` and returns `new_time - old_time`. At the overflow, 2³² µs = 71 min 35 s after power-on, that difference is about −4.29 × 10⁹.

`Exo::run()` accumulates it: `delta_t += t_helper->tick(context)`, and runs the control loop when `delta_t` reaches 1800 µs. `delta_t` is also a `float`. Near 4.29 × 10⁹ neighbouring `float` values are 256 µs apart or more, so adding the few microseconds of one pass rounds back to the same number. Late in the next cycle the clock's own steps become coarse enough for `delta_t` to climb a little, but the next overflow takes away another 4.29 × 10⁹. It never gets back to 1800. Worked through six overflows, that holds for every pass length tried up to 150 µs. With some longer passes, such as 200 or 500 µs, the loop returns for a few minutes more than an hour later and then stops again.

**Effect:** no sensor is read, no error check runs and no CAN frame is sent. No new command goes out, so a drive would hold its last current unless it has a CAN timeout of its own. The firmware does not show whether it does. App commands are not processed either, because `handler->poll()` is inside the same block. Resetting the board or cutting motor power ends it.

**Simulated evidence:**
- Powered on at zero and walked for 4400 s: the last control tick is at 4294.97 s.
- 0 ticks in the following 600 s, whether an idle pass of the superloop takes 5, 100 or 300 µs.

**Fix:** keep the timestamp as `uint32_t`. Unsigned subtraction gives the right answer across an overflow. See [`0001-time-helper-survive-micros-rollover.patch`](../patches/0001-time-helper-survive-micros-rollover.patch). With the patch, torque error across the overflow is 0.66 N m RMS, the same as before it.

Any session longer than 71 minutes from switching the board on is affected, whether or not a trial is running.

### The same `float` slows the loop long before that

A `float` has 24 significant bits, so the larger `micros()` gets, the coarser its steps. The loop waits for 1800 µs and can only see the next whole step:

| Time since power-on | Clock step | Loop period | Loop rate |
|---|---:|---:|---:|
| first minutes | ≤ 4 µs | 1820 µs | 549 Hz |
| 17.9 to 35.8 min | 128 µs | 1920 µs | 521 Hz |
| 35.8 to 71.6 min | 256 µs | 2048 µs | 488 Hz |

Joint velocity is computed with a fixed 1/500 s, so its error drifts from 9 % low to 2 % high during a session. Torque tracking does not suffer in the simulation. The patch keeps the rate constant.

## 2. A failed torque sensor is detected but not acted on

**Where:** `error_types.h`, `TorqueOutOfBoundsError`; `Joint.cpp`, `AnkleJoint::run_joint()`.

With the sensor line at 0 V the reading jumps to about 89 N m (the sign depends on the side). The PD loop then asks for as much opposite torque as the drive can give. `TorqueOutOfBoundsError::check()` fires at 60 N m, but `handle()` has `_data->motor.enabled = false` commented out, so the error is only logged and reported.

**Simulated evidence:** the drive sits at its 23.2 A limit for as long as the wire is open, which is 136 N m at the joint by the firmware's own constants (1.3 N m/A × 4.5). A simulated 70 kg wearer's ankle reaches 50° of plantarflexion 0.08 s after the wire breaks in mid-stance.

The disabling lines may have been commented out on purpose, for instance after false trips. A check that needs several consecutive out-of-range samples would separate noise from a broken wire.

## 3. A shorted forefoot sensor gives full assistance in swing

**Where:** `Controller.cpp`, `ProportionalJointMoment::calc_motor_cmd()`.

Assistance is proportional to the forefoot signal, which is capped at 1.2. A sensor stuck at full scale therefore commands about 19 N m for a 15 N m setting, continuously. An open circuit is benign: the signal reads zero and assistance stops.

With a 70 kg wearer whose ankle gives way (`Plant(wearer_kg=70)`), the ankle sits 44° below its pattern in mid-swing and touches its 50° end stop at every toe-off.

A limit on how long stance can last (the firmware already estimates stance time) would catch it.

## Smaller observations

- **The loop starts at up to 555 Hz, not 500.** `Exo::run()` starts a tick once 90 % of the period has passed and then restarts the count, so 1800 µs is the actual period when the loop is idle. With a 20 µs pass it runs at 549 Hz.
- **`kf` is never used.** `ProportionalJointMoment` adapts a feed-forward gain each step and computes `kf_cmd` from it, but the command sent to the motor uses `filtered_setpoint`. In assistance mode `kf` also falls straight to its 0.75 floor, because the set-point peak is tracked with `>` while assistance torque is negative. If the gain is wired back in, that needs fixing first.
- **Command quantisation is biased.** `_float_to_uint` truncates, so current is up to one count (0.011 A, 0.066 N m at the ankle with an AK70) too negative.
- **Case-sensitive filesystems.** Several includes differ in case from the file names, so the sources do not compile as they are on Linux. GaitLoop adds forwarding headers at build time.
