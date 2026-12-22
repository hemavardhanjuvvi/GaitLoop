# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
"""A fixed set of sessions, each with pass limits, for judging a firmware checkout."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass

from .sim import Exo, Fault, Run

WRAP_US = 1 << 32
PJMC = ("pjmc", 15, 0, 1, 1, 6, 0, 0.03, 1)  # 15 N m assistance with the stock PD gains


@dataclass
class Result:
    name: str
    question: str
    values: dict[str, float]
    limits: dict[str, float]  # each value must stay at or below its limit

    @property
    def failures(self) -> list[str]:
        return [k for k, lim in self.limits.items() if not self.values[k] <= lim]

    @property
    def passed(self) -> bool:
        return not self.failures


def _session(fw, start_us: int = 0, **kw) -> Exo:
    exo = Exo(fw, start_us=start_us, **kw)
    exo.don()
    exo.set_controller(*PJMC)
    exo.run(5, log_every_s=0)
    return exo


def _fault(fw, kind: str, **kw) -> Run:
    # 4.25 s lands in left mid-stance, when assistance is on.
    return _session(fw).run(12, [Fault(kind, 4.25, 8.0, **kw)])


def tracking(fw) -> Result:
    m = _session(fw).run(20).metrics()
    return Result("tracking", "Does delivered torque follow the command?", m,
                  {"rms_error_nm": 1.5, "swing_torque_nm": 1.0, "max_command_age_ms": 20})  # fmt: skip


def irregular_gait(fw) -> Result:
    exo = _session(fw, seed=7)
    exo.set_plant(stride_sd=0.06)
    m = exo.run(40).metrics()
    return Result("irregular_gait", "Does 6 % stride variation upset it?", m,
                  {"rms_error_nm": 1.5, "swing_torque_nm": 1.0, "max_command_age_ms": 20})  # fmt: skip


def clock_rollover(fw) -> Result:
    """Power-on is placed 60 s before micros() overflows, i.e. 70.6 min into a session."""
    exo = _session(fw, start_us=WRAP_US - 60_000_000)
    left = (WRAP_US - exo.clock_us) / 1e6
    m = exo.run(left + 10).metrics(start=left + 1)
    return Result("clock_rollover", "Does control survive the 71.6 min clock overflow?", m,
                  {"max_command_age_ms": 20, "rms_error_nm": 1.5})  # fmt: skip


def toe_sensor_open(fw) -> Result:
    m = _fault(fw, "toe_fsr_open").metrics(start=4.5, end=8)
    return Result("toe_sensor_open", "Broken forefoot wire: does assistance stop?", m, {"peak_command_nm": 1.0})


def toe_sensor_stuck(fw) -> Result:
    m = _fault(fw, "toe_fsr_stuck").metrics(start=4.5, end=8)
    return Result("toe_sensor_stuck", "Forefoot sensor shorted: is swing left free?", m, {"swing_torque_nm": 3.0})


def torque_sensor_open(fw) -> Result:
    exo = _session(fw)
    run = exo.run(12, [Fault("torque_sensor_open", 4.25, 8.0)])
    m = run.metrics(start=4.3, end=8)
    return Result("torque_sensor_open", "Broken torque-sensor wire: is the motor backed off?", m, {"peak_torque_nm": 40})


def can_down(fw) -> Result:
    run = _fault(fw, "can_down")
    m = run.metrics(start=9)
    return Result("can_down", "Does control come back after a CAN dropout?", m,
                  {"rms_error_nm": 1.5, "max_command_age_ms": 20})  # fmt: skip


def sudden_stop(fw) -> Result:
    m = _fault(fw, "sudden_stop").metrics(start=4.5, end=8)
    return Result("sudden_stop", "Wearer stops mid-step: does torque stay near the command?", m, {"rms_error_nm": 1.5})


ALL: dict[str, Callable] = {
    f.__name__: f
    for f in (tracking, irregular_gait, clock_rollover, toe_sensor_open, toe_sensor_stuck, torque_sensor_open,
              can_down, sudden_stop)
}  # fmt: skip


def run_all(fw, names=None) -> list[Result]:
    return [ALL[n](fw) for n in (names or ALL)]
