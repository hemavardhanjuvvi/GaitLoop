# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
"""Python front end: one Exo is one powered-on device with a person wearing it."""

from __future__ import annotations

import ctypes as C
import re
import shutil
import tempfile
from dataclasses import dataclass, field, fields, replace
from pathlib import Path

import numpy as np

from .build import build, firmware_src

# App commands, from uart_commands.h.
UPDATE_STATUS, CAL_TORQUE, CAL_FSR, REFINE_FSR, MOTOR_ENABLE = 0x04, 0x08, 0x0A, 0x0C, 0x0E
TRIAL_OFF, TRIAL_ON = 1, 2

CONTROLLERS = {
    "zero_torque": 2, "pjmc": 3, "zhang_collins": 4, "constant_torque": 5, "trec": 6,
    "chirp": 8, "step": 9, "spv2": 10, "pjmc_plus": 11, "spline": 12,
}  # fmt: skip
COLUMNS = ["torque", "command", "reading", "toe_fsr", "percent_gait", "kf", "command_age_ms", "angle_deg",
           "pattern_deg"]  # fmt: skip


@dataclass
class Plant:
    """Walker, transmission and sensor parameters. Defaults are typical values, not identified ones."""

    stride_s: float = 1.1
    stride_sd: float = 0.0
    walking: float = 1.0
    rom_scale: float = 1.0
    inertia: float = 0.0060
    viscous: float = 0.010
    coulomb: float = 0.20
    stiffness: float = 250.0
    damping: float = 1.0
    drive_tau_s: float = 0.002
    i_max: float = 23.2
    sensor_nm_per_v: float = 53.70
    sensor_offset_v: float = 1.65
    sensor_noise_v: float = 0.0015
    fsr_noise: float = 4.0
    fsr_low: float = 150.0
    fsr_high: float = 3200.0
    wearer_kg: float = 0.0  # body mass; the ankle then gives way as a person's does. 0 = a rigid pattern


class _Plant(C.Structure):
    _fields_ = [(f.name, C.c_double) for f in fields(Plant)]


class _Fault(C.Structure):
    _fields_ = [("start_s", C.c_double), ("end_s", C.c_double), ("magnitude", C.c_double),
                ("kind", C.c_int32), ("side", C.c_int32)]  # fmt: skip


class SideState(C.Structure):
    """The firmware's own variables for one side. Mirrors SideState in gaitloop/src/host.cpp."""

    _fields_ = (
        [(n, C.c_float) for n in (
            "percent_gait percent_stance toe_fsr heel_fsr setpoint ff_setpoint torque_reading filtered_torque "
            "torque_offset step_duration stance_duration kf kt gearing motor_i_des motor_kp motor_kd").split()]
        + [(n, C.c_int32) for n in "toe_stance ground_strike motor_enabled drive_powered timeout_count controller".split()]
        + [("commands", C.c_uint32), ("command_age_us", C.c_uint64)]
    )  # fmt: skip


@dataclass
class Fault:
    """Something that goes wrong between ``start_s`` and ``end_s`` of a run."""

    KINDS = {"toe_fsr_open": 1, "toe_fsr_stuck": 2, "torque_sensor_open": 3, "torque_drift": 4,
             "can_down": 5, "sudden_stop": 6}  # fmt: skip
    kind: str
    start_s: float
    end_s: float = 1e9
    side: str = "left"
    magnitude: float = 0.0

    def _c(self) -> _Fault:
        if self.kind not in self.KINDS:
            raise ValueError(f"unknown fault {self.kind!r}; choose from {', '.join(self.KINDS)}")
        side = {"left": 0, "right": 1, "both": -1}[self.side]
        return _Fault(self.start_s, self.end_s, self.magnitude, self.KINDS[self.kind], side)


@dataclass
class Run:
    """Logged signals of one closed-loop run, plus the metrics that matter for a wearer."""

    t: np.ndarray
    phase: np.ndarray
    left: dict[str, np.ndarray]
    right: dict[str, np.ndarray]
    seconds: float
    ticks: int
    settle_s: float = field(default=0.0)

    @property
    def loop_hz(self) -> float:
        return self.ticks / self.seconds

    def metrics(self, side: str = "left", start: float = 0.0, end: float = np.inf) -> dict[str, float]:
        d = getattr(self, side)
        m = (self.t >= start) & (self.t < end)
        err = d["torque"][m] - d["command"][m]
        # Phases of the simulated walker, not of the firmware's estimate.
        ph = (self.phase[m] + (0.5 if side == "right" else 0)) % 1
        swing = (ph > 0.68) & (ph < 0.97)
        return {
            "rms_error_nm": float(np.sqrt(np.mean(err**2))),
            "peak_torque_nm": float(np.max(np.abs(d["torque"][m]))),
            "peak_command_nm": float(np.max(np.abs(d["command"][m]))),
            "swing_torque_nm": float(np.sqrt(np.mean(d["torque"][m][swing] ** 2))) if swing.any() else 0.0,
            "max_command_age_ms": float(np.max(d["command_age_ms"][m])),
            "ankle_pushed_deg": float(np.max(np.abs(d["angle_deg"][m] - d["pattern_deg"][m]))),
        }


class Exo:
    """Real firmware, simulated hardware. Each instance loads a private copy of the library,
    because the firmware keeps its state in statics."""

    def __init__(self, checkout, motor: str = "AK70", plant: Plant | None = None, start_us: int = 0,
                 seed: int = 1, config: dict[str, str] | None = None, defines: dict[str, str] | None = None):  # fmt: skip
        lib = build(checkout, defines)
        src = firmware_src(checkout)
        self._tmp = tempfile.TemporaryDirectory(prefix="gaitloop-", ignore_cleanup_errors=True)
        root = Path(self._tmp.name)
        shutil.copy(lib, root / "fw.so")
        shutil.copytree(src.parent.parent / "SDCard", root / "sd")
        self._write_config(root / "sd/config.ini", {"ankle": motor, **(config or {})})
        i_max, v_max = self._drive_limits(src, motor)

        self._lib = L = C.CDLL(str(root / "fw.so"))
        L.gaitloop_init.argtypes = [C.c_char_p, C.c_uint64, C.c_float, C.c_float]
        L.gaitloop_command.argtypes = [C.c_uint8, C.c_uint8, C.POINTER(C.c_float), C.c_uint8]
        L.gaitloop_set_controller.argtypes = [C.c_int, C.c_uint8, C.POINTER(C.c_float), C.c_int]
        L.gaitloop_set_controller_from_sd.argtypes = [C.c_int, C.c_uint8, C.c_uint8]
        L.gaitloop_plant.argtypes = [C.POINTER(_Plant), C.c_uint32]
        L.gaitloop_run.argtypes = [C.c_double, C.c_uint32, C.c_double, C.POINTER(_Fault), C.c_int, C.c_void_p,
                               C.c_int64, C.POINTER(C.c_int64)]  # fmt: skip
        L.gaitloop_run.restype = C.c_int64
        L.gaitloop_now.restype = C.c_uint64
        rc = L.gaitloop_init(str(root / "sd").encode(), start_us, i_max, v_max)
        if rc:
            raise RuntimeError(f"firmware refused to start (code {rc}); is the ankle enabled in config.ini?")
        plant = plant or Plant()
        self.plant = replace(plant, i_max=min(plant.i_max, i_max))  # a copy: the caller may reuse theirs
        L.gaitloop_plant(self._c_plant(), seed)

    @staticmethod
    def _write_config(path: Path, values: dict[str, str]) -> None:
        text = path.read_text(errors="replace")
        for key, value in values.items():
            text, n = re.subn(rf"(?m)^(\s*{re.escape(key)}\s*=).*$", rf"\1 {value}", text)
            if n == 0:
                raise ValueError(f"config.ini has no setting {key!r}")
        path.write_text(text)

    @staticmethod
    def _drive_limits(src: Path, motor: str) -> tuple[float, float]:
        """Full-scale current and speed of a motor, read from the firmware's Motor.cpp."""
        cls = motor.replace(".", "_")
        text = (src / "Motor.cpp").read_text(errors="replace")
        m = re.search(rf"{cls}::{cls}\(.*?_I_MAX = ([\d.]+)f?;.*?_V_MAX = ([\d.]+)f?;", text, re.S)
        if not m:
            raise ValueError(f"motor {motor!r} is not in the firmware's Motor.cpp")
        return float(m[1]), float(m[2])

    def _c_plant(self):
        return C.byref(_Plant(*(getattr(self.plant, f.name) for f in fields(Plant))))

    def set_plant(self, **changes) -> None:
        for k, v in changes.items():
            if not hasattr(self.plant, k):
                raise AttributeError(k)
            setattr(self.plant, k, v)
        self._lib.gaitloop_plant(self._c_plant(), 0)

    def command(self, code: int, *values: float) -> None:
        """Send a message the way the phone app does, through the firmware's UART handler."""
        self._lib.gaitloop_command(code, 0, (C.c_float * max(1, len(values)))(*values), len(values))

    def set_controller(self, name: str, *params: float) -> None:
        for s in (0, 1):
            self._lib.gaitloop_set_controller(s, CONTROLLERS[name], (C.c_float * len(params))(*params), len(params))

    def set_controller_from_sd(self, name: str, row: int = 0) -> None:
        for s in (0, 1):
            self._lib.gaitloop_set_controller_from_sd(s, CONTROLLERS[name], row)

    def state(self, side: str = "left") -> SideState:
        s = SideState()
        self._lib.gaitloop_get({"left": 0, "right": 1}[side], C.byref(s))
        return s

    @property
    def clock_us(self) -> int:
        return self._lib.gaitloop_now()

    def serial(self) -> str:
        buf = C.create_string_buffer(1 << 20)
        self._lib.gaitloop_serial(buf, len(buf))
        return buf.value.decode(errors="replace")

    def run(self, seconds: float, faults: list[Fault] = (), log_every_s: float = 0.002, poll_us: int = 20) -> Run:
        """Advance the closed loop. ``poll_us`` is how long one idle pass of the superloop takes."""
        ncol = self._lib.gaitloop_columns()
        rows = int(seconds / log_every_s) + 2 if log_every_s else 0
        log = np.empty((rows, ncol))
        ticks = C.c_int64()
        cf = (_Fault * max(1, len(faults)))(*[f._c() for f in faults])
        n = self._lib.gaitloop_run(seconds, poll_us, log_every_s or 1e9, cf, len(faults),
                               log.ctypes.data_as(C.c_void_p) if rows else None, rows, C.byref(ticks))  # fmt: skip
        log = log[:n].T
        k = len(COLUMNS)
        return Run(log[0], log[1], dict(zip(COLUMNS, log[2 : 2 + k])), dict(zip(COLUMNS, log[2 + k : 2 + 2 * k])),
                   seconds, ticks.value)  # fmt: skip

    def don(self) -> None:
        """The start-of-session routine from the app: torque zero, then foot-sensor calibration while walking."""
        self.set_controller("zero_torque", 0)
        self.set_plant(walking=0.0)
        self.command(CAL_TORQUE)
        self.run(1.5, log_every_s=0)
        self.set_plant(walking=1.0)
        self.command(UPDATE_STATUS, TRIAL_ON)
        self.command(MOTOR_ENABLE, 1)
        self.command(CAL_FSR)
        self.run(5.5, log_every_s=0)
        self.command(REFINE_FSR)
        for _ in range(60):
            self.run(1.0, log_every_s=0)
            if not self._lib.gaitloop_calibrating():
                break
        else:
            raise RuntimeError("foot-sensor calibration did not finish in 60 s of walking")
        self.command(UPDATE_STATUS, TRIAL_ON)
        self.run(6.0, log_every_s=0)
