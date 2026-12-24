# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
"""Needs an OpenExo checkout: OPENEXO=/path/to/OpenExo pytest"""

import os
import re
import shutil
import subprocess
from pathlib import Path

import numpy as np
import pytest

from gaitloop import BuildError, Exo, Fault, build
from gaitloop.scenarios import PJMC, WRAP_US, run_all
from gaitloop.sim import Plant

FW = os.environ.get("OPENEXO")
pytestmark = pytest.mark.skipif(not FW, reason="set OPENEXO to an OpenExo checkout")
PATCH = Path(__file__).parent.parent / "patches/0001-time-helper-survive-micros-rollover.patch"


@pytest.fixture(scope="session")
def patched(tmp_path_factory):
    dst = tmp_path_factory.mktemp("fw") / "OpenExo"
    shutil.copytree(FW, dst, ignore=shutil.ignore_patterns(".git", "html", "latex"))
    subprocess.run(["git", "apply", str(PATCH)], cwd=dst, check=True)
    return dst


def walking(fw=FW, controller=PJMC, **kw):
    exo = Exo(fw, **kw)
    exo.don()
    exo.set_controller(*controller)
    exo.run(5, log_every_s=0)
    return exo


def test_firmware_is_compiled_unmodified():
    before = {p: p.read_bytes() for p in Path(FW, "ExoCode/src").iterdir()}
    build(FW)
    assert before == {p: p.read_bytes() for p in Path(FW, "ExoCode/src").iterdir()}


def test_donning_calibrates_sensors():
    exo = Exo(FW)
    exo.don()
    s = exo.state()
    assert s.torque_offset == pytest.approx(1.65, abs=0.002)
    assert s.step_duration == pytest.approx(1100, abs=5)
    # The forefoot curve is above the 15-25 % contact band for about 46 % of the stride.
    assert 450 < s.stance_duration < 560


def test_can_frame_round_trip():
    """What the drive decodes must equal what the controller asked for, at both packings."""
    for motor in ("AK70", "AK60v3"):
        exo = walking(motor=motor)
        for side in ("left", "right"):
            hits = 0
            for _ in range(200):
                exo.run(0.005, log_every_s=0)
                s = exo.state(side)
                sign = -1 if side == "right" else 1  # config.ini flips the right motor
                want = sign * s.setpoint / s.gearing / s.kt
                hits += abs(want) > 1
                assert s.motor_i_des == pytest.approx(np.clip(want, -23.2, 23.2), abs=2 * 23.2 / 4095 + 1e-3)
            assert hits > 10


def test_sensor_reading_matches_true_torque():
    r = walking().run(5)
    # One ADC count is 0.043 N m; noise adds 0.08 N m; the firmware reads one tick late.
    for d in (r.left, r.right):
        assert np.sqrt(np.mean((d["reading"][1:] - d["torque"][:-1]) ** 2)) < 0.35


def test_static_torque_balance():
    """Standing still, joint torque must equal current x kt x gearing minus friction."""
    exo = Exo(FW, plant=Plant(coulomb=0.0, viscous=0.01))
    exo.don()
    exo.set_plant(walking=0.0)
    # Resistance swing set-point: a constant 5 N m, open loop.
    exo.set_controller("pjmc", 0, 5, 1, 0, 0, 0, 0, 1)
    exo.run(3, log_every_s=0)
    r = exo.run(1)
    # The firmware truncates current to a 12-bit field, so it can be one step low.
    step = 2 * 23.2 / 4095 * 1.3 * 4.5
    for d in (r.left, r.right):
        assert np.mean(d["torque"]) == pytest.approx(5.0, abs=1.05 * step)


def test_left_and_right_agree():
    r = walking().run(20)
    a, b = r.metrics("left"), r.metrics("right")
    assert a["rms_error_nm"] == pytest.approx(b["rms_error_nm"], rel=0.1)


def test_runs_are_reproducible():
    a, b = walking(seed=3).run(3), walking(seed=3).run(3)
    assert np.array_equal(a.left["torque"], b.left["torque"])


def test_plant_step_is_converged():
    """Halving the superloop poll time changes sampling, so compare the outcome, not the trace."""
    a = walking().run(10, poll_us=20).metrics()
    b = walking().run(10, poll_us=10).metrics()
    assert a["rms_error_nm"] == pytest.approx(b["rms_error_nm"], rel=0.05)


def test_control_stops_for_good_after_micros_rollover():
    exo = Exo(FW, start_us=WRAP_US - 60_000_000)
    exo.don()
    exo.set_controller(*PJMC)
    exo.run((WRAP_US - exo.clock_us) / 1e6 + 0.1, log_every_s=0)
    held = exo.state()
    assert exo.run(120, log_every_s=0).ticks == 0
    later = exo.state()
    assert later.commands == held.commands
    assert later.motor_i_des == held.motor_i_des and later.drive_powered


@pytest.mark.parametrize("minute,step_us", [(0, None), (20, 1920), (40, 2048), (68, 2048)])
def test_loop_slows_as_the_float_clock_coarsens(patched, minute, step_us):
    """A float holds 24 bits, so micros() moves in steps of 128 us after 17.9 min and 256 us after
    35.8 min. The loop waits for 1800 us and can only see the next whole step."""
    stock = walking(start_us=int(minute * 60e6)).run(20)
    fixed = walking(patched, start_us=int(minute * 60e6)).run(20)
    assert fixed.loop_hz == pytest.approx(549.5, rel=2e-3)
    assert stock.loop_hz == pytest.approx(1e6 / step_us if step_us else 549.5, rel=2e-3)


@pytest.mark.parametrize("poll_us", [5, 100, 300])
def test_the_stall_does_not_depend_on_how_fast_the_superloop_spins(poll_us):
    exo = Exo(FW, start_us=WRAP_US - 30_000_000)
    exo.don()
    exo.run((WRAP_US - exo.clock_us) / 1e6 + 0.1, log_every_s=0, poll_us=poll_us)
    assert exo.run(600, log_every_s=0, poll_us=poll_us).ticks == 0


def test_patch_survives_rollover_and_changes_nothing_else(patched):
    exo = walking(patched, start_us=WRAP_US - 60_000_000)
    left = (WRAP_US - exo.clock_us) / 1e6
    r = exo.run(left + 20)
    assert r.left["command_age_ms"].max() < 20
    assert r.metrics(start=left)["rms_error_nm"] < 1.0
    stock, fixed = walking().run(10).metrics(), walking(patched).run(10).metrics()
    assert fixed == pytest.approx(stock, rel=0.02, abs=0.02)


def test_scenario_verdicts(patched):
    names = ["tracking", "clock_rollover", "toe_sensor_open", "can_down"]
    assert [r.passed for r in run_all(FW, names)] == [True, False, True, True]
    assert all(r.passed for r in run_all(patched, names))


def test_faults_hit_only_their_side_and_window():
    r = walking().run(12, [Fault("toe_fsr_open", 4, 8, "left")])
    m = (r.t > 4.3) & (r.t < 8)
    assert np.abs(r.left["command"][m]).max() < 0.1 < 10 < np.abs(r.right["command"][m]).max()
    assert np.abs(r.left["command"][r.t < 4]).max() > 10


def test_a_standing_wearer_deflects_by_torque_over_stiffness():
    exo = Exo(FW, plant=Plant(wearer_kg=70))
    exo.don()
    exo.set_plant(walking=0.0)
    exo.set_controller("constant_torque", 5, 0, 1)
    r = exo.run(3)
    late = r.t > 2
    torque, angle = r.left["torque"][late].mean(), np.radians(r.left["angle_deg"][late].mean())
    assert abs(torque) > 3
    assert angle == pytest.approx(torque / (1.5 * 70), rel=0.01)
    assert np.all(r.left["pattern_deg"] == 0)


def test_a_wearer_without_a_device_keeps_the_pattern():
    def pushed(*params, **plant):
        return walking(controller=("zero_torque", *params), plant=Plant(wearer_kg=70, **plant)).run(5).metrics()["ankle_pushed_deg"]

    assert pushed(0, stiffness=0, damping=0) < 1.5  # nothing attached
    # Attached and idle, the motor's inertia drags the foot. Closing the torque loop hides most of it.
    assert pushed(1, 6, 0, 0.03) < 5 < 12 < pushed(0)


def test_assistance_and_a_shorted_sensor_move_a_compliant_ankle():
    pushed = [walking(plant=Plant(wearer_kg=kg)).run(5).metrics()["ankle_pushed_deg"] for kg in (50, 70, 100)]
    assert pushed == sorted(pushed, reverse=True)
    assert pushed[1] == pytest.approx(8.9, abs=0.3)
    r = walking(plant=Plant(wearer_kg=70)).run(8, [Fault("toe_fsr_stuck", 4.25, 8)])
    swing = (r.t > 5) & (r.phase > 0.75) & (r.phase < 0.9)
    assert r.left["angle_deg"][swing].mean() == pytest.approx(-44, abs=2)
    r = walking(plant=Plant(wearer_kg=70)).run(5, [Fault("torque_sensor_open", 4.25)])
    assert 0.05 < r.t[r.left["angle_deg"] <= -50][0] - 4.25 < 0.11
    rigid = walking().run(3)
    assert np.array_equal(rigid.left["angle_deg"], rigid.left["pattern_deg"])


def test_bad_inputs_are_reported():
    with pytest.raises(BuildError):
        build("/nonexistent")
    with pytest.raises(ValueError, match="not in the firmware"):
        Exo(FW, motor="AK99")
    with pytest.raises(ValueError, match="unknown fault"):
        walking().run(1, [Fault("gremlins", 0)])
    with pytest.raises(AttributeError):
        walking().set_plant(mass=1)


def test_each_exo_has_its_own_plant():
    mine = Plant(i_max=1000)
    first, second = Exo(FW, plant=mine), Exo(FW, plant=mine)
    first.set_plant(coulomb=9.0)
    assert mine == Plant(i_max=1000)
    assert second.plant.coulomb == Plant().coulomb and second.plant.i_max < 1000


def test_forefoot_sensor_follows_a_new_resting_level():
    exo = walking(plant=Plant(fsr_noise=0))
    before = exo.run(3).left["toe_fsr"].min()
    exo.set_plant(fsr_low=2000.0)  # the firmware reads anything below about 1500 counts as zero
    assert exo.run(3).left["toe_fsr"][500:].min() > before + 0.05


def test_state_layout_matches_cpp():
    """The struct is written three times (host, plant, Python); names must stay in step."""
    from gaitloop.sim import SideState

    names = [n for n, _ in SideState._fields_]
    for f in ("host.cpp", "plant.cpp"):
        text = (Path(__file__).parent.parent / "gaitloop/src" / f).read_text()
        body = re.search(r"struct SideState \{(.*?)\};", text, re.S)[1]
        found = [n.strip() for line in body.split(";") if line.strip() for n in line.strip().split(" ", 1)[1].split(",")]
        assert found == names
