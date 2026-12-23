# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
"""Redraw docs/*.png: python tools/figures.py /path/to/OpenExo"""

import sys
from pathlib import Path

import matplotlib.pyplot as plt

sys.path.insert(0, str(Path(__file__).parent.parent))
from gaitloop import Exo, Fault
from gaitloop.scenarios import PJMC, WRAP_US
from gaitloop.sim import Plant

here = Path(__file__).parent
plt.style.use(here / "style.mplstyle")
fw = sys.argv[1]

exo = Exo(fw)
exo.don()
runs = {}
for name, pid in (("open loop", 0), ("with the firmware's PD loop", 1)):
    p = list(PJMC[1:])
    p[3] = pid
    exo.set_controller("pjmc", *p)
    exo.run(6, log_every_s=0)
    runs[name] = exo.run(3.3)
fig, axes = plt.subplots(1, 2, figsize=(9, 3.3), sharey=True, layout="constrained")
for ax, (name, r) in zip(axes, runs.items()):
    # The firmware counts plantarflexion as negative; plot it upwards.
    ax.plot(r.t, -r.left["command"], label="commanded")
    ax.plot(r.t, -r.left["torque"], label="at the ankle", lw=1.6)
    ax.set_title(f"{name[0].upper()}{name[1:]}: {r.metrics()['rms_error_nm']:.1f} N m RMS error")
    ax.set_xlabel("time (s)")
axes[0].set_ylabel("plantarflexion torque (N m)")
axes[1].legend(loc="upper right", ncols=2, bbox_to_anchor=(1, 1.0))
axes[0].set_ylim(-14, 24)
fig.savefig(here.parent / "docs/tracking.png")

exo = Exo(fw, start_us=WRAP_US - 60_000_000)
exo.don()
exo.set_controller(*PJMC)
# Hit the overflow while the left ankle is being assisted.
left = (WRAP_US - exo.clock_us) / 1e6
r = exo.run(left + 5)
t = r.t - left
m = (t > -5) & (t < 5)
fig, axes = plt.subplots(2, 1, figsize=(9, 4.2), sharex=True, layout="constrained")
for ax, side in zip(axes, ("left", "right")):
    d = getattr(r, side)
    ax.plot(t[m], -d["command"][m], label="commanded")
    ax.plot(t[m], -d["torque"][m], label="at the ankle", lw=1.6)
    ax.axvline(0, color="#191919", lw=1, ls=(0, (4, 3)))
    ax.set_ylabel(f"{side} (N m)")
axes[0].set_title("micros() overflows 71.6 min after power-on: the control loop never runs again")
axes[0].legend(loc="upper left", ncols=2)
axes[0].set_ylim(-26, 32)
axes[1].set_xlabel("time from overflow (s)")
fig.savefig(here.parent / "docs/rollover.png")

fig, ax = plt.subplots(figsize=(9, 3.4), layout="constrained")
for name, colour, faults in (("assistance on", "#257de0", []),
                             ("forefoot sensor shorted", "#b8501a", [Fault("toe_fsr_stuck", 4.25, 8.0)])):  # fmt: skip
    exo = Exo(fw, plant=Plant(wearer_kg=70))
    exo.don()
    exo.set_controller(*PJMC)
    exo.run(5, log_every_s=0)
    r = exo.run(6.6, faults)
    m = r.t > 3
    if not faults:
        ax.plot(r.t[m], r.left["pattern_deg"][m], color="#6b6b6b", lw=1.2, ls=(0, (4, 2)), label="without the device")
    ax.plot(r.t[m], r.left["angle_deg"][m], color=colour, lw=1.8, label=name)
ax.axvline(4.25, color="#191919", lw=1, ls=(0, (1, 2)))
ax.text(4.28, 17, "sensor fails", va="center")
ax.set(xlim=(3, 6.6), ylim=(-56, 21), xlabel="time (s)", ylabel="ankle angle (°), toes up is positive",
       title="Simulated ankle of a 70 kg wearer: one shorted sensor holds the toes down through swing")  # fmt: skip
ax.legend(loc="lower left")
fig.savefig(here.parent / "docs/wearer.png")
