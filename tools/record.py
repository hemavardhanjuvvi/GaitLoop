# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
"""Record the sessions that the browser replay shows:  python tools/record.py path/to/OpenExo

Writes demo/sessions.js: 12 seconds of the left ankle per session, every 10 ms, straight from the firmware.
"""

import json
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

from gaitloop import Exo, Fault
from gaitloop.scenarios import PJMC, WRAP_US

root, checkout = Path(__file__).parent.parent, Path(sys.argv[1])
EVENT, SECONDS = 4.25, 12


def session(fw, faults=(), start_us=0):
    exo = Exo(fw, start_us=start_us)
    exo.don()
    exo.set_controller(*PJMC)
    exo.run(5, log_every_s=0)
    if start_us:  # stop just short of the overflow
        exo.run((WRAP_US - exo.clock_us) / 1e6 - EVENT, log_every_s=0)
    clock = exo.clock_us
    r = exo.run(SECONDS, list(faults))
    t = np.arange(0, SECONDS, 0.01)
    t0 = r.t - r.t[0]
    near = np.clip(np.searchsorted(t0, t), 0, len(t0) - 1)  # rows are not evenly spaced once the loop has stopped
    pick = {"phase": (r.phase, 1000), "torque": (r.left["torque"], 100), "command": (r.left["command"], 100),
            "angle": (r.left["angle_deg"], 100), "toe": (r.left["toe_fsr"], 1000), "age": (r.left["command_age_ms"], 1)}  # fmt: skip
    return {"clock_us": clock, **{k: np.round(v[near] * s).astype(int).tolist() for k, (v, s) in pick.items()}}


with tempfile.TemporaryDirectory() as tmp:
    fixed = Path(tmp) / "OpenExo"
    shutil.copytree(checkout, fixed, ignore=shutil.ignore_patterns(".git"))
    subprocess.run(["git", "apply", str(next((root / "patches").glob("0001*")))], cwd=fixed, check=True)
    before = WRAP_US - 60_000_000
    out = {"walking": session(checkout), "clock": session(checkout, start_us=before), "patched": session(fixed, start_us=before),
           **{k: session(checkout, [Fault(f, EVENT, 8.0)]) for k, f in (("wire", "torque_sensor_open"), ("toe", "toe_fsr_stuck"), ("can", "can_down"))}}  # fmt: skip
(root / "demo").mkdir(exist_ok=True)
text = "// Written by tools/record.py from OpenExo 523852a.\nwindow.SESSIONS = " + json.dumps(out, separators=(",", ":")) + ";\n"
(root / "demo/sessions.js").write_text(text)
for k, v in out.items():
    print(k, len(v["torque"]), "peak torque", max(map(abs, v["torque"])) / 100, "oldest command", max(v["age"]), "ms, clock", v["clock_us"])
print(len(text) // 1024, "kB")
