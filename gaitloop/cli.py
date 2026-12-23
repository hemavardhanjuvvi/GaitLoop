# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
"""gaitloop check | run"""

from __future__ import annotations

import argparse
import csv
import json
import sys

from .build import BuildError
from .scenarios import ALL, run_all
from .sim import CONTROLLERS, Exo, Plant


def _check(a) -> int:
    results = run_all(a.firmware, a.only)
    if a.json:
        print(json.dumps([{"name": r.name, "passed": r.passed, "values": r.values, "limits": r.limits} for r in results], indent=1))
    else:
        for r in results:
            print(f"{'PASS' if r.passed else 'FAIL'}  {r.name:19} {r.question}")
            for k, lim in r.limits.items():
                print(f"      {'x' if k in r.failures else ' '} {k:20} {r.values[k]:9.2f}  (limit {lim:g})")
    bad = {r.name for r in results if not r.passed}
    unexpected = bad ^ set(a.expect_fail or [])
    if a.expect_fail is not None and unexpected:
        print(f"differs from the expected failures: {', '.join(sorted(unexpected))}", file=sys.stderr)
    return int(bool(bad) if a.expect_fail is None else bool(unexpected))


def _run(a) -> int:
    exo = Exo(a.firmware, motor=a.motor, plant=Plant(wearer_kg=a.wearer_kg))
    exo.don()
    exo.set_controller(a.controller, *a.params)
    exo.run(5, log_every_s=0)
    r = exo.run(a.seconds)
    w = csv.writer(open(a.out, "w", newline="") if a.out else sys.stdout)
    w.writerow(["t_s", "gait_phase", *(f"{s}_{k}" for s in ("left", "right") for k in r.left)])
    for row in zip(r.t, r.phase, *r.left.values(), *r.right.values()):
        w.writerow([f"{v:.5g}" for v in row])
    for side in ("left", "right"):
        print(side, {k: round(v, 3) for k, v in r.metrics(side).items()}, file=sys.stderr)
    print(f"control loop ran at {r.loop_hz:.0f} Hz", file=sys.stderr)
    return 0


def main(argv=None) -> int:
    p = argparse.ArgumentParser(prog="gaitloop", description="Run real OpenExo firmware against a simulated walker.")
    sub = p.add_subparsers(required=True)
    c = sub.add_parser("check", help="run the fault and tracking scenarios; exit 1 if any fails")
    c.add_argument("firmware", help="path to an OpenExo checkout")
    c.add_argument("--only", nargs="+", choices=list(ALL))
    c.add_argument("--expect-fail", nargs="*", choices=list(ALL), help="succeed only if exactly these fail")
    c.add_argument("--json", action="store_true")
    c.set_defaults(fn=_check)
    r = sub.add_parser("run", help="walk with one controller and write the signals as CSV")
    r.add_argument("firmware")
    r.add_argument("--controller", default="pjmc", choices=list(CONTROLLERS))
    r.add_argument("--params", type=float, nargs="+", default=[15, 0, 1, 1, 6, 0, 0.03, 1])
    r.add_argument("--motor", default="AK70")
    r.add_argument("--seconds", type=float, default=10)
    r.add_argument("--wearer-kg", type=float, default=0, help="body mass of a wearer whose ankle gives way; 0 = rigid")
    r.add_argument("--out")
    r.set_defaults(fn=_run)
    a = p.parse_args(argv)
    try:
        return a.fn(a)
    except (BuildError, ValueError) as e:
        print(f"gaitloop: {e}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
