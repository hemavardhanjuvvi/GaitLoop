# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
"""Compile an OpenExo checkout, unmodified, into a shared library."""

from __future__ import annotations

import hashlib
import os
import re
import shutil
import subprocess
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parent
FLAGS = ["-std=gnu++17", "-O2", "-fPIC", "-fvisibility=hidden", "-fpermissive", "-w"]
# Only used by the Bluetooth board, not by the control board simulated here.
SKIP = {"ComsMCU.cpp", "ExoBLE.cpp", "GetBulkChar.cpp", "ListCtrlParams.cpp", "SendBulkChar.cpp"}
SKIP |= {"PlottingTitles.cpp", "BleParser.cpp", "BleMessage.cpp", "BleMessageQueue.cpp"}


class BuildError(RuntimeError):
    pass


def cache_dir() -> Path:
    base = os.environ.get("GAITLOOP_CACHE") or Path.home() / ".cache" / "gaitloop"
    return Path(base)


def firmware_src(checkout: str | Path) -> Path:
    """Accept the repository root, ExoCode or ExoCode/src."""
    for sub in ("ExoCode/src", "src", "."):
        p = Path(checkout) / sub
        if (p / "Exo.cpp").is_file():
            return p.resolve()
    raise BuildError(f"{checkout} is not an OpenExo checkout (no ExoCode/src/Exo.cpp)")


def _case_aliases(src: Path, out: Path) -> None:
    """The firmware is developed on Windows, where #include ignores case.

    For each include whose case does not match a file, write a one-line header
    that forwards to the real one, instead of editing the firmware.
    """
    real = {p.name.lower(): p for p in src.glob("*.h")}
    for f in [*src.glob("*.h"), *src.glob("*.cpp")]:
        for name in re.findall(r'#include\s+"([^"/]+)"', f.read_text(errors="replace")):
            hit = real.get(name.lower())
            if hit and hit.name != name:
                (out / name).write_text(f'#include "{hit}"\n')


def build(checkout: str | Path, defines: dict[str, str] | None = None) -> Path:
    """Return the path of the compiled library, reusing a cached build when inputs match.

    ``defines`` patches ``#define`` values in a copy of Config.h, for example
    ``{"LOOP_FREQ_HZ": "250"}``. Everything else is compiled as checked out.
    """
    src = firmware_src(checkout)
    cxx = os.environ.get("CXX") or shutil.which("g++") or shutil.which("clang++")
    if not cxx:
        raise BuildError("no C++ compiler found; install g++ or clang++, or set CXX")
    inputs = sorted([*src.glob("*.h"), *src.glob("*.cpp"), *(ROOT / "shim").rglob("*.h"), *(ROOT / "src").glob("*.cpp")])
    h = hashlib.sha256(repr((shutil.which(cxx) or cxx, FLAGS, sorted((defines or {}).items()))).encode())
    for p in inputs:
        h.update(p.name.encode() + p.read_bytes())
    out = cache_dir() / h.hexdigest()[:16]
    lib = out / "libopenexo.so"
    if lib.exists():
        return lib

    out.parent.mkdir(parents=True, exist_ok=True)
    work = Path(tempfile.mkdtemp(prefix=f"{out.name}.tmp", dir=out.parent))
    try:
        _compile(cxx, src, defines, work, lib)
    finally:  # a failed build must not get in the way of the next one
        shutil.rmtree(work, ignore_errors=True)
    return lib


def _compile(cxx: str, src: Path, defines: dict[str, str] | None, work: Path, lib: Path) -> None:
    fw = work / "fw"
    shutil.copytree(src, fw)
    if defines:
        cfg = fw / "Config.h"
        text = cfg.read_text(errors="replace")
        for key, value in defines.items():
            text, n = re.subn(rf"(#define\s+{re.escape(key)})\b[^\n]*", rf"\1 {value}", text)
            if n == 0:
                raise BuildError(f"Config.h has no #define {key}")
        cfg.write_text(text)
    (work / "alias").mkdir()
    _case_aliases(fw, work / "alias")

    def compile_one(path: Path) -> Path:
        obj = work / (path.stem + ".o")
        cmd = [cxx, *FLAGS, "-DARDUINO=10819", "-DARDUINO_TEENSY41"]
        cmd += [f"-I{d}" for d in (ROOT / "shim", fw, work / "alias")] + ["-c", str(path), "-o", str(obj)]
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode:
            raise BuildError(f"{path.name} failed to compile:\n{r.stderr[-4000:]}")
        return obj

    units = [p for p in sorted(fw.glob("*.cpp")) if p.name not in SKIP] + [ROOT / "src/host.cpp", ROOT / "src/plant.cpp"]
    with ThreadPoolExecutor(os.cpu_count()) as pool:
        objs = list(pool.map(compile_one, units))
    tmp = work / "libopenexo.so"
    r = subprocess.run([cxx, "-shared", "-o", str(tmp), *map(str, objs)], capture_output=True, text=True)
    if r.returncode:
        raise BuildError(f"link failed:\n{r.stderr[-4000:]}")
    lib.parent.mkdir(parents=True, exist_ok=True)
    shutil.move(str(tmp), lib)
