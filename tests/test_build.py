# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
"""The build cache, with a stand-in compiler. Needs neither OpenExo nor g++."""

import subprocess
import sys
from types import SimpleNamespace

import pytest

from gaitloop import BuildError
from gaitloop.build import build


@pytest.fixture
def bench(tmp_path, monkeypatch):
    src = tmp_path / "OpenExo/ExoCode/src"
    src.mkdir(parents=True)
    (src / "Exo.cpp").write_text("int x;")
    (src / "Config.h").write_text("#define LOOP_FREQ_HZ 500\n")
    state = SimpleNamespace(fails=False, calls=[], root=tmp_path / "OpenExo", cache=tmp_path / "cache")

    def run(cmd, **_):
        state.calls.append(cmd[0])
        if not state.fails:
            with open(cmd[cmd.index("-o") + 1], "w") as f:
                f.write(cmd[0])
        return subprocess.CompletedProcess(cmd, int(state.fails), "", "broken")

    monkeypatch.setattr(sys.modules["gaitloop.build"], "subprocess", SimpleNamespace(run=run))
    monkeypatch.setenv("GAITLOOP_CACHE", str(state.cache))
    monkeypatch.setenv("CXX", "compiler-a")
    return state


def test_a_failed_build_can_be_repeated(bench):
    bench.fails = True
    for _ in range(2):
        with pytest.raises(BuildError, match="failed to compile"):
            build(bench.root)
        with pytest.raises(BuildError, match="no #define NOPE"):
            build(bench.root, {"NOPE": "1"})
    assert list(bench.cache.iterdir()) == []
    bench.fails = False
    assert build(bench.root).exists()
    assert len(list(bench.cache.iterdir())) == 1


def test_the_cache_knows_the_compiler(bench, monkeypatch):
    a = build(bench.root)
    n = len(bench.calls)
    assert build(bench.root) == a and len(bench.calls) == n
    monkeypatch.setenv("CXX", "compiler-b")
    b = build(bench.root)
    assert b != a and (a.read_text(), b.read_text()) == ("compiler-a", "compiler-b")
