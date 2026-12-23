"""The exhaustive safety check: it must pass on the real sketch and fail on broken ones."""

import json
import shutil
import subprocess
from pathlib import Path

import pytest
from test_firmware_diff import _compiler

from trafficpulse.prove import prove
from trafficpulse.sequencer import GREEN, Sequencer

ROOT = Path(__file__).resolve().parents[1]


def run_sketch(tmp_path, phases, step, edit=None):
    cxx = _compiler()
    if cxx is None:
        pytest.skip("no C++ compiler (pip install ziglang)")
    fw = tmp_path / "firmware"
    shutil.copytree(ROOT / "firmware", fw)
    if edit:
        ino = fw / "trafficpulse_nano" / "trafficpulse_nano.ino"
        text = ino.read_text(encoding="utf-8")
        assert text.count(edit[0]) == 1, edit[0]
        ino.write_text(text.replace(*edit), encoding="utf-8")
    exe = tmp_path / "prove.exe"
    subprocess.run(cxx + ["-O2", "-std=gnu++17", f"-DNUM_PHASES={phases}", f"-I{fw / 'host'}", str(fw / "host" / "prove.cpp"),
                          "-o", str(exe)], check=True, capture_output=True)
    return json.loads(subprocess.run([str(exe), str(step), "5000000"], capture_output=True, text=True).stdout)


@pytest.mark.parametrize("phases,step", [(2, 500), (3, 1000)])
def test_no_controller_can_break_the_real_sketch(tmp_path, phases, step):
    r = run_sketch(tmp_path, phases, step)
    assert r["proven"], r


def test_the_python_model_reaches_the_same_states(tmp_path):
    r, p = run_sketch(tmp_path, 2, 500), prove(2, 500)
    assert p.proven
    assert (p.states, p.transitions, p.longest_red_ms) == (r["states"], r["transitions"], r["longest_red_ms"])


@pytest.mark.parametrize("edit,violation", [
    (("e >= MIN_GREEN_MS", "e >= MIN_GREEN_MS - 1000"), "green too short"),
    (("if (e >= YELLOW_MS)", "if (e >= YELLOW_MS - 1000)"), "yellow too short"),
    (("} else if (e >= ALL_RED_MS)", "} else if (e >= ALL_RED_MS - 1000)"), "all-red too short"),
    (("if (e >= MAX_GREEN_MS && want == phase) return nxt;", ""), "green too long"),
    (("digitalWrite(pinGreen(p), LOW)", "(void)0"), "a head without exactly one lamp"),
])
def test_broken_sketches_are_caught(tmp_path, edit, violation):
    r = run_sketch(tmp_path, 2, 1000, edit)
    assert not r["proven"] and r["violation"] == violation, r


def test_an_attack_is_reported_as_a_message_sequence():
    class NoMinimum(Sequencer):
        def tick(self, dt_ms):
            if self.interval == GREEN and not self.starting and self.requested not in (None, self.phase):
                self.interval_start = min(self.interval_start, self.now - self.t.min_green)
            super().tick(dt_ms)

    r = prove(2, 1000, sequencer=NoMinimum)
    assert not r.proven and r.attack and any("request" in a for a in r.attack)
