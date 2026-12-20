"""Differential test: the real Arduino sketch, compiled for the PC against a fake
Arduino API (firmware/host), vs the Python twin (SimulatedBoard).

Both get the same fuzzed byte stream, one chunk per 100 ms step, and must
produce identical lamps and identical serial output at every step. Needs a C++
compiler: `pip install ziglang` (used here) or g++/clang++ on PATH; skipped if
none is found.
"""

import random
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

from trafficpulse import protocol
from trafficpulse.link import SimulatedBoard

ROOT = Path(__file__).resolve().parents[1]
STEP = 100


def _compiler() -> list[str] | None:
    try:
        import ziglang  # noqa: F401

        return [sys.executable, "-m", "ziglang", "c++"]
    except ImportError:
        pass
    for name in ("g++", "clang++"):
        if shutil.which(name):
            return [name]
    return None


@pytest.fixture(scope="module")
def build(tmp_path_factory):
    cxx = _compiler()
    if cxx is None:
        pytest.skip("no C++ compiler (pip install ziglang)")
    out = tmp_path_factory.mktemp("fw")
    exes = {}
    for n in (2, 3, 4):
        exe = out / f"fw{n}.exe"
        cmd = cxx + ["-std=c++17", "-O1", "-Wall", "-Wextra", "-Werror", f"-I{ROOT / 'firmware' / 'host'}",
                     f"-DNUM_PHASES={n}", "-o", str(exe), str(ROOT / "firmware" / "host" / "harness.cpp")]
        r = subprocess.run(cmd, capture_output=True, text=True)
        assert r.returncode == 0, r.stderr
        exes[n] = exe
    return exes


def escape(b: bytes) -> str:
    return b.decode("latin-1").replace("\\", "\\\\").replace("\n", "\\n")


def fuzz_script(n: int, steps: int, seed: int) -> list[bytes]:
    """One chunk of PC->board bytes per step. Mostly valid traffic with long
    silences, plus every kind of damage a serial line can do."""
    rng = random.Random(seed)
    seq = 0
    want = 0
    silent_until = 0
    carry = b""  # second half of a line split across two steps
    chunks = []
    for k in range(steps):
        if carry:
            chunks.append(carry)
            carry = b""
            continue
        if k < silent_until:
            chunks.append(b"")
            continue
        r = rng.random()
        if r < 0.004:
            silent_until = k + rng.randrange(20, 400)  # PC goes quiet 2-40 s
            chunks.append(b"")
            continue
        if r < 0.10:
            if rng.random() < 0.15:
                want = rng.randrange(n)
            seq = (seq + 1) % 10000
            line = protocol.request(seq, want) if rng.random() < 0.8 else protocol.heartbeat(seq)
            d = rng.random()
            if d < 0.05:  # flip a byte
                i = rng.randrange(len(line) - 1)
                line = line[:i] + bytes([rng.randrange(32, 127)]) + line[i + 1:]
            elif d < 0.08:  # truncated
                line = line[: rng.randrange(1, len(line))]
            elif d < 0.10:  # CRLF
                line = line[:-1] + b"\r\n"
            elif d < 0.12:  # out-of-range phase, valid checksum
                line = protocol.frame("REQ", seq, rng.choice([n, 9, 99999, 100001]))
            elif d < 0.14:  # valid frames right at the length limit (63..66 chars)
                target = rng.choice([63, 64, 65, 66])
                pad = target - len(f"$REQ,{seq},{want}*00")
                body = f"REQ,{'0' * max(pad, 0)}{seq},{want}"
                line = f"${body}*{protocol.checksum(body)}\n".encode()
            elif d < 0.16:  # odd but valid-looking forms
                body = rng.choice(["REQ,00001,0", "HB,", "REQ,1", "REQ,1,0,1", "HB,1,2", "XX,1", "REQ,+1,0", "HB, 1"])
                line = f"${body}*{protocol.checksum(body)}\n".encode()
            elif d < 0.18:  # lowercase checksum
                line = line.replace(line[-3:-1], line[-3:-1].lower())
            elif d < 0.20:  # split across two steps
                cut = rng.randrange(1, len(line))
                line, carry = line[:cut], line[cut:]
            chunks.append(line)
        else:
            chunks.append(b"")
    assert len(chunks) == steps
    return chunks


def run_python(n: int, chunks: list[bytes]) -> list[str]:
    b = SimulatedBoard(n)
    out = []
    for c in chunks:
        b.write(c)
        b.step(STEP)
        lamps = "".join(b.seq.lamps())
        tx = b"".join(b.tx).decode().replace("\n", "|")
        b.tx.clear()
        out.append(f"{b.seq.now} {lamps} {tx}".rstrip())
    return out


def run_firmware(exe: Path, chunks: list[bytes]) -> list[str]:
    stdin = "\n".join(escape(c) for c in chunks) + "\n"
    r = subprocess.run([str(exe)], input=stdin.encode("latin-1"), capture_output=True, check=True)
    return [line.rstrip() for line in r.stdout.decode().splitlines()]


@pytest.mark.parametrize("n", [2, 3, 4])
@pytest.mark.parametrize("seed", range(3))
def test_firmware_matches_python_twin(build, n, seed):
    chunks = fuzz_script(n, 36_000, seed * 10 + n)  # one hour per run
    # the harness reads one line per step; a literal newline inside a chunk is escaped
    py = run_python(n, chunks)
    fw = run_firmware(build[n], chunks)
    assert len(fw) == len(py)
    for i, (a, b) in enumerate(zip(py, fw)):
        assert a == b, f"step {i} (t={(i + 1) * STEP} ms) differs:\n  python   {a}\n  firmware {b}"
    assert "?" not in "".join(fw), "a signal head had zero or two lamps lit"
    # the run must actually exercise both modes and every phase
    joined = "\n".join(fw)
    assert ",A," in joined and ",F," in joined
    for p in range(n):
        assert any(line.split()[1][p] == "G" for line in fw)
