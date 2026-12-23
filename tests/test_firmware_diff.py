"""Differential test: the real Arduino sketch, compiled for the PC against a fake
Arduino API (firmware/host), vs the Python twin (SimulatedBoard).

Both get the same fuzzed byte stream and the same uneven loop times, and must
produce identical lamps and identical serial output after every loop. The harness
also checks the lamps at every digitalWrite. The flood tests run the sketch alone on
a simulated 9600-baud line with 64-byte buffers. Needs a C++ compiler: `pip install ziglang` (used here) or g++/clang++ on PATH; skipped if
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
WRAP = 2**32  # millis() is 32 bits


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
        cmd = cxx + ["-std=gnu++11", "-O1", "-Wall", "-Wextra", "-Werror", f"-I{ROOT / 'firmware' / 'host'}",
                     f"-DNUM_PHASES={n}", "-o", str(exe), str(ROOT / "firmware" / "host" / "harness.cpp")]
        r = subprocess.run(cmd, capture_output=True, text=True)
        assert r.returncode == 0, r.stderr
        exes[n] = exe
    return exes


def fuzz_bytes(n: int, steps: int, seed: int) -> list[bytes]:
    """One chunk of PC->board bytes per loop. Mostly valid traffic with long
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
            seq = (seq + 1) % 10000 if rng.random() < 0.98 else rng.choice([65535, 65536, 99999, 100000, 100001])
            # frame(), not request(): that one wraps the number before the board can
            line = protocol.frame("REQ", seq, want) if rng.random() < 0.8 else protocol.frame("HB", seq)
            d = rng.random()
            if d < 0.05:  # flip a byte
                i = rng.randrange(len(line) - 1)
                line = line[:i] + bytes([rng.randrange(256)]) + line[i + 1:]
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


def fuzz_script(n: int, steps: int, seed: int) -> list[tuple[int, bytes]]:
    """(ms since the last loop, bytes) per loop: mostly 100 ms, so that timers are hit
    exactly on their limits, with stretches of uneven steps, so that they are not."""
    rng = random.Random(seed + 1000)
    out = []
    even = True
    for chunk in fuzz_bytes(n, steps, seed):
        if rng.random() < 0.005:
            even = not even
        out.append((100 if even else rng.choice([1, 7, 33, 99, 100, 101, 250, 499, 501, 1300]), chunk))
    return out


def run_python(n: int, script: list[tuple[int, bytes]]) -> list[str]:
    b = SimulatedBoard(n)
    out = []
    for dt, chunk in script:
        b.write(chunk)
        b.step(dt)
        out.append(f"{b.seq.now % WRAP} {''.join(b.seq.lamps())} {b.read(b.in_waiting).decode().replace(chr(10), '|')}".rstrip())
    return out


def run_firmware(exe: Path, script: list[tuple[int, bytes]], start: int = 0) -> list[str]:
    stdin = "".join(f"{dt} {chunk.hex()}\n" for dt, chunk in script)
    r = subprocess.run([str(exe), str(start)], input=stdin.encode(), capture_output=True, check=True, timeout=60)
    return [line.rstrip() for line in r.stdout.decode().splitlines()]


def assert_same(exe: Path, n: int, script: list[tuple[int, bytes]], start: int = 0) -> list[str]:
    py = run_python(n, script)
    fw = run_firmware(exe, script, start)
    assert len(fw) == len(py)
    for i, (a, b) in enumerate(zip(py, fw)):
        assert a == b, f"loop {i} differs:\n  python   {a}\n  firmware {b}"
    # The twin never prints these, so the comparison above already rules them out.
    assert not any(c in line.split()[1] for line in fw for c in "?!"), "a head was dark or showed two colours"
    return fw


@pytest.mark.parametrize("n", [2, 3, 4])
@pytest.mark.parametrize("seed", range(3))
def test_firmware_matches_python_twin(build, n, seed):
    # seed 0 starts at power-up; the others start shortly before millis() wraps
    start = 0 if seed == 0 else WRAP - 600_000 * seed
    fw = assert_same(build[n], n, fuzz_script(n, 36_000, seed * 10 + n), start)  # over an hour per run
    # the run must actually exercise both modes and every phase
    joined = "\n".join(fw)
    assert ",A," in joined and ",F," in joined
    for p in range(n):
        assert any(line.split()[1][p] == "G" for line in fw)


def test_heartbeat_after_a_silence_does_not_revive_an_old_request(build):
    """Phase 0 is asked for once, the PC dies, fallback moves on to phase 1, and
    then a restarted PC sends a bare heartbeat: phase 1 must keep its green."""
    script = [(3000, b""), (100, protocol.request(1, 0)), (4000, b""), (21000, b""), (3000, b""), (2000, b""),
              (8000, protocol.heartbeat(2)), (100, b""), (100, b"")]
    fw = assert_same(build[2], 2, script)
    assert [line.split()[1] for line in fw[-4:]] == ["RG"] * 4


def test_maximum_red_is_served_on_the_exact_millisecond(build):
    """The PC alternates phases 0 and 1 and never asks for 2, which turns overdue
    120 s after power-up, in the middle of a green the PC wants to keep."""
    script = [(100, protocol.request(k, (k // 250) % 2)) for k in range(1, 1300)]
    lamps = [line.split()[1] for line in assert_same(build[3], 3, script)]
    assert lamps[1198] in ("GRR", "RGR") and "Y" in lamps[1199]  # loop 1200 is at 120.0 s


def test_maximum_green_ends_on_the_exact_millisecond(build):
    script = [(100, protocol.request(k, 0)) for k in range(1, 700)]  # the PC never lets go of phase 0
    lamps = [line.split()[1] for line in assert_same(build[2], 2, script)]
    assert lamps[29] == "GR" and lamps[628] == "GR" and lamps[629] == "YR"  # green from 3.0 s to 63.0 s


def test_silence_of_one_full_millis_wrap_stays_in_fallback(build):
    quiet = [WRAP // 215] * 214
    script = [(3000, b""), (100, protocol.heartbeat(1))] + [(dt, b"") for dt in quiet + [WRAP - sum(quiet)]]
    fw = assert_same(build[2], 2, script)
    assert ",A," in fw[1] and not any(",A," in line for line in fw[2:])


@pytest.mark.parametrize("n", [2, 4])
@pytest.mark.parametrize("message", [protocol.heartbeat(1), protocol.request(1, 0), b"x", b"$"])
def test_a_pc_that_never_stops_sending_cannot_freeze_the_lamps(build, n, message):
    r = subprocess.run([str(build[n]), "0", "flood", "400", message.hex()], capture_output=True, text=True, timeout=60)
    assert r.returncode == 0, r.stdout[-200:]
    *changes, end = r.stdout.splitlines()
    assert "?" not in r.stdout and "!" not in r.stdout
    _, longest, output = end.split(" ", 2)
    assert int(longest) == 0  # nothing in loop() waits for the serial port
    for line in output.split("|")[:-1]:
        protocol.parse_status(line)  # every status is whole
    times = [int(c.split()[0]) for c in changes]
    lamps = [c.split()[1] for c in changes]
    assert len(times) > 8 * 3 / 2
    for t0, t1, lit in zip(times[1:], times[2:], lamps[1:]):
        limit = 60_000 if "G" in lit else 3_000 if "Y" in lit else 2_000
        assert t1 - t0 <= limit + 5, f"{lit} for {t1 - t0} ms"
