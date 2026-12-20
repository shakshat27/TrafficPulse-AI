import random

import pytest

from trafficpulse.sequencer import (
    ALL_RED_MS, FALLBACK, ADAPTIVE, FIXED_GREEN_MS, HEARTBEAT_TIMEOUT_MS, MAX_GREEN_MS, MAX_RED_MS,
    MIN_GREEN_MS, STARTUP_ALL_RED_MS, YELLOW_MS, Sequencer, Timing,
)

STEP = 100


def trace(seq: Sequencer, ms: int, each=None):
    """Advance and record (time, lamps) at every step."""
    out = []
    for _ in range(ms // STEP):
        if each:
            each(seq)
        seq.tick(STEP)
        out.append((seq.now, tuple(seq.lamps())))
    return out


def intervals(tr):
    """Collapse a trace into runs of (lamps, start, duration)."""
    runs = []
    for t, lamps in tr:
        if runs and runs[-1][0] == lamps:
            runs[-1][2] = t - runs[-1][1] + STEP
        else:
            runs.append([lamps, t, STEP])
    return runs


def check_safety(tr, n):
    runs = intervals(tr)
    for i, (lamps, start, dur) in enumerate(runs):
        lit = [x for x in lamps if x != "R"]
        assert len(lit) <= 1, f"two phases lit at {start}: {lamps}"
        complete = i < len(runs) - 1 and i > 0
        if not complete:
            continue
        nxt = runs[i + 1][0]
        if "G" in lamps:
            p = lamps.index("G")
            assert nxt[p] == "Y", f"green must end in yellow at {start + dur}: {lamps} -> {nxt}"
            assert dur >= MIN_GREEN_MS, f"green of {dur} ms < min green at {start}"
        if "Y" in lamps:
            assert dur == YELLOW_MS
            assert all(x == "R" for x in nxt), "yellow must be followed by all red"
        if all(x == "R" for x in lamps) and start > STARTUP_ALL_RED_MS:
            assert dur == ALL_RED_MS, f"all-red of {dur} ms at {start}"


def test_power_up_is_all_red_then_phase0_fixed_time():
    s = Sequencer(2)
    tr = trace(s, STARTUP_ALL_RED_MS - STEP)
    assert all(l == ("R", "R") for _, l in tr)
    trace(s, 2 * STEP)
    assert s.lamps() == ["G", "R"] and s.mode == FALLBACK


@pytest.mark.parametrize("n", [2, 3, 4])
def test_random_requests_never_break_safety(n):
    rng = random.Random(n)
    s = Sequencer(n)

    def chaos(seq):
        r = rng.random()
        if r < 0.3:
            seq.on_request(rng.randrange(-1, n + 1))  # includes invalid phases
        elif r < 0.35:
            seq.on_heartbeat()
        # and sometimes silence, so it drops in and out of fallback

    tr = trace(s, 3_600_000, chaos)
    check_safety(tr, n)


def test_max_green_caps_a_pc_that_never_lets_go():
    s = Sequencer(2)
    trace(s, STARTUP_ALL_RED_MS + STEP)
    tr = trace(s, 300_000, lambda q: q.on_request(0))
    greens = [d for l, _, d in intervals(tr) if l[0] == "G"]
    assert greens and max(greens) <= MAX_GREEN_MS + STEP


def test_max_red_serves_a_starved_phase_in_three_phase():
    s = Sequencer(3)
    # The PC only ever asks for phases 0 and 1, in turn; phase 2 is never requested.
    flip = {"want": 0}

    def ping_pong(q):
        if q.interval == "G" and q.elapsed() >= MIN_GREEN_MS:
            flip["want"] = 1 - q.phase if q.phase in (0, 1) else 0
        q.on_request(flip["want"])

    tr = trace(s, 900_000, ping_pong)
    served2 = [t for t, l in tr if l[2] == "G"]
    assert served2, "phase 2 was starved"
    reds, cur = [], 0
    for _, l in tr:
        cur = cur + STEP if l[2] == "R" else 0
        reds.append(cur)
    # overdue at MAX_RED; then at most the rest of the current green (min green) + yellow + all red
    assert max(reds) <= MAX_RED_MS + MIN_GREEN_MS + YELLOW_MS + ALL_RED_MS + STEP


def test_heartbeat_loss_falls_back_to_fixed_time_and_recovers():
    s = Sequencer(2)
    trace(s, STARTUP_ALL_RED_MS + STEP)
    trace(s, 20_000, lambda q: q.on_request(0))
    assert s.mode == ADAPTIVE
    trace(s, HEARTBEAT_TIMEOUT_MS + 2 * STEP)
    assert s.mode == FALLBACK
    tr = trace(s, 4 * (FIXED_GREEN_MS + YELLOW_MS + ALL_RED_MS))
    greens = [d for l, _, d in intervals(tr)[1:-1] if "G" in l]
    assert greens and all(d == FIXED_GREEN_MS for d in greens)
    s.on_heartbeat()
    s.tick(STEP)
    assert s.mode == ADAPTIVE


def test_request_switches_after_min_green_not_before():
    s = Sequencer(2)
    trace(s, STARTUP_ALL_RED_MS + STEP)  # phase 0 green, just started
    trace(s, 2_000, lambda q: q.on_request(1))
    assert s.lamps() == ["G", "R"]
    trace(s, MIN_GREEN_MS, lambda q: q.on_request(1))
    assert s.lamps()[0] in ("Y", "R")
    trace(s, YELLOW_MS + ALL_RED_MS + STEP, lambda q: q.on_request(1))
    assert s.lamps() == ["R", "G"]


def test_invalid_requests_are_ignored_and_not_heartbeats():
    s = Sequencer(2)
    assert not s.on_request(2) and not s.on_request(-1)
    assert s.last_msg < 0


@pytest.mark.parametrize("kw", [dict(min_green=0), dict(min_green=8000, max_green=7000), dict(fixed_green=70000),
                                dict(max_red=30000)])
def test_bad_timing_rejected(kw):
    with pytest.raises(ValueError):
        Timing(**kw)


def test_phase_count_limits():
    for n in (1, 5):
        with pytest.raises(ValueError):
            Sequencer(n)
