"""A small queueing simulator of one signalised intersection.

Per approach: Poisson arrivals, a FIFO queue, and discharge at a saturation
flow (one vehicle per `headway` seconds per lane) while its phase is green,
after a start-up lost time, plus the first seconds of yellow. The signal is
driven by the same Sequencer the firmware runs. The policy sees the queue
through a noisy camera: it only sees the first `zone_capacity` vehicles,
misses some, and now and then counts a phantom.

Arrivals are drawn before the run from their own random streams, so every policy
faces exactly the same vehicles for a given seed. After `duration` no more vehicles
arrive and the queues are run down, so the delay of every vehicle counts, including
those a policy left waiting at the end of the hour.

The defaults (2.0 s headway, 2 s start-up loss, 2 s of yellow used) are
textbook values for a model, not calibrated to any real junction.
"""

from __future__ import annotations

import math
import random
from collections import deque
from dataclasses import dataclass, field
from statistics import mean
from typing import Callable

from .policies import Observation, Policy
from .sequencer import Sequencer, Timing

Rate = Callable[[float], float]  # veh/s at time t


@dataclass
class Approach:
    name: str
    phase: int
    rate: Rate
    lanes: int = 1


@dataclass
class Camera:
    zone_capacity: int = 15  # vehicles visible in the queue zone
    detect_p: float = 0.9
    phantom_rate: float = 0.05  # expected phantom detections per approach per look


@dataclass
class SimConfig:
    duration: float = 3600.0
    max_drain: float = 3600.0  # longest time allowed for running the queues down afterwards
    dt: float = 0.5
    decide_every: float = 1.0
    headway: float = 2.0
    startup_loss: float = 2.0
    yellow_used: float = 2.0
    gap: float = 3.0
    camera: Camera = field(default_factory=Camera)
    timing: Timing = field(default_factory=Timing)


@dataclass
class Result:
    policy: str
    arrived: int
    departed: int
    mean_delay: float
    p95_delay: float
    max_delay: float
    max_queue: int
    left_in_queue: int  # at `duration`, before the queues are run down
    max_red_wait: float
    switches: int

    def row(self) -> dict:
        return self.__dict__.copy()


def _poisson(rng: random.Random, lam: float) -> int:
    # Knuth; lam is small (< 1 per step).
    if lam <= 0:
        return 0
    limit, k, p = math.exp(-lam), 0, 1.0
    while True:
        p *= rng.random()
        if p <= limit:
            return k
        k += 1


def traffic(approaches: list[Approach], cfg: SimConfig, seed: int) -> list[list[list[float]]]:
    """Arrival times per approach and time step. Depends on nothing but the arguments."""
    out = []
    for i, a in enumerate(approaches):
        rng = random.Random(f"{seed}/arrivals/{i}")
        steps = []
        for k in range(math.ceil(cfg.duration / cfg.dt)):
            t = k * cfg.dt
            steps.append(sorted(t + rng.random() * cfg.dt for _ in range(_poisson(rng, a.rate(t) * cfg.dt))))
        out.append(steps)
    return out


def simulate(approaches: list[Approach], num_phases: int, policy: Policy, cfg: SimConfig | None = None, seed: int = 0) -> Result:
    cfg = cfg or SimConfig()
    vehicles = traffic(approaches, cfg, seed)
    rng = random.Random(f"{seed}/camera")
    seq = Sequencer(num_phases, cfg.timing)
    queues = [deque() for _ in approaches]
    tokens = [0.0 for _ in approaches]
    recent: list[deque] = [deque() for _ in approaches]  # arrival times, for the gap detector
    delays: list[float] = []
    arrived = sum(len(step) for steps in vehicles for step in steps)
    left = 0
    max_queue = 0
    switches = 0
    last_green_phase = None
    red_start = [0.0] * num_phases
    max_red = 0.0
    step_ms = int(cfg.dt * 1000)
    next_decision = 0.0
    t = 0.0
    k = 0

    while t < cfg.duration or (any(queues) and t < cfg.duration + cfg.max_drain):
        in_hour = t < cfg.duration
        # 1. arrivals
        for i, a in enumerate(approaches):
            if in_hour:
                queues[i].extend(vehicles[i][k])
                recent[i].extend(vehicles[i][k])
            while recent[i] and recent[i][0] < t - cfg.gap:
                recent[i].popleft()

        # 2. policy (sees the intersection through the camera model)
        if t >= next_decision:
            next_decision = t + cfg.decide_every
            waiting = [0.0] * num_phases
            arrivals = [0.0] * num_phases
            for i, a in enumerate(approaches):
                visible = min(len(queues[i]), cfg.camera.zone_capacity)
                seen = sum(1 for _ in range(visible) if rng.random() < cfg.camera.detect_p)
                seen += _poisson(rng, cfg.camera.phantom_rate)
                waiting[a.phase] += seen
                arrivals[a.phase] += sum(1 for _ in recent[i] if rng.random() < cfg.camera.detect_p)
            st = seq.status()
            req = policy.decide(Observation(t, waiting, arrivals, st["phase"], st["interval"], st["elapsed_ms"] / 1000))
            if req is None:
                seq.on_heartbeat()
            else:
                seq.on_request(req)

        # 3. signal
        seq.tick(step_ms)
        st = seq.status()
        lamps = seq.lamps()
        green_phase = st["phase"] if st["interval"] == "G" else None
        if green_phase is not None and green_phase != last_green_phase:
            if last_green_phase is not None and in_hour:
                switches += 1
            last_green_phase = green_phase
        for p in range(num_phases):
            if lamps[p] == "R":
                if in_hour:
                    max_red = max(max_red, t - red_start[p])
            else:
                red_start[p] = t

        # 4. discharge
        e = st["elapsed_ms"] / 1000
        for i, a in enumerate(approaches):
            lamp = lamps[a.phase]
            moving = (lamp == "G" and e >= cfg.startup_loss) or (lamp == "Y" and e < cfg.yellow_used)
            if not moving:
                tokens[i] = 0.0
                continue
            tokens[i] += cfg.dt * a.lanes / cfg.headway
            while tokens[i] >= 1 and queues[i] and queues[i][0] <= t + cfg.dt:
                delays.append(max(0.0, t + cfg.dt - queues[i].popleft()))
                tokens[i] -= 1
            if not queues[i]:
                tokens[i] = min(tokens[i], 1.0)  # free flow: no banking of unused capacity
        if in_hour:
            max_queue = max(max_queue, max(len(q) for q in queues))
            left = sum(len(q) for q in queues)
        t += cfg.dt
        k += 1

    departed = len(delays)
    delays += [t - a for q in queues for a in q]  # never served: at least this long
    delays.sort()
    return Result(
        policy=policy.name,
        arrived=arrived,
        departed=departed,
        mean_delay=round(mean(delays), 2) if delays else 0.0,
        p95_delay=round(delays[int(0.95 * (len(delays) - 1))], 1) if delays else 0.0,
        max_delay=round(delays[-1], 1) if delays else 0.0,
        max_queue=max_queue,
        left_in_queue=left,
        max_red_wait=round(max_red, 1),
        switches=switches,
    )


# ------------------------------------------------------------------ scenarios


def const(r: float) -> Rate:
    return lambda t: r


def triangle(base: float, peak: float, start: float, end: float) -> Rate:
    mid = (start + end) / 2

    def rate(t: float) -> float:
        if t <= start or t >= end:
            return base
        frac = (t - start) / (mid - start) if t < mid else (end - t) / (end - mid)
        return base + (peak - base) * frac

    return rate


def step(base: float, high: float, start: float, end: float) -> Rate:
    return lambda t: high if start <= t < end else base


def two_phase(ns: Rate, ew: Rate) -> list[Approach]:
    return [Approach("N", 0, ns), Approach("S", 0, ns), Approach("E", 1, ew), Approach("W", 1, ew)]


SCENARIOS: dict[str, tuple[list[Approach], int, str]] = {
    "balanced": (two_phase(const(0.10), const(0.10)), 2, "360 veh/h on each of four approaches"),
    "main-side": (two_phase(const(0.20), const(0.04)), 2, "main road 720 veh/h, side street 144 veh/h"),
    "peak": (two_phase(triangle(0.06, 0.24, 600, 3000), const(0.06)), 2, "main road ramps 216 -> 864 -> 216 veh/h"),
    "surge": (two_phase(const(0.08), step(0.04, 0.22, 1200, 2100)), 2, "side street surges for 15 min (event traffic)"),
    "night": (two_phase(const(0.02), const(0.01)), 2, "72 / 36 veh/h, mostly empty"),
    "three-phase": (
        [Approach("N", 0, const(0.12)), Approach("S", 0, const(0.12)), Approach("E", 1, const(0.06)),
         Approach("W", 1, const(0.06)), Approach("NS-left", 2, const(0.03))],
        3,
        "two through phases plus a protected left-turn phase",
    ),
}
