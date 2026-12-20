"""Phase-request policies: what the PC asks the board for, once per decision step.

A policy only ever *requests* a phase. The board's sequencer still enforces
minimum green, yellow, all-red and maximum green, so a bad policy can waste
time but cannot produce an unsafe signal.
"""

from __future__ import annotations

from dataclasses import dataclass, field


@dataclass
class Observation:
    t: float  # seconds
    waiting: list[float]  # detected vehicles in the queue zones, per phase
    arrivals: list[float]  # detected vehicles that entered the zones in the last `gap` seconds, per phase
    phase: int  # phase currently green / yellow (or last green, during all-red)
    interval: str  # G | Y | R
    elapsed: float  # seconds in the current interval


class Policy:
    name = "policy"

    def decide(self, obs: Observation) -> int | None:  # pragma: no cover - interface
        raise NotImplementedError


@dataclass
class FixedTime(Policy):
    """Classic pre-timed plan: phases in order, each with its own green time."""

    greens: list[float] = field(default_factory=lambda: [25.0])
    name: str = "fixed-time"

    def decide(self, obs: Observation) -> int | None:
        green = self.greens[obs.phase % len(self.greens)]
        if obs.interval == "G" and obs.elapsed >= green:
            return (obs.phase + 1) % len(obs.waiting)
        return obs.phase


def webster(flows: list[float], saturation: float = 0.5, lost_per_phase: float = 5.0,
            min_green: float = 7.0, max_green: float = 60.0) -> list[float]:
    """Webster's optimum fixed-time plan.

    flows: critical flow per phase in veh/s (the busiest lane the phase serves).
    Cycle C0 = (1.5 L + 5) / (1 - Y), with L the total lost time and Y the sum of
    flow ratios y = q / s; effective greens are split in proportion to y.
    """
    y = [q / saturation for q in flows]
    total_y = min(sum(y), 0.9)  # beyond ~0.9 the formula blows up; cap the cycle
    lost = lost_per_phase * len(flows)
    cycle = (1.5 * lost + 5) / (1 - total_y)
    cycle = min(max(cycle, lost + min_green * len(flows)), 180.0)
    greens = [(cycle - lost) * yi / sum(y) if sum(y) else min_green for yi in y]
    return [round(min(max(g, min_green), max_green), 1) for g in greens]


@dataclass
class Greedy(Policy):
    """The 2025 prototype: every `every` seconds, ask for whichever side has more cars."""

    every: float = 5.0
    name: str = "greedy (old prototype)"
    _next: float = 0.0

    def decide(self, obs: Observation) -> int | None:
        if obs.t < self._next:
            return None
        self._next = obs.t + self.every
        best = max(range(len(obs.waiting)), key=lambda p: obs.waiting[p])
        top = obs.waiting[best]
        if sum(1 for w in obs.waiting if w == top) > 1:
            return None  # tie: "equal traffic, no decision sent"
        return best


@dataclass
class Actuated(Policy):
    """Gap-out actuated control: hold green while cars keep arriving, end it after a
    `gap`-second lull if anyone else is waiting."""

    gap: float = 3.0
    name: str = "actuated (gap-out)"

    def decide(self, obs: Observation) -> int | None:
        if obs.interval != "G":
            return obs.phase
        others = [p for p in range(len(obs.waiting)) if p != obs.phase and obs.waiting[p] > 0]
        if not others:
            return obs.phase
        lull = obs.arrivals[obs.phase] == 0 and obs.waiting[obs.phase] < 1
        if lull:
            return max(others, key=lambda p: obs.waiting[p])
        return obs.phase


@dataclass
class Adaptive(Policy):
    """Queue pressure with aging, hysteresis and a maximum wait.

    score(p) = detected queue on p + aging * seconds p has been red.
    Keep the current green while it is still discharging and nobody else's score
    clearly beats it; switch at once when the current queue is empty (gap-out)
    and someone is waiting. Aging guarantees every waiting phase is served.
    """

    aging: float = 0.08
    margin: float = 3.0
    max_wait: float = 90.0
    name: str = "adaptive (pressure)"
    red_since: dict[int, float] = field(default_factory=dict)

    def decide(self, obs: Observation) -> int | None:
        n = len(obs.waiting)
        for p in range(n):
            if p == obs.phase and obs.interval in ("G", "Y"):
                self.red_since.pop(p, None)
            else:
                self.red_since.setdefault(p, obs.t)
        if obs.interval != "G":
            return obs.phase

        def score(p: int) -> float:
            red = obs.t - self.red_since[p] if p in self.red_since else 0.0
            return obs.waiting[p] + self.aging * red

        others = [p for p in range(n) if p != obs.phase and obs.waiting[p] > 0]
        if not others:
            return obs.phase
        overdue = [p for p in others if obs.t - self.red_since.get(p, obs.t) >= self.max_wait]
        if overdue:
            return max(overdue, key=lambda p: obs.t - self.red_since[p])
        best = max(others, key=score)
        draining = obs.waiting[obs.phase] >= 1 or obs.arrivals[obs.phase] > 0
        if not draining:
            return best
        if score(best) > score(obs.phase) + self.margin:
            return best
        return obs.phase


POLICIES = {"fixed": FixedTime, "greedy": Greedy, "actuated": Actuated, "adaptive": Adaptive}
