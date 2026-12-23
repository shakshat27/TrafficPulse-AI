"""A grid of junctions, each with its own copy of the board's sequencer, under one controller.

Every junction has two phases (north-south and east-west). Cars drive fixed routes across the grid,
queue at red lights and take time to drive between junctions. The controller sees all queues and asks
each board for a phase. With ``guarded=False`` the boards are removed and the controller drives the
lamps directly, to show what the boards prevent: a *conflict* is counted each time both directions of
one junction are out of red together, or a green follows with less than the clearance time.

This is a queue model for comparing controllers, not a forecast for a real city.
"""

from __future__ import annotations

import random
from collections import deque
from dataclasses import dataclass, field

from .sequencer import Sequencer, Timing

NS, EW = 0, 1
MOVES = {"N": (0, -1, NS), "S": (0, 1, NS), "E": (1, 0, EW), "W": (-1, 0, EW)}  # heading: dx, dy, phase


@dataclass
class Car:
    born: float
    route: list[tuple[int, str]]  # (junction, heading), in order
    at: int = 0


@dataclass
class CityView:
    """What a controller is given each second."""
    t: float
    queues: list[list[int]]  # per junction: cars waiting [north-south, east-west]
    downstream: list[list[int]]  # per junction and phase: cars on the roads those cars will enter
    lamps: list[str]  # per junction, such as "GR" or "RY"
    elapsed: list[float]


class Fixed:
    name = "fixed 25 s"

    def decide(self, v: CityView) -> list[int | None]:
        return [1 - g if (g := l.find("G")) >= 0 and e >= 25 else None for l, e in zip(v.lamps, v.elapsed)]


class MaxPressure:
    """Serve the direction with the most cars waiting, less those already ahead of them."""
    name = "max pressure"

    def __init__(self, margin: float = 3.0):
        self.margin = margin

    def decide(self, v: CityView) -> list[int | None]:
        out: list[int | None] = []
        for q, d, l in zip(v.queues, v.downstream, v.lamps):
            g = l.find("G")
            if g < 0:
                out.append(None)
                continue
            p = [q[k] - 0.5 * d[k] for k in (0, 1)]
            o = 1 - g
            out.append(o if q[o] and (not q[g] or p[o] > p[g] + self.margin) else g)
        return out


class Hostile:
    """Tries to cause crashes: flips every junction at random, several times a second if it is let."""
    name = "hostile AI"

    def __init__(self, seed: int = 0):
        self.rng = random.Random(f"hostile/{seed}")

    def decide(self, v: CityView) -> list[int | None]:
        return [self.rng.randrange(2) for _ in v.queues]


class Starver:
    """Always asks for the direction with fewer cars, to make the queues as long as it can."""
    name = "starving AI"

    def decide(self, v: CityView) -> list[int | None]:
        return [int(q[1] <= q[0]) for q in v.queues]


class Dead:
    name = "dead PC"

    def decide(self, v: CityView) -> None:
        return None


CONTROLLERS = {"fixed": Fixed, "pressure": MaxPressure, "hostile": Hostile, "starver": Starver, "dead": Dead}


@dataclass
class City:
    cols: int = 5
    rows: int = 5
    demand: float = 1.0  # cars per second entering the whole city
    seed: int = 0
    guarded: bool = True
    drive_time: float = 12.0  # between neighbouring junctions
    headway: float = 2.0
    startup_loss: float = 2.0
    timing: Timing = field(default_factory=Timing)

    def __post_init__(self):
        n = self.cols * self.rows
        self.t = 0.0
        self.rng = random.Random(f"city/{self.seed}")
        self.boards = [Sequencer(2, self.timing) for _ in range(n)]
        self.raw = [NS] * n  # unguarded: the phase that is green
        self.raw_since = [0.0] * n
        self.queues: list[dict[str, deque]] = [{h: deque() for h in MOVES} for _ in range(n)]
        self.roads: list[tuple[float, Car]] = []  # (arrival time, car)
        self.tokens = [dict.fromkeys(MOVES, 0.0) for _ in range(n)]
        self.entered = self.finished = self.conflicts = self.blocked = 0
        self.total_delay = 0.0
        self.incoming = [dict.fromkeys(MOVES, 0) for _ in range(n)]

    def _spawn(self) -> None:
        h = self.rng.choice("NSEW")
        x, y = self.rng.randrange(self.cols), self.rng.randrange(self.rows)
        x, y = {"N": (x, self.rows - 1), "S": (x, 0), "E": (0, y), "W": (self.cols - 1, y)}[h]
        turn = self.rng.choice((None, None, "l", "r"))
        turn_at = self.rng.randrange(1, max(2, min(self.cols, self.rows)))
        route = []
        while 0 <= x < self.cols and 0 <= y < self.rows:
            route.append((y * self.cols + x, h))
            if turn and len(route) == turn_at:
                h = {"l": dict(N="W", W="S", S="E", E="N"), "r": dict(N="E", E="S", S="W", W="N")}[turn][h]
                turn = None
            dx, dy, _ = MOVES[h]
            x, y = x + dx, y + dy
        self.entered += 1
        self._send(Car(self.t, route))

    def _send(self, car: Car) -> None:
        j, h = car.route[car.at]
        self.incoming[j][h] += 1
        self.roads.append((self.t + self.drive_time, car))

    def lamps(self, j: int) -> str:
        if self.guarded:
            return "".join(self.boards[j].lamps())
        return "GR" if self.raw[j] == NS else "RG"

    def view(self) -> CityView:
        wait, down = [], []
        for j, q in enumerate(self.queues):
            wait.append([len(q["N"]) + len(q["S"]), len(q["E"]) + len(q["W"])])
            ahead = [0, 0]
            for h, (dx, dy, p) in MOVES.items():
                x, y = j % self.cols + dx, j // self.cols + dy
                if 0 <= x < self.cols and 0 <= y < self.rows:
                    k = y * self.cols + x
                    ahead[p] += len(self.queues[k][h]) + self.incoming[k][h]
            down.append(ahead)
        n = range(len(self.queues))
        since = [self.boards[j].elapsed() / 1000 if self.guarded else self.t - self.raw_since[j] for j in n]
        return CityView(self.t, wait, down, [self.lamps(j) for j in n], since)

    def step(self, requests: list[int | None] | None) -> None:
        """One second. ``requests`` is None when the controller says nothing at all."""
        for j, b in enumerate(self.boards):
            want = requests[j] if requests else None
            if self.guarded:
                if requests is not None:
                    if want is None:
                        b.on_heartbeat()
                    else:
                        if b.interval != "G" or (want != b.phase and b.elapsed() < self.timing.min_green):
                            self.blocked += want != b.phase
                        b.on_request(want)
                b.tick(1000)
            elif want is not None and want != self.raw[j]:
                self.raw[j], self.raw_since[j] = want, self.t
                self.conflicts += 1  # green to green with no yellow or all-red between them
        for _ in range(int(self.demand) + (self.rng.random() < self.demand % 1)):
            self._spawn()
        self.t += 1
        still = []
        for when, car in self.roads:
            if when <= self.t:
                j, h = car.route[car.at]
                self.incoming[j][h] -= 1
                self.queues[j][h].append(car)
            else:
                still.append((when, car))
        self.roads = still
        for j, q in enumerate(self.queues):
            lamps = self.lamps(j)
            on = self.boards[j].elapsed() / 1000 if self.guarded else self.t - self.raw_since[j]
            for h, (_, _, p) in MOVES.items():
                moving = (lamps[p] == "G" and on >= self.startup_loss) or (lamps[p] == "Y" and on < 2)
                self.tokens[j][h] = min(self.tokens[j][h] + 1 / self.headway, 1.0) if moving else 0.0
                if self.tokens[j][h] >= 1 and q[h]:
                    self.tokens[j][h] -= 1
                    car = q[h].popleft()
                    car.at += 1
                    if car.at < len(car.route):
                        self._send(car)
                    else:
                        self.finished += 1
                        self.total_delay += self.t - car.born - self.drive_time * len(car.route)

    @property
    def waiting(self) -> int:
        return sum(len(c) for q in self.queues for c in q.values())

    @property
    def mean_delay(self) -> float:
        """Seconds lost per car. Cars still in the city count with what they have lost so far."""
        lost, n = self.total_delay, self.finished
        for q in self.queues:
            for cars in q.values():
                for c in cars:
                    lost += self.t - c.born - self.drive_time * (c.at + 1)
                    n += 1
        return lost / n if n else 0.0


def run(controller: str, minutes: float = 30, guarded: bool = True, **kw) -> City:
    c = City(guarded=guarded, **kw)
    ctl = CONTROLLERS[controller]()
    for _ in range(int(minutes * 60)):
        c.step(ctl.decide(c.view()))
    return c
