"""Junction config: phases and lane zones, from a JSON file."""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

from .vision import Zone


@dataclass
class Junction:
    name: str
    phases: list[str]  # phase names, index = phase number on the board
    zones: list[Zone]

    @property
    def num_phases(self) -> int:
        return len(self.phases)


def load(path: str | Path) -> Junction:
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    return parse(data)


def parse(data: dict) -> Junction:
    phases = data.get("phases")
    if not isinstance(phases, list) or not 2 <= len(phases) <= 4:
        raise ValueError("config: 'phases' must list 2 to 4 phase names")
    zones = []
    for z in data.get("zones", []):
        phase = z.get("phase")
        if phase not in phases:
            raise ValueError(f"config: zone {z.get('name')!r} uses unknown phase {phase!r}")
        zones.append(Zone(z["name"], phases.index(phase), [tuple(p) for p in z["polygon"]]))
    if not zones:
        raise ValueError("config: at least one zone is needed")
    if len({z.name for z in zones}) < len(zones):
        raise ValueError("config: two zones have the same name")  # arrivals are counted by zone name
    served = {z.phase for z in zones}
    missing = [phases[i] for i in range(len(phases)) if i not in served]
    if missing:
        raise ValueError(f"config: phase(s) {missing} have no zone, so they could never be requested")
    return Junction(data.get("name", "junction"), phases, zones)
