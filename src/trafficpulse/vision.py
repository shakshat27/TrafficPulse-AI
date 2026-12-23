"""Camera side: lane zones, a light tracker, and the YOLO wrapper.

Coordinates are normalised to 0..1 (x right, y down) so zones survive a change
of camera resolution.
"""

from __future__ import annotations

from dataclasses import dataclass, field

VEHICLE_CLASSES = ("car", "motorcycle", "bus", "truck")  # COCO names, as YOLO reports them


@dataclass(frozen=True)
class Box:
    x1: float
    y1: float
    x2: float
    y2: float
    label: str
    conf: float

    @property
    def anchor(self) -> tuple[float, float]:
        """Bottom centre: where the vehicle touches the road, so a tall truck
        leaning over a lane line is still placed in its own lane."""
        return ((self.x1 + self.x2) / 2, self.y2)


def iou(a: Box, b: Box) -> float:
    ix = max(0.0, min(a.x2, b.x2) - max(a.x1, b.x1))
    iy = max(0.0, min(a.y2, b.y2) - max(a.y1, b.y1))
    inter = ix * iy
    union = (a.x2 - a.x1) * (a.y2 - a.y1) + (b.x2 - b.x1) * (b.y2 - b.y1) - inter
    return inter / union if union > 0 else 0.0


def point_in_polygon(x: float, y: float, poly: list[tuple[float, float]]) -> bool:
    inside = False
    j = len(poly) - 1
    for i in range(len(poly)):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
            inside = not inside
        j = i
    return inside


@dataclass
class Zone:
    name: str
    phase: int
    polygon: list[tuple[float, float]]

    def __post_init__(self):
        if len(self.polygon) < 3:
            raise ValueError(f"zone {self.name}: a polygon needs at least 3 points")
        for x, y in self.polygon:
            if not (0 <= x <= 1 and 0 <= y <= 1):
                raise ValueError(f"zone {self.name}: points must be normalised to 0..1")

    def contains(self, box: Box) -> bool:
        return point_in_polygon(*box.anchor, self.polygon)


@dataclass
class Track:
    id: int
    box: Box
    hits: int = 1
    misses: int = 0
    zone: str | None = None
    entered_at: float | None = None


@dataclass
class Tracker:
    """Greedy IoU tracker. Enough to tell "the same car, one frame later" from
    "a new car", which is what per-zone arrivals need. A track is confirmed after
    `min_hits` frames (filters one-frame false positives) and dropped after
    `max_misses` frames unseen (rides out brief occlusions)."""

    match_iou: float = 0.3
    min_hits: int = 2
    max_misses: int = 5
    tracks: list[Track] = field(default_factory=list)
    _next_id: int = 1

    def update(self, boxes: list[Box]) -> list[Track]:
        pairs = sorted(
            ((iou(t.box, b), ti, bi) for ti, t in enumerate(self.tracks) for bi, b in enumerate(boxes)),
            reverse=True,
        )
        used_t, used_b = set(), set()
        for score, ti, bi in pairs:
            if score < self.match_iou:
                break
            if ti in used_t or bi in used_b:
                continue
            t = self.tracks[ti]
            t.box, t.hits, t.misses = boxes[bi], t.hits + 1, 0
            used_t.add(ti)
            used_b.add(bi)
        for ti, t in enumerate(self.tracks):
            if ti not in used_t:
                t.misses += 1
        self.tracks = [t for t in self.tracks if t.misses <= self.max_misses]
        for bi, b in enumerate(boxes):
            if bi not in used_b:
                self.tracks.append(Track(self._next_id, b))
                self._next_id += 1
        return self.confirmed()

    def confirmed(self) -> list[Track]:
        # Includes tracks missed in the last few frames: a queued car must not vanish
        # from the count, and end its green, because of one missed detection.
        return [t for t in self.tracks if t.hits >= self.min_hits]


@dataclass
class ZoneCounter:
    """Turns confirmed tracks into what the policy needs, per phase:
    vehicles in the zones now, and vehicles that entered a zone in the last `gap` s."""

    zones: list[Zone]
    num_phases: int
    gap: float = 3.0
    _entries: list[tuple[float, int]] = field(default_factory=list)

    def update(self, tracks: list[Track], now: float) -> tuple[list[float], list[float]]:
        waiting = [0.0] * self.num_phases
        for t in tracks:
            zone = next((z for z in self.zones if z.contains(t.box)), None)
            name = zone.name if zone else None
            if name and name != t.zone:
                self._entries.append((now, zone.phase))
            t.zone = name
            if zone:
                waiting[zone.phase] += 1
        self._entries = [(ts, p) for ts, p in self._entries if ts > now - self.gap]
        arrivals = [0.0] * self.num_phases
        for _, p in self._entries:
            arrivals[p] += 1
        return waiting, arrivals


class YoloDetector:
    """Ultralytics YOLO (install with `pip install -e ".[vision]"`). Only vehicle
    classes are kept; class names are checked against the model at start-up."""

    def __init__(self, weights: str = "yolo11n.pt", conf: float = 0.4, classes=VEHICLE_CLASSES, device: str | None = None):
        from ultralytics import YOLO

        self.model = YOLO(weights)
        names = self.model.names  # {id: name}
        unknown = [c for c in classes if c not in names.values()]
        if unknown:
            raise ValueError(f"model has no class {unknown}; it knows: {sorted(names.values())}")
        self.class_ids = [i for i, n in names.items() if n in classes]
        self.names = names
        self.conf = conf
        self.device = device

    def __call__(self, frame) -> list[Box]:
        h, w = frame.shape[:2]
        result = self.model.predict(frame, conf=self.conf, classes=self.class_ids, device=self.device, verbose=False)[0]
        return boxes_from_result(result, self.names, w, h)


def boxes_from_result(result, names: dict[int, str], width: int, height: int) -> list[Box]:
    out = []
    for xyxy, cls, conf in zip(result.boxes.xyxy.tolist(), result.boxes.cls.tolist(), result.boxes.conf.tolist()):
        x1, y1, x2, y2 = xyxy
        out.append(Box(x1 / width, y1 / height, x2 / width, y2 / height, names[int(cls)], float(conf)))
    return out
