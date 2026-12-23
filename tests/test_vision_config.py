import json
from pathlib import Path

import pytest

from trafficpulse import config
from trafficpulse.vision import Box, Tracker, Zone, ZoneCounter, iou, point_in_polygon

ROOT = Path(__file__).resolve().parents[1]
SQUARE = [(0.0, 0.5), (0.5, 0.5), (0.5, 1.0), (0.0, 1.0)]


def car(x, y, w=0.1, h=0.1, label="car"):
    return Box(x, y, x + w, y + h, label, 0.9)


def test_point_in_polygon_and_anchor():
    assert point_in_polygon(0.25, 0.75, SQUARE)
    assert not point_in_polygon(0.75, 0.75, SQUARE)
    z = Zone("left", 0, SQUARE)
    # a tall truck whose top is outside the zone but whose wheels are inside counts
    assert z.contains(Box(0.2, 0.1, 0.3, 0.8, "truck", 0.9))
    # a box whose body overlaps but whose wheels are in the other lane does not
    assert not z.contains(Box(0.45, 0.6, 0.65, 0.8, "car", 0.9))


def test_zone_validation():
    with pytest.raises(ValueError):
        Zone("bad", 0, [(0, 0), (1, 1)])
    with pytest.raises(ValueError):
        Zone("bad", 0, [(0, 0), (2, 0), (1, 1)])


def test_iou():
    a = car(0, 0)
    assert iou(a, a) == pytest.approx(1)
    assert iou(a, car(0.5, 0.5)) == 0


def test_tracker_confirms_after_two_hits_and_keeps_ids():
    tr = Tracker()
    assert tr.update([car(0.1, 0.6)]) == []  # one frame: unconfirmed
    (t,) = tr.update([car(0.11, 0.6)])
    assert t.id == 1
    (t2,) = tr.update([car(0.12, 0.61)])
    assert t2.id == 1


def test_tracker_drops_one_frame_flicker_and_survives_short_occlusion():
    tr = Tracker(max_misses=3)
    tr.update([car(0.1, 0.6), car(0.7, 0.1)])  # second is a one-frame false positive
    tr.update([car(0.1, 0.6)])
    assert [t.id for t in tr.confirmed()] == [1]
    for _ in range(3):
        tr.update([])  # occluded
    (t,) = tr.update([car(0.1, 0.6)])
    assert t.id == 1


def test_zone_counter_counts_waiting_and_entries_once():
    zones = [Zone("left", 0, SQUARE), Zone("right", 1, [(0.5, 0.5), (1, 0.5), (1, 1), (0.5, 1)])]
    zc = ZoneCounter(zones, 2, gap=3.0)
    tr = Tracker()
    tr.update([car(0.1, 0.6), car(0.7, 0.6)])
    for i in range(5):  # same two cars, 5 frames
        w, a = zc.update(tr.update([car(0.1, 0.6), car(0.7, 0.6)]), now=i * 0.2)
    assert w == [1, 1] and a == [1, 1]  # entered once each, not once per frame
    w, a = zc.update(tr.update([car(0.1, 0.6), car(0.7, 0.6)]), now=10.0)
    assert a == [0, 0]  # entries older than the gap are forgotten


def test_example_config_loads():
    j = config.load(ROOT / "config" / "two-way.json")
    assert j.num_phases == 2 and len(j.zones) == 2


@pytest.mark.parametrize(
    "data, msg",
    [
        ({"phases": ["a"], "zones": []}, "2 to 4"),
        ({"phases": ["a", "b"], "zones": [{"name": "z", "phase": "c", "polygon": SQUARE}]}, "unknown phase"),
        ({"phases": ["a", "b"], "zones": [{"name": "z", "phase": "a", "polygon": SQUARE}]}, "no zone"),
        ({"phases": ["a", "b"], "zones": [{"name": "z", "phase": p, "polygon": SQUARE} for p in "ab"]}, "same name"),
    ],
)
def test_bad_configs(data, msg):
    with pytest.raises(ValueError, match=msg):
        config.parse(json.loads(json.dumps(data)))
