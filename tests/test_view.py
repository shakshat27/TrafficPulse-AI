from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from trafficpulse import config
from trafficpulse.link import BoardLink, SimulatedBoard
from trafficpulse.policies import Actuated
from trafficpulse.runtime import Controller
from trafficpulse.vision import Box, boxes_from_result

cv2 = pytest.importorskip("cv2")
ROOT = Path(__file__).resolve().parents[1]


class _T(list):
    def tolist(self):
        return list(self)


def test_boxes_from_result_normalises_and_names():
    names = {2: "car", 7: "truck"}
    res = SimpleNamespace(boxes=SimpleNamespace(xyxy=_T([[64, 48, 128, 96]]), cls=_T([7.0]), conf=_T([0.8])))
    (b,) = boxes_from_result(res, names, 640, 480)
    assert (b.x1, b.y1, b.x2, b.y2, b.label) == (0.1, 0.1, 0.2, 0.2, "truck")


def test_overlay_draws_without_error_on_a_frame():
    from trafficpulse.view import draw

    j = config.load(ROOT / "config" / "two-way.json")
    board = SimulatedBoard(2)
    ctl = Controller(j, lambda f: [Box(0.2, 0.7, 0.3, 0.9, "car", 0.9)], Actuated(), BoardLink(board))
    frame = np.zeros((360, 640, 3), np.uint8)
    for i in range(30):
        ctl.on_frame(frame, i * 0.2)
        ctl.step(i * 0.2)
        board.advance(200, step=200)
    out = draw(frame, ctl)
    assert out.shape == frame.shape and out.any() and not frame.any()
