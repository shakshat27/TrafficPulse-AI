"""Annotated video overlay (OpenCV)."""

from __future__ import annotations

import cv2
import numpy as np

COLOURS = {"G": (0, 200, 0), "Y": (0, 200, 255), "R": (0, 0, 220)}


def draw(frame, controller):
    out = frame.copy()
    h, w = out.shape[:2]
    j = controller.junction
    status = controller.link.last_status
    for z in j.zones:
        pts = np.array([[int(x * w), int(y * h)] for x, y in z.polygon], np.int32)
        lamp = "R"
        if status and status.phase == z.phase and status.interval in ("G", "Y"):
            lamp = status.interval
        cv2.polylines(out, [pts], True, COLOURS[lamp], 2)
        cv2.putText(out, f"{z.name}: {controller.waiting[z.phase]:.0f}", tuple(pts[0]), cv2.FONT_HERSHEY_SIMPLEX, 0.6, COLOURS[lamp], 2)
    for t in controller.tracker.confirmed():
        b = t.box
        cv2.rectangle(out, (int(b.x1 * w), int(b.y1 * h)), (int(b.x2 * w), int(b.y2 * h)), (255, 200, 0), 1)
        cv2.putText(out, f"#{t.id} {b.label}", (int(b.x1 * w), int(b.y1 * h) - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 200, 0), 1)
    if status:
        mode = "adaptive" if status.mode == "A" else "FALLBACK (fixed-time)"
        text = f"{j.phases[status.phase]} {status.interval} {status.elapsed_ms / 1000:.0f}s  [{mode}]"
    else:
        text = "no board status"
    cv2.putText(out, text, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    return out
