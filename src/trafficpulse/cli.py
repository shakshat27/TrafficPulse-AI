"""trafficpulse command line."""

from __future__ import annotations

from pathlib import Path

import typer

from . import config as cfg
from .policies import POLICIES

app = typer.Typer(add_completion=False, no_args_is_help=True, help="Camera-based adaptive traffic signal.")

DEFAULT_CONFIG = Path("config/two-way.json")


@app.command()
def eval() -> None:
    """Compare signal policies in the traffic simulator (offline, ~20 s)."""
    from .evaluate import main

    raise typer.Exit(main())


@app.command()
def demo(config: Path = DEFAULT_CONFIG, minutes: float = 5.0, policy: str = "actuated") -> None:
    """Closed-loop demo with no camera and no board: synthetic detections ->
    tracker -> policy -> serial protocol -> simulated board."""
    from .demo import run

    j = cfg.load(config)
    print(f"{j.name}\nphases: {', '.join(j.phases)}\n")
    out = run(j, minutes=minutes, policy=_policy(policy))
    s = out["stats"]
    print(f"\nserved {out['served']} vehicles, {out['left']} still queued; "
          f"{s.decisions} decisions, requests per phase {s.requests}, bad status lines {out['bad_lines']}")


@app.command()
def run(
    source: str = typer.Option("0", help="Camera index, or a video file path."),
    config: Path = DEFAULT_CONFIG,
    port: str = typer.Option(None, help="Serial port of the board, e.g. COM5. Omit for a simulated board."),
    weights: str = typer.Option("yolo11n.pt", help="Ultralytics weights; downloaded on first use."),
    policy: str = "actuated",
    show: bool = typer.Option(True, help="Show the annotated video window."),
) -> None:
    """Run on a camera or a video file. Needs `pip install -e ".[vision]"`."""
    import cv2

    from .link import BoardLink, SimulatedBoard
    from .runtime import Controller, run_live, run_video
    from .view import draw
    from .vision import YoloDetector

    j = cfg.load(config)
    detector = YoloDetector(weights)
    board = None
    if port:
        link = BoardLink.open(port)
    else:
        board = SimulatedBoard(j.num_phases)
        link = BoardLink(board)
        print("No --port: using a simulated board.")
    ctl = Controller(j, detector, _policy(policy), link)
    cap = cv2.VideoCapture(int(source) if source.isdigit() else source)
    if not cap.isOpened():
        raise typer.BadParameter(f"cannot open video source {source!r}")

    def view(frame, c):
        if not show:
            return True
        cv2.imshow("TrafficPulse", draw(frame, c))
        return (cv2.waitKey(1) & 0xFF) != ord("q")

    try:
        if source.isdigit():
            def read():
                ok, frame = cap.read()
                if board:
                    board.advance(50, step=50)
                return frame if ok else None
            stats = run_live(ctl, read, view)
        else:
            fps = cap.get(cv2.CAP_PROP_FPS) or 25.0

            def frames():
                while True:
                    ok, frame = cap.read()
                    if not ok:
                        return
                    yield frame
            tick = (lambda ms: board.advance(ms, step=ms)) if board else None
            stats = run_video(ctl, frames(), fps, on_tick=tick, show=view)
    finally:
        cap.release()
        cv2.destroyAllWindows()
    print(f"frames {stats.frames}, decisions {stats.decisions}, requests {stats.requests}, "
          f"camera-lost steps {stats.camera_lost}, board-silent steps {stats.board_silent}")


@app.command("check-config")
def check_config(config: Path = DEFAULT_CONFIG) -> None:
    """Validate a junction config file."""
    j = cfg.load(config)
    print(f"ok: {j.name}: {j.num_phases} phases, {len(j.zones)} zones")


def _policy(name: str):
    if name not in POLICIES:
        raise typer.BadParameter(f"policy must be one of {sorted(POLICIES)}")
    return POLICIES[name]()


if __name__ == "__main__":
    app()
