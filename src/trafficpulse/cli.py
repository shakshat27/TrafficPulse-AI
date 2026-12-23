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
    """Compare signal policies in the traffic simulator (offline, about a minute)."""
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
    source: str = typer.Option("0", help="Camera index, stream URL (rtsp://...), or a video file path."),
    config: Path = DEFAULT_CONFIG,
    port: str = typer.Option(None, help="Serial port of the board, e.g. COM5. Omit for a simulated board."),
    weights: str = typer.Option("yolo11n.pt", help="Ultralytics weights; downloaded on first use."),
    policy: str = "actuated",
    show: bool = typer.Option(True, help="Show the annotated video window."),
) -> None:
    """Run on a camera or a video file. Needs `pip install -e ".[vision]"`."""
    import cv2

    from .link import BoardLink, SimulatedBoard
    from .runtime import Controller, PacedClip, run_live, run_video
    from .view import draw
    from .vision import YoloDetector

    j = cfg.load(config)
    live = source.isdigit() or "://" in source
    chosen = _policy(policy)
    cap = cv2.VideoCapture(int(source) if source.isdigit() else source)
    if not cap.isOpened():
        raise typer.BadParameter(f"cannot open video source {source!r}")
    if show:
        try:
            cv2.namedWindow("TrafficPulse")
        except cv2.error:
            raise typer.BadParameter("this OpenCV build cannot open windows (opencv-python-headless); use --no-show")
    detector = YoloDetector(weights)
    board = None
    if port:
        link = BoardLink.open(port)
    else:
        board = SimulatedBoard(j.num_phases)
        link = BoardLink(board)
        print("No --port: using a simulated board.")
    ctl = Controller(j, detector, chosen, link)
    tick = board.advance if board else None

    def view(frame, c):
        if not show:
            return True
        cv2.imshow("TrafficPulse", draw(frame, c))
        return (cv2.waitKey(1) & 0xFF) != ord("q")

    try:
        fps = cap.get(cv2.CAP_PROP_FPS)
        if not live and not 1 <= fps <= 240:  # missing or nonsense in the file header
            print(f"The file gives no usable frame rate ({fps:g}); assuming 25 fps.")
            fps = 25.0
        if live:
            def read():
                ok, frame = cap.read()
                return frame if ok else None
            stats = run_live(ctl, read, view, on_tick=tick)
        elif port:  # a real board keeps real time, so the clip must too
            stats = run_live(ctl, PacedClip(cap, fps), view)
        else:
            def frames():
                while True:
                    ok, frame = cap.read()
                    if not ok:
                        return
                    yield frame
            stats = run_video(ctl, frames(), fps, on_tick=tick, show=view)
    finally:
        cap.release()
        if show:
            cv2.destroyAllWindows()
    print(f"frames {stats.frames}, decisions {stats.decisions}, requests {stats.requests}, "
          f"camera-lost steps {stats.camera_lost}, frozen frames {stats.frozen}, board-silent steps {stats.board_silent}")


@app.command()
def city(port: int = 8090, controller: str = typer.Option("pressure", help="fixed, pressure, hostile, starver or dead"),
         demand: float = typer.Option(1.2, help="Cars entering the city per second"),
         browser: bool = typer.Option(True, help="Open the page in your browser")) -> None:
    """Live 25-junction city in the browser: the same controller with and without the safety boards."""
    import webbrowser

    from .city import CONTROLLERS
    from .cityweb import Show, serve

    if controller not in CONTROLLERS:
        raise typer.BadParameter(f"controller must be one of {sorted(CONTROLLERS)}")
    try:
        server = serve(port, Show(controller, demand))
    except OSError as e:
        raise typer.BadParameter(f"cannot use port {port} ({e.strerror}); try --port {port + 1}")
    print(f"TrafficPulse city: http://127.0.0.1:{port}  (Ctrl+C to stop)")
    if browser:
        webbrowser.open(f"http://127.0.0.1:{port}")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


@app.command()
def prove(phases: int = typer.Option(2, min=2, max=4), step_ms: int = 1000, max_states: int = 5_000_000) -> None:
    """Check the real Arduino sketch in every state it can reach, whatever the PC sends."""
    from .prove import prove_sketch

    try:
        r = prove_sketch(phases, step_ms, max_states)
    except (FileNotFoundError, ValueError) as e:
        raise typer.BadParameter(str(e))
    print(f"{r['states']:,} states, {r['transitions']:,} steps checked in {r['seconds']} s")
    print(f"longest green {r['longest_green_ms'] / 1000:g} s, longest red {r['longest_red_ms'] / 1000:g} s")
    if r["proven"]:
        print(f"PROVEN for {phases} phases: with messages arriving on a {step_ms} ms grid, nothing the PC sends breaks a rule.")
        return
    limit = r["violation"] == "state limit reached"
    print("NOT FINISHED: no rule broken so far, but not every state was visited. This is not a proof."
          if limit else f"RULE BROKEN: {r['violation']}")
    raise typer.Exit(3 if limit else 1)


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
