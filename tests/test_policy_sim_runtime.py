import re
from pathlib import Path

from trafficpulse import config, demo, sequencer
from trafficpulse.link import BoardLink, SimulatedBoard
from trafficpulse.policies import Actuated, Adaptive, FixedTime, Greedy, Observation, webster
from trafficpulse.runtime import Controller, run_video
from trafficpulse.sim import SCENARIOS, SimConfig, simulate
from trafficpulse.vision import Box

ROOT = Path(__file__).resolve().parents[1]


def obs(t=100.0, waiting=(0, 0), arrivals=(0, 0), phase=0, interval="G", elapsed=10.0):
    return Observation(t, list(waiting), list(arrivals), phase, interval, elapsed)


def test_fixed_time_follows_its_plan():
    p = FixedTime(greens=[20.0, 10.0])
    assert p.decide(obs(elapsed=19)) == 0
    assert p.decide(obs(elapsed=20)) == 1
    assert p.decide(obs(phase=1, elapsed=10)) == 0


def test_webster_gives_busier_phase_more_green():
    g = webster([0.2, 0.04])
    assert g[0] > g[1] >= 7.0


def test_greedy_matches_old_prototype_incl_ties():
    p = Greedy(every=5)
    assert p.decide(obs(t=0, waiting=(3, 1))) == 0
    assert p.decide(obs(t=1, waiting=(0, 9))) is None  # not time yet
    assert p.decide(obs(t=5, waiting=(2, 2))) is None  # tie: no decision


def test_actuated_gaps_out_only_when_lull_and_demand():
    p = Actuated()
    assert p.decide(obs(waiting=(4, 3), arrivals=(1, 0))) == 0  # still flowing
    assert p.decide(obs(waiting=(0, 3), arrivals=(0, 0))) == 1  # lull + demand elsewhere
    assert p.decide(obs(waiting=(0, 0), arrivals=(0, 0))) == 0  # nobody waiting: rest


def test_adaptive_holds_draining_green_but_serves_after_max_wait():
    p = Adaptive(max_wait=90)
    p.decide(obs(t=0, waiting=(5, 1), interval="G"))  # phase 1 red since t=0
    assert p.decide(obs(t=30, waiting=(5, 1), arrivals=(1, 0))) == 0
    assert p.decide(obs(t=95, waiting=(5, 1), arrivals=(1, 0))) == 1


def test_sim_conserves_vehicles_and_adaptive_beats_naive_fixed():
    approaches, phases, _ = SCENARIOS["main-side"]
    cfg = SimConfig(duration=1200)
    a = simulate(approaches, phases, Adaptive(), cfg, seed=1)
    f = simulate(approaches, phases, FixedTime(greens=[25.0]), cfg, seed=1)
    for r in (a, f):
        assert r.arrived == r.departed + r.left_in_queue
    assert a.mean_delay < f.mean_delay


def test_sim_is_deterministic_per_seed():
    approaches, phases, _ = SCENARIOS["balanced"]
    cfg = SimConfig(duration=600)
    assert simulate(approaches, phases, Adaptive(), cfg, seed=3) == simulate(approaches, phases, Adaptive(), cfg, seed=3)


def test_closed_loop_demo_serves_traffic_without_bad_lines():
    j = config.load(ROOT / "config" / "two-way.json")
    out = demo.run(j, minutes=5, verbose=False)
    assert out["served"] > 20 and out["bad_lines"] == 0
    assert out["stats"].requests.get(0) and out["stats"].requests.get(1)


def test_camera_loss_stops_requests_and_board_falls_back():
    j = config.load(ROOT / "config" / "two-way.json")
    board = SimulatedBoard(2)
    ctl = Controller(j, lambda f: [] if f is None else [Box(0.2, 0.8, 0.3, 0.9, "car", 0.9)], Adaptive(), BoardLink(board))
    fps = 5.0
    frames = [0] * 100  # 20 s of camera
    run_video(ctl, frames, fps, on_tick=lambda ms: board.advance(ms, step=ms))
    assert board.seq.mode == "A"
    sent = ctl.link.seq
    # camera dies: the loop keeps stepping, but no frames arrive
    now = 20.0
    for _ in range(50):  # 10 s
        now += 0.2
        ctl.step(now)
        board.advance(200, step=200)
    assert board.seq.mode == "F"
    assert ctl.stats.camera_lost > 0
    assert ctl.link.seq - sent <= 2 * int(ctl.max_frame_age / ctl.decide_every) + 1


def test_firmware_constants_match_python_model():
    ino = (ROOT / "firmware" / "trafficpulse_nano" / "trafficpulse_nano.ino").read_text(encoding="utf-8")
    found = dict(re.findall(r"const unsigned long (\w+_MS) = (\d+);", ino))
    for name in ["MIN_GREEN_MS", "MAX_GREEN_MS", "YELLOW_MS", "ALL_RED_MS", "FIXED_GREEN_MS", "MAX_RED_MS",
                 "HEARTBEAT_TIMEOUT_MS", "STARTUP_ALL_RED_MS"]:
        assert int(found[name]) == getattr(sequencer, name), name
    assert "STATUS_EVERY_MS = 500" in ino and SimulatedBoard.STATUS_EVERY_MS == 500
