# TrafficPulse AI

A camera-driven traffic signal controller. A PC runs YOLO on a camera that looks
at the queues, decides which phase should be green, and *asks* a small
controller board (Arduino Nano) for it. The board owns the lights and every
safety rule, so a crashed PC, a lost camera or a corrupted serial line can
make the signal less clever but never unsafe.

```
camera ─► YOLO ─► tracker ─► lane zones ─► policy ─► $REQ over serial ─► board: sequencer ─► lamps
  (PC: the "smart but untrusted" half)                                     (the "dumb but safe" half)
```

> **Status:** simulated and tested end to end. **Not yet run on real hardware
> or on real traffic footage.** The firmware is verified against a Python
> model by a differential test (below), not on a Nano.

## Why it is built this way

The 2025 prototype counted "phone" detections in the left and right half of the
frame every 5 s and sent `L` or `R` to the Nano. That's a fine demo, but as
a signal controller it had no minimum green, no yellow, no all-red clearance and no
plan for the PC going away. Real controllers separate the two concerns: detection
and optimisation can be fancy, but the conflict and timing rules live in a small,
boring, independently checkable unit. This rebuild does the same.

## Safety rules (enforced on the board)

| rule | value |
| --- | --- |
| power-up | all red for 3 s, then phase 0 in fixed-time mode |
| minimum green before any change | 7 s |
| every change | green → yellow 3 s → all red 2 s → next green |
| maximum green while another phase exists | 60 s, whatever the PC asks |
| maximum red | a phase red for 120 s is served next |
| PC silent for 3 s (no valid message) | fixed-time cycle, 25 s per phase, until messages return |
| one signal head | exactly one lamp lit, always (checked every step in the diff test) |

The PC can only pick *which* phase it wants next. It cannot shorten a yellow,
skip the all-red, or hold a green forever.

## Serial protocol

9600 baud, ASCII lines with an NMEA-style XOR checksum. Corrupted, truncated,
oversized or out-of-range lines are dropped by both ends. A dropped request
is just a missed heartbeat.

```
PC → board   $REQ,<seq>,<phase>*CS     request a phase (also a heartbeat)
             $HB,<seq>*CS              heartbeat only
board → PC   $STA,<seq>,<A|F>,<phase>,<G|Y|R>,<elapsed_ms>*CS
             after each valid message and every 500 ms
```

## How the firmware is checked without a board

The real sketch, `firmware/trafficpulse_nano/trafficpulse_nano.ino`, is compiled
for the PC against a ~30-line fake Arduino API (`firmware/host/`). The
Python twin (`SimulatedBoard`) runs next to it on the same fuzzed byte stream.
The stream covers valid traffic, long silences, flipped bytes, truncation, CRLF,
lines split across reads, lines at the 64-character limit, out-of-range phases
and lowercase checksums. Both must produce **identical lamps and identical
serial output at every 100 ms step**: 6 hours of fuzzed input across 2, 3 and 4 phases.

To check that the test can actually fail, I mutated the sketch four ways:
yellow 3.0 → 3.1 s, an off-by-one in the line-length limit, rejecting lowercase hex,
and `<=` → `<` in the heartbeat timeout. The test caught every one. The
off-by-one survived the first fuzzer and needed the length-boundary case to be added.

The simulator, demo and runtime all use the same twin, so what the eval
measures is the rule set the board runs.

## Does adaptive control help? (offline eval)

`trafficpulse eval` runs a queueing simulator of one intersection. It uses Poisson
arrivals, 2 s saturation headway and 2 s start-up loss, plus a noisy camera
model: 90% detection, a few phantoms, and only the first 15 queued vehicles visible.
It runs 10 seeds × 1 hour per scenario through the firmware's own sequencer.
The baseline is a fixed-time plan tuned with **Webster's method** for that
scenario's average flows, which is what a competent traffic engineer would set.

Mean / worst vehicle delay in seconds:

| scenario | fixed 25 s | Webster fixed | old rule (greedy) | **actuated** | pressure |
| --- | ---: | ---: | ---: | ---: | ---: |
| balanced 360 veh/h × 4 | 15.0 / 52 | 12.6 / 60 | 11.3 / 60 | **11.2 / 51** | 11.1 / 53 |
| main 720 / side 144 | 39.2 / 211 | 11.0 / 62 | 10.4 / 71 | **10.5 / 71** | 10.8 / 78 |
| main-road peak | 26.9 / 194 | 23.2 / 186 | 11.0 / 80 | **10.8 / 72** | 10.7 / 81 |
| side-street surge, 15 min | 27.1 / 197 | 76.3 / 487 | 12.8 / 143 | **11.2 / 74** | 13.5 / 115 |
| night | 12.3 / 39 | 7.9 / 24 | 6.6 / 33 | **6.8 / 26** | 6.8 / 26 |
| 3 phases incl. protected left | 41.6 / 232 | 20.5 / 109 | 16.1 / 151 | **15.1 / 132** | 16.6 / 110 |

What this does and doesn't show:

- **Responding to detections beats any fixed plan when traffic changes.**
  Webster's plan is tuned for the hour's average, so the surge breaks it badly:
  its mean delay is 76 s, against 11 s for actuated. With steady traffic the gain is
  small, 2–12%.
- **Simple actuated gap-out is the default.** It ends a green after a 3 s lull if
  someone else is waiting. I also built a queue-pressure policy with aging and hysteresis.
  It wins on 95th-percentile delay in most scenarios, but it loses on the mean in the
  surge and on worst case almost everywhere. The extra complexity didn't pay for itself,
  so it is kept as an option, not the default.
- **The old prototype's rule does fine here only because the board now does
  the safety work.** "Every 5 s, switch to the busier side" runs inside the
  sequencer's minimum green, yellow and all-red. On its own it had none of those.
- The simulator uses textbook values, not a calibrated model of a real junction,
  and the camera model is my assumption. The numbers compare policies with each other.
  They do not predict real-world savings.

## Quick start

```bash
python -m venv .venv && .venv/Scripts/activate      # or source .venv/bin/activate
pip install -e ".[dev]"

trafficpulse demo                 # closed loop, no camera, no board (synthetic detections)
trafficpulse eval                 # the table above (~20 s)
pytest                            # 55 tests; the firmware diff test needs `pip install ziglang`

pip install -e ".[vision]"        # Ultralytics + OpenCV, for real video
trafficpulse run --source clip.mp4                 # video file, simulated board
trafficpulse run --source 0 --port COM5            # webcam + a real board
trafficpulse check-config --config config/my-junction.json
```

`run` keeps only the COCO vehicle classes (car, motorcycle, bus, truck) and checks
those names against the model at start-up. The prototype's `"phone"` filter matched
nothing, because COCO's class is `"cell phone"`.

### Junction config

Zones are polygons in normalised image coordinates (0..1). A vehicle belongs to
the zone that contains its *bottom-centre*, where it touches the road, so a tall
truck leaning over a lane line still counts in its own lane. Each zone belongs to a
phase, and a phase with no zone is rejected, because it could never be requested.
See `config/two-way.json`.

### Wiring (2 phases)

Phase *p* drives red, yellow and green on pins `2+3p`, `3+3p` and `4+3p` (D2–D7 for two phases,
up to D13 for four). Use LEDs with resistors or a driver board, never mains lamps
directly. Build with `-DNUM_PHASES=3` (or edit the `#define`) for more phases.

## Layout

```
src/trafficpulse/
  sequencer.py   the board's safety rules (Python model of the sketch)
  protocol.py    framing, checksums, the firmware-exact parser
  link.py        BoardLink (pyserial) and SimulatedBoard (the firmware twin)
  vision.py      zones, IoU tracker, zone counter, YOLO wrapper
  policies.py    fixed-time, Webster, greedy (old rule), actuated, pressure
  runtime.py     camera → policy → board loop; goes silent when the camera is lost
  sim.py         intersection queueing simulator + scenarios
  evaluate.py    the policy comparison
  demo.py        synthetic camera for the closed-loop demo
firmware/trafficpulse_nano/   the Arduino sketch
firmware/host/                fake Arduino API + harness for the diff test
```

## Not done / known limits

- No run on a real Nano, real lamps or real footage yet. The first hardware step
  is to flash the sketch, wire LEDs and run `trafficpulse run --port COMx` on a clip.
- No pedestrian phases or push buttons, and no conflict monitor (a hardware
  check that two conflicting greens never light together; here only the sketch's
  logic prevents it).
- The tracker is a plain IoU matcher, enough for slow queues but not for fast
  crossing traffic.
- The board's 120 s maximum-red can serve an empty phase, because the board has no
  detectors. That is the price of a guarantee that doesn't depend on the PC.

Licence: GPL-3.0 (see LICENSE). The optional `vision` extra installs Ultralytics,
which is AGPL-3.0.
