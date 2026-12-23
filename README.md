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
| one signal head | never two colours, and never two phases out of red (checked at every pin write in the tests). At a change the old lamp goes off a few microseconds before the new one comes on |

The PC can only pick *which* phase it wants next. It cannot shorten a yellow,
skip the all-red, or hold a green forever, even by flooding the serial line: the
board never waits for the port.

The lamps are dark while the board is in reset (its pins float), so a reset cuts the
running signal. See *Not done* below.

## Serial protocol

9600 baud, ASCII lines with an NMEA-style XOR checksum. Corrupted, truncated,
oversized or out-of-range lines are dropped by both ends. A dropped request
is just a missed heartbeat.

```
PC → board   $REQ,<seq>,<phase>*CS     request a phase (also a heartbeat)
             $HB,<seq>*CS              heartbeat only
board → PC   $STA,<seq>,<A|F>,<phase>,<G|Y|R>,<elapsed_ms>*CS
             in answer to valid messages (one per board loop) and every 500 ms
```

## How the firmware is checked without a board

The real sketch, `firmware/trafficpulse_nano/trafficpulse_nano.ino`, is compiled
for the PC against a small fake Arduino API (`firmware/host/`). The Python twin
(`SimulatedBoard`) runs next to it on the same fuzzed byte stream. The stream covers
valid traffic, long silences, flipped bytes, truncation, CRLF, lines split across
reads, lines at the 64-character limit, out-of-range phases and sequence numbers, and
lowercase checksums. The time between loops varies from 1 ms to 1.3 s, and two thirds of
the runs cross the point where `millis()` wraps after 49.7 days. Both must produce
**identical lamps and identical serial output after every loop**: nine runs of 36,000
loops, about 18 simulated hours in total, across 2, 3 and 4 phases.

Four things a comparison of outputs would miss are tested on the sketch directly:
lamp overlap at each `digitalWrite`, a request that outlives a silence, 49.7 days
without a message, and a PC that never stops sending on a 9600-baud line with 64-byte
buffers. The first version of the sketch failed all four.

To check that the tests can fail, I mutated the sketch 22 ways: timings, the `>=`
limits, the line-length limit, rollover-unsafe comparisons, lamp order, a blocking
reply, an unbounded read and others. The tests catch 21. Three got through at first (the exact maximum-green and maximum-red
limits, and the width of the sequence number), and a test was added or fixed for each.
The one that still survives removes the bound on how much `loop()` reads at once: now
that replies are sent outside the read loop, reading always outpaces a 9600-baud line,
so the bound is only a second line of defence.

This runs on a PC, where `int` is 32 bits. The sketch uses fixed-width types for
everything that is stored or timed, but only a run on a Nano can confirm the AVR build.

The simulator, demo and runtime all use the same twin, so what the eval
measures is the rule set the board runs.

## Does adaptive control help? (offline eval)

`trafficpulse eval` runs a queueing simulator of one intersection. It uses Poisson
arrivals, 2 s saturation headway and 2 s start-up loss, plus a noisy camera
model: 90% detection, a few phantoms, and only the first 15 queued vehicles visible.
It runs 10 seeds × 1 hour per scenario through the firmware's own sequencer. For a given
seed every policy meets exactly the same vehicles, and vehicles still queued after the
hour are run down and counted.

The baselines are fixed-time plans from **Webster's method**, one for the hour's average
flows and one for the busiest 15 minutes, which is the usual design period. In a
separate check on other seeds, scaling the better plan's greens by 0.7 to 1.7 never
improved it by more than about 6%.

Mean / worst vehicle delay in seconds. The last column compares actuated with the better
Webster plan, paired by seed, with a 95% confidence interval:

| scenario | fixed 25 s | Webster, hour | Webster, peak 15 min | old rule (greedy) | **actuated** | pressure | actuated vs better Webster |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| balanced 360 veh/h × 4 | 15.0 / 50 | 12.4 / 58 | same plan | 11.1 / 49 | **11.1 / 49** | 10.8 / 59 | −1.3 ± 0.3 s (−11%) |
| main 720 / side 144 | 52.1 / 294 | 11.5 / 66 | same plan | 10.6 / 106 | **10.4 / 89** | 10.8 / 85 | −1.1 ± 0.6 s (−10%) |
| main-road peak | 29.3 / 235 | 24.0 / 219 | 13.6 / 105 | 11.2 / 102 | **10.9 / 72** | 11.3 / 109 | −2.6 ± 0.5 s (−19%) |
| side-street surge, 15 min | 30.7 / 212 | 83.2 / 562 | 17.5 / 100 | 13.0 / 93 | **11.7 / 71** | 14.1 / 128 | −5.8 ± 1.0 s (−33%) |
| night | 12.5 / 38 | 8.2 / 23 | same plan | 7.1 / 27 | **6.9 / 25** | 6.8 / 23 | −1.4 ± 0.5 s (−17%) |
| 3 phases incl. protected left | 42.3 / 261 | 20.6 / 107 | same plan | 16.3 / 169 | **15.7 / 135** | 17.0 / 114 | −4.9 ± 0.5 s (−24%) |

What this does and doesn't show:

- **Actuated control has a lower mean delay than either Webster plan in all six
  scenarios**, by 10–33%. The surge gains most.
- **The baseline matters more than the policy.** Against a plan for the hour's average,
  the surge gain looks like 86%. Against a plan for the busiest 15 minutes it is 33%.
- **The mean is not the worst case.** With main/side, three-phase and (slightly) night traffic,
  the unluckiest vehicle waits longer under actuated control than under Webster's plan
  (89 s against 66 s, and 135 s against 107 s).
- **Simple actuated gap-out is the default.** It ends a green after a 3 s lull if
  someone else is waiting. I also built a queue-pressure policy with aging and hysteresis.
  It has the lower 95th percentile in four of the six scenarios and is slightly ahead on
  the mean in two, but it is clearly behind in the surge and with three phases. The extra
  complexity didn't pay for itself, so it is kept as an option, not the default.
- **The old prototype's rule does nearly as well here, only because the board now does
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
trafficpulse eval                 # the table above (about a minute)
pytest                            # 94 tests; the firmware diff test needs `pip install ziglang`

pip uninstall opencv-python-headless   # from [dev]; it clashes with the full OpenCV below
pip install -e ".[vision]"        # Ultralytics + OpenCV, for real video
trafficpulse run --source clip.mp4                 # video file, simulated board
trafficpulse run --source clip.mp4 --port COM5     # the same clip in real time, real board
trafficpulse run --source 0 --port COM5            # webcam + a real board
trafficpulse check-config --config config/my-junction.json
```

`run` keeps only the COCO vehicle classes (car, motorcycle, bus, truck) and checks
those names against the model at start-up. The prototype's `"phone"` filter matched
nothing, because COCO's class is `"cell phone"`.

The PC stops sending, and the board falls back to fixed time, when frames stop, when
reading blocks, when detection takes over 2 s, or when frames are bit-for-bit
identical (taken as a frozen stream). A webcam's sensor noise prevents that in normal
use, but compressed video of a still scene can trigger it. The result is fixed-time
control, not an unsafe signal.

### Junction config

Zones are polygons in normalised image coordinates (0..1). A vehicle belongs to
the zone that contains its *bottom-centre*, where it touches the road, so a tall
truck leaning over a lane line still counts in its own lane. Each zone belongs to a
phase, and a phase with no zone is rejected, because it could never be requested.
See `config/two-way.json`.

### Wiring (2 phases)

Phase *p* drives red, yellow and green on pins `2+3p`, `3+3p` and `4+3p` (D2–D7 for two phases,
up to D12 for four). The exception is phase 3's green, on A0: the Nano's bootloader
blinks D13 at every reset, which would flash a green. Use LEDs with resistors or a driver board, never mains lamps
directly. Build with `-DNUM_PHASES=3` (or edit the `#define`) for more phases.
It must match the number of phases in the junction config.

## Layout

```
src/trafficpulse/
  sequencer.py   the board's safety rules (Python model of the sketch)
  protocol.py    framing, checksums, the firmware-exact parser
  link.py        BoardLink (pyserial) and SimulatedBoard (the firmware twin)
  vision.py      zones, IoU tracker, zone counter, YOLO wrapper
  policies.py    fixed-time, Webster, greedy (old rule), actuated, pressure
  runtime.py     camera → policy → board loop, live or from a clip; goes silent when the camera is lost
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
- **Resets are not covered.** While a Nano resets (up to about 2 s in the bootloader) the
  lamps are dark, then all red for 3 s. Opening the serial port resets it if DTR goes
  high. `run` opens the port with DTR low, but whether every USB driver honours that is
  untested; a 10 µF capacitor from RESET to GND is the usual hardware cure. There is no
  watchdog either: old Nano bootloaders can loop forever after a watchdog reset.
- `run` does not reconnect: if the USB cable or the camera is unplugged, the board runs
  fixed-time until someone restarts `run`.
- Network streams are buffered by OpenCV, so with slow detection the frames can lag
  behind the road without `run` noticing.
- The tracker is a plain IoU matcher, enough for slow queues but not for fast
  crossing traffic.
- The board's 120 s maximum-red can serve an empty phase, because the board has no
  detectors. That is the price of a guarantee that doesn't depend on the PC.

Licence: GPL-3.0 (see LICENSE). The optional `vision` extra installs Ultralytics,
which is AGPL-3.0.
