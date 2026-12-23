# TrafficPulse AI

A traffic signal that reacts to the queues a camera sees. A PC runs YOLO on the video and *asks* for a green light; an Arduino Nano owns the lights and every safety rule. If the PC crashes or the camera fails, the Nano goes back to a fixed cycle.

```
camera ─► YOLO ─► lane zones ─► policy ─► serial request ─► Arduino Nano ─► lights
          (PC: smart, not trusted)                          (simple, enforces safety)
```

> **Status:** works end to end in simulation. **Not yet run on a real Nano, camera or traffic video.** Use it with LEDs on a bench, never on a real road.

## Start it

*Already installed? Go to [Start it again later](#start-it-again-later).*

You need Python 3.11 or later. Commands are for Windows PowerShell; on macOS or Linux use `.venv/bin/` instead of `.venv\Scripts\`.

**1. Install (once)**

```powershell
git clone https://github.com/shakshat27/TrafficPulse-AI.git
cd TrafficPulse-AI
python -m venv .venv
.venv\Scripts\pip install -e ".[dev]"
```

**2. Try the demo.** It needs no camera, no board and no AI model. It runs a simulated junction and prints the result in the terminal.

```powershell
.venv\Scripts\trafficpulse demo
```

**3. Watch a hostile AI try to crash a city.** This opens your browser on two identical cities, one with the safety boards and one without. Switch controllers with the buttons, and press Ctrl+C in the terminal to stop.

```powershell
.venv\Scripts\trafficpulse city --controller hostile
```

**4. Check the safety rules yourself.** This compiles the real Arduino sketch and tries every possible message in every state it can reach (a few seconds, plus compiling the first time):

```powershell
.venv\Scripts\trafficpulse prove --phases 3
```

**5. Compare it with fixed-time signals** (takes about a minute):

```powershell
.venv\Scripts\trafficpulse eval
```

## Run it on a video

**1. Add YOLO and OpenCV.** The first line removes the test-only OpenCV, which clashes with the full one:

```powershell
.venv\Scripts\pip uninstall -y opencv-python-headless
.venv\Scripts\pip install -e ".[vision]"
```

**2. Mark the lanes.** Copy `config/two-way.json` to `config/my-junction.json` and edit the zones. Each zone is a polygon with coordinates from 0 to 1 (0,0 is the top left of the picture) and belongs to one phase. Then check it:

```powershell
.venv\Scripts\trafficpulse check-config --config config/my-junction.json
```

**3. Run it.** The YOLO weights download on first use, and a window shows the annotated video:

```powershell
.venv\Scripts\trafficpulse run --source clip.mp4 --config config/my-junction.json
```

Use `--source 0` for a webcam or an `rtsp://` address for a network camera. Without `--port`, the board is simulated.

## Connect an Arduino Nano

**1. Wire LEDs, each with a resistor.** Never connect mains lamps directly.

| Phase | Red | Yellow | Green |
| --- | --- | --- | --- |
| 0 | D2 | D3 | D4 |
| 1 | D5 | D6 | D7 |
| 2 | D8 | D9 | D10 |
| 3 | D11 | D12 | **A0** |

Two phases use only D2 to D7. Phase 3's green is A0 because the Nano blinks D13 at every reset.

**2. Flash the sketch.** Open `firmware/trafficpulse_nano/trafficpulse_nano.ino` in the Arduino IDE, choose Arduino Nano and its port, and upload. For more than two phases, change `NUM_PHASES` at the top first; it must match your junction config.

**3. Close the IDE's serial monitor and run:**

```powershell
.venv\Scripts\trafficpulse run --source clip.mp4 --port COM5
```

Replace `COM5` with your board's port, shown in the Arduino IDE or Device Manager.

## Start it again later

Open a terminal in the `TrafficPulse-AI` folder. Nothing needs installing again.

```powershell
.venv\Scripts\trafficpulse demo
```

or, on a video with a simulated board:

```powershell
.venv\Scripts\trafficpulse run --source clip.mp4
```

The demo stops by itself. **To stop** `run`, press Ctrl+C in the terminal. A connected Nano then goes back to its fixed cycle.

## If it won't start, or something goes wrong

| Problem | Fix |
| --- | --- |
| `python` is not recognized | install Python from [python.org](https://www.python.org/downloads/) with "Add to PATH" ticked, then open a new terminal |
| "The system cannot find the path" or `.venv\Scripts\...` is not recognized | you are in the wrong folder, or step 1 (install) hasn't been done there |
| The lights run a fixed 25 s cycle | the board isn't hearing from the PC: check `--port`, the cable and that frames are arriving |
| The port is busy or access is denied | close the Arduino serial monitor |
| "The board has more phases than the config" | flash the sketch with a matching `NUM_PHASES` |
| No video window | run step 1 of "Run it on a video" again, or use `--no-show` |
| The lights go dark when `run` starts | opening the port reset the Nano; a 10 µF capacitor from RESET to GND is the usual cure (remove it to flash) |
| The cable or camera was unplugged | restart `run`; it doesn't reconnect by itself |

## Tests

```powershell
.venv\Scripts\python -m pytest -q
```

112 tests. They include compiling the real Arduino sketch for the PC and checking that it behaves exactly like the Python model.

## Good to know

- **In simulation, average delay is 10 to 33% lower** than with the better of two well-tuned fixed plans, in all six traffic scenarios. In three of them the unluckiest vehicle waits longer. These numbers compare policies; they don't predict real savings.
- **The safety logic is proven for 2 and 3 phases**, for messages arriving on a 0.5 s (2 phases) or 1 s (3 phases) grid. 4 phases is too large to finish. This covers the program, not the wiring. See [CHANGELOG.md](CHANGELOG.md).
- **The safety rules are on the Nano**: at least 7 s of green, 3 s yellow, 2 s all red, at most 60 s of green while others wait. The PC can't override them.
- **Missing for real use:** pedestrian signals, a hardware conflict monitor, and cover for board resets, when the lights go dark.

Safety rules, serial protocol, firmware checks and full results: [docs/details.md](docs/details.md).

Licence: GPL-3.0 (see [LICENSE](LICENSE)). The optional `vision` extra installs Ultralytics, which is AGPL-3.0.
