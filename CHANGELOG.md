# Changelog

## Unreleased: a safety proof and a live city (24 December 2026)

**Look at this first**

```powershell
.venv\Scripts\trafficpulse city --controller hostile
.venv\Scripts\trafficpulse prove --phases 3
```

The first opens two identical 25-junction cities in the browser. A hostile AI controls both. One has the safety boards and one doesn't. The second checks the real Arduino sketch in every state it can reach.

**New**
- `trafficpulse prove`: compiles the real sketch and tries everything the PC can do at every step (silence, heartbeat, any request) from every reachable state. It reads the lamp pins, not the sketch's own variables.
- `trafficpulse city`: live city with five controllers to switch between, two of them hostile, plus a dead PC.
- README reorganised so that starting comes first; design notes moved to `docs/details.md`.

**Results**
- Proven for 2 phases (500 ms steps, 30,897 states) and 3 phases (1 s steps, 1,945,446 states). No sequence of messages gives two greens, a short green, yellow or all-red, a green over 60 s, or an endless red (longest possible: 130 s with 3 phases).
- Simulated city, 1.2 cars per second, mean of 10 runs of 30 minutes:

| Controller | Delay per car, with boards | Dangerous switches, with boards | Dangerous switches, without |
|---|---|---|---|
| Fixed 25 s | 54.8 s | 0 | not run |
| Max pressure | 37.7 s | 0 | 4,512 |
| Hostile AI | 41.8 s | 0 | 22,642 |
| Starving AI | 357.5 s | 0 | 27 |
| Dead PC | 67.9 s | 0 | not run |

**How it was tested**
- 112 tests pass. Five deliberately broken copies of the sketch are all caught.
- The Python model and the sketch reach exactly the same number of states.

**What didn't work, and what this doesn't show**
- **4 phases isn't proven.** It stopped at 100 million states with no rule broken, which is not a proof.
- The proof covers messages arriving on a 0.5 s or 1 s grid, not every millisecond. The byte-level comparison tests cover irregular timing by sampling.
- It covers the program's logic, not wiring, resets or a broken lamp. Nothing has run on a real Nano yet.
- The boards make a bad controller safe, not good: the starving AI still causes very long queues.
- The city is a simplified grid with invented traffic and unlimited road space. It isn't a real street map.
