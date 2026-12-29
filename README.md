# ShelfSentinel — uncertainty-aware warehouse AGV twin

**Cyberwave Builders Program, Cohort 3 · Simulation Track**

Warehouse AGVs fail in messy aisles in two ways: they clip people, or they
stop dead and block the aisle. ShelfSentinel is a digital twin of a
differential-drive AGV that does neither: it localizes itself under sensor
noise, predicts who will cross its path, brakes *before* contact, and
replans around persistent blockers.

![ShelfSentinel replay](assets/screenshot.png)

## Measured results (reproduce them yourself)

50 randomized messy-aisle episodes — dynamic pedestrians + a forklift,
noisy odometry, 15% beacon dropouts, random wheel-slip events:

| | Safety shield ON | Baseline (shield OFF) |
|---|---|---|
| Success (3 picks + dock, 0 collisions) | **98%** | 58% |
| Total collisions | **0** | 25 |
| Near misses | 42 | 76 |
| Mean episode time | 73.4 s | 61.8 s |
| Localization RMSE | 5.5 cm | 5.4 cm |

The shield trades ~12 s per episode for zero contact. That is the point:
in a real warehouse, one clip costs more than twelve seconds.

Demo run (seed 42): 3 picks, 74.7 s, 57.4 m, 0 collisions, 4 replans,
6 shield brakes, min clearance 0.35 m. Full replay log:
`results/demo-run.json`; benchmark: `results/benchmark.json`.

## How it works

```mermaid
flowchart LR
  O[Noisy odometry] --> K[Kalman filter]
  B[Beacon ranges, 15% dropout] --> K
  K --> A[A* planner, inflated grid]
  A --> P[Pure-pursuit tracking]
  H[Pedestrians + forklift] --> S[CPA safety shield]
  P --> S
  S -->|brake / replan| A
  S --> R[AGV: accel limits, payload, battery]
```

- **Kinematics**: differential drive with acceleration limits that shrink
  as payload grows (8 kg per pick), battery drain scaled by load, random
  wheel-slip events.
- **Localization**: Kalman fusion of noisy odometry with 2 Hz beacon
  ranging (σ=8 cm, dropouts) → 5.5 cm RMSE. The controller drives on the
  *estimate*, not ground truth.
- **Planning**: A* on a 0.5 m inflated occupancy grid; replans around
  dynamic blockers after 2.5 s, plus a stall watchdog.
- **Safety shield**: closest-point-of-approach prediction over 2.5 s of
  relative motion + a braking-distance envelope. Pedestrians step aside
  and the forklift's safety scanner brakes, as in a real aisle — the
  baseline gets the same courtesy and still collides 25 times.
- **Replayable**: every run emits a JSON frame log; `index.html` replays
  the real recorded run, and the demo video is rendered from that log.

## Run it (no dependencies, no hardware)

```bash
python3 sim.py --seed 42                 # one episode, JSON metrics
python3 sim.py --seed 42 --record results/demo-run.json
python3 sim.py --benchmark 50            # shield vs baseline
python3 -m pytest tests -q               # or run tests/test_sim.py functions
python3 -m http.server 8000              # then open index.html replay
```

## Cyberwave adapter (optional)

`cyberwave_adapter.py` mirrors the twin's pose to a Cyberwave simulation
twin via the official Python SDK (`pip install cyberwave`, your own
`CYBERWAVE_API_KEY`, `cw.affect("simulation")`). The core simulation runs
fully offline without a key or hardware; without a key the adapter is an
honest no-op. No credentials are stored in this repo.

## Honest limits

2D top-down twin, not a physics-engine render; pedestrian/forklift
yielding is modelled, not learned; one AGV, no fleet coordination. The
claim is narrow and measured: predictive shielding + replanning turns a
58%-success, 25-collision baseline into 98% / 0 collisions on the same
50 randomized scenarios.

MIT licensed. Built by Jefri Maulana Saleh (Jeffboyz), Cohort 3.
