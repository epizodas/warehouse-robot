# Warehouse picker

A Pioneer 3-DX with a gripper sorts coloured crates in a small warehouse hall (Webots R2025a).
Crates are left at random spots and random angles in the **receiving area** (west). The robot finds
them with its camera, picks them up one by one, and puts each one into the zone of its colour in front of
the storage rack (east). Crates it cannot recognise (yellow) go to the **CHECK** zone for a human.
It decides everything from its own sensors. Nobody tells it where the crates are.

```
 +---------------------------------------------------------------+
 | pallets          forklift (parked)                     rack   |
 | +-----------+                                       [RED  ]   |
 | | RECEIVING |  lookouts      boxes (obstacles)       [GREEN]   |
 | |  crates   |  <-- robot          worker walks |     [BLUE ]   |
 | +-----------+                                       [CHECK]   |
 |                     HOME            barrels                   |
 +---------------------------------------------------------------+
```

Everything in the hall comes from the Webots library (robot, gripper, lidar, boxes, pallets, forklift,
barrels, walking pedestrian, factory textures). The rack (`protos/StorageRack.proto`) is our own.

## Run it

```bash
webots worlds/warehouse.wbt                          # the demo: obstacles + a walking worker
WAREHOUSE_SCENARIO=odometry webots worlds/warehouse.wbt   # scenarios: see controllers/common/site_plan.py

python3 experiments/run.py --jobs 3   # all scenarios x seeds 1-3, headless -> experiments/results/*.csv
python3 experiments/plot.py           # -> charts + summary.md in experiments/results
python3 tests/test_logic.py           # quick checks, no Webots needed
```

Python packages: `numpy opencv-python pandas matplotlib`.

Settings (environment variables): `WAREHOUSE_SCENARIO` (default `demo`), `WAREHOUSE_SEED` (crate layout, default 1),
`WAREHOUSE_TIME_LIMIT` (simulated seconds, default 600), `WAREHOUSE_DEBUG=1` (robot status twice a second).
Only headless runs from `experiments/run.py` write to `experiments/results`; a run in the Webots window just
prints its result, so watching the demo never changes the measured data.

## Code (about 800 lines, comments in Lithuanian)

| file | what it does |
|---|---|
| `controllers/bot/bot.py` | the robot's task: a state machine, one method per state |
| `controllers/bot/motion.py` | getting from A to B: odometry, obstacle stop/wait/avoid/recover |
| `controllers/bot/vision.py` | OpenCV: coloured blobs → colour name + position on the floor |
| `controllers/common/site_plan.py` | the hall plan (zones, lookouts) and the test scenarios |
| `controllers/evaluator/evaluator.py` | sets up a scenario and measures the true result |
| `experiments/run.py`, `plot.py` | run the scenarios headless, draw the charts |

## Sensors

| sensor | used for |
|---|---|
| camera (320×240) + OpenCV | find crates, tell their colour, estimate where they are on the floor, steer while approaching |
| Hokuyo lidar (on top, sees over a carried crate) | free directions, obstacle stop, telling a moving person from a box |
| 8 front sonars | low obstacles the lidar misses (ignored behind a carried crate) |
| 2 rear sonars | reversing safely |
| distance sensor between the fingers | when to close the gripper; detects pushing |
| finger motor force | did the grip work? did the crate slip out? |
| wheel encoders + IMU | odometry (distance + heading); IMU pitch corrects the camera's floor estimate |
| GPS (indoor positioning) | position; switched off in the `odometry` scenario |
