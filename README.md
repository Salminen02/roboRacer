# roboRacer

An F1TENTH-style autonomous racing stack: model predictive contouring control (MPCC) with
[acados](https://docs.acados.org), state estimation, lidar localization, a custom graph SLAM for
the mapping lap, and track extraction from the map. The same controller and estimation code
runs in a lightweight own simulator (raylib), in deterministic headless checks, and in
Gazebo Harmonic through ROS 2 nodes that use only real-car sensor topics.

![MPCC racing line](docs/race.gif)

First lap from a standing start on the `random22` track (own simulator, racing tuning):
the MPCC plans 5 s ahead with the whole track baked into the solver, so it brakes before
the corners, cuts them on the inside and reaches 7 m/s on the straights (car drawn 2×
size). Regenerate: `build/mpc_benchmark --duration 16 --progress-weight 8 --csv race.csv` and
`.venv/bin/python tools/race_gif.py race.csv docs/race.gif`.

```
mapping lap:   lidar + wheel speed + gyro --> follow-the-gap driver + graph SLAM --> map (PGM + YAML)
track:         map --> centerline + widths (trackextract.py) --> CSV --> spline (tracklib.py)
race:          CSV --> track baked into the acados solver --> MPCC
               lidar --> particle filter (on the SLAM map) --> EKF (gyro, wheel speed) --> MPCC
```

![SLAM map from one mapping lap](docs/slam_map.png)

The map above comes from a single mapping lap in the own simulator: the car drives the
unknown track with a lidar-only follow-the-gap driver while the graph SLAM builds the map
(simulated lidar, wheel speed and gyro noise). The track extracted from the map (red) lies
within a few centimetres of the true track (green). Regenerate with
`.venv/bin/python tools/show_mapping.py --english --save docs/slam_map.png`.

## Results

30 s headless runs (`./check.sh`, `gazebo/check.sh`).

| | own simulator | Gazebo (ROS 2, full sensor stack) |
|---|---|---|
| Racing (progress weight 8), `random22` track | 3.20 laps, 8.31 s lap (minimum-time reference: 7.85 s) | 2.75 laps, up to 7.3 m/s |
| Racing with tire-slip physics (`--dynamic`); Gazebo with true state | 3.13 laps (with EKF: 3.04) | 2.80 laps |
| Lidar localization (known map) | 1.1 cm RMS | 1.5 cm RMS |
| SLAM mapping lap, keyframe pose error | 4.3 cm RMS | 8.5 cm RMS |
| Track extracted from the SLAM map vs. true track (boundaries) | 5.1 cm RMS | 8.1 cm RMS |
| Race on the SLAM-extracted track, SLAM map localization | | 2.85 laps (known track: 2.75) |

## Features

- **MPCC** (`src/robot/controller/`): kinematic bicycle model with steering-servo lag,
  friction circle, brake limit, asymmetric track corridor, progress maximization (racing
  line). The whole track is baked into the solver at build time.
- **Tire-slip physics** (`src/robot/car_dynamics.hpp`, `--dynamic` in `roboRacer` and
  `mpc_benchmark`): dynamic single-track model with rear-wheel drive and braking, Coulomb-like
  friction pyramid as in ODE/DART and longitudinal load transfer, fitted to a Gazebo log. The MPC
  keeps its kinematic model, so the plant/model mismatch resembles Gazebo's (rear wheels slip
  ~0.4 m/s when braking; −4 m/s² commanded gives −4.5 m/s² instead of −5.4).
- **Minimum-time reference** (`tools/min_time_line.py`): offline lap-time-optimal line with the
  same vehicle model and limits (CasADi + IPOPT), compared against an MPC run lap by lap:
  `build/mpc_benchmark --duration 30 --progress-weight 8 --csv run.csv && .venv/bin/python tools/min_time_line.py --compare run.csv --plot cmp.png`.
- **Arbitrary tracks** (`tracklib.py`, `tracks/`): CSV in the F1TENTH/TUM format
  (`x, y, w_tr_right, w_tr_left`) -> periodic arc-length cubic spline, geometry checks.
  Select the track per build: `cmake -B build_x -DRR_TRACK=$PWD/tracks/x.csv`.
- **State estimation** (`src/robot/estimator/`): EKF with gyro bias, slip-aware wheel speed.
- **Lidar localization** (`src/robot/localization/`): particle filter with ray marching on a
  distance-transform map, scan latency compensation.
- **SLAM** (`src/robot/slam/`): scan-to-submap matching (Gauss-Newton on a distance field,
  odometry prior), loop closure (correlative search, degeneracy check), sparse 2D pose graph
  optimization, log-odds map in ROS `map_server` format. `tools/slam_replay` replays a
  recorded mapping lap offline.
- **Track extraction** (`trackextract.py`): distance-transform ridge following -> centerline
  and widths -> track CSV in the map frame.
- **Gazebo** (`gazebo/`): world generated from the track CSV, ROS 2 nodes `rr_mpc_node`,
  `rr_localization`, `rr_mapping`, `rr_sim_sensors` (the only simulation-specific node).

## Requirements

Tested on Ubuntu 22.04 (WSL2), g++ 11, CMake 3.22, Python 3.10.

- **acados** (built, with `acados_template` installed into your Python), tested with
  v0.5.3. Point CMake to it with `-DACADOS_DIR=<acados>` or the `ACADOS_SOURCE_DIR`
  environment variable (default `~/acados`).
- **Python**: `casadi numpy scipy matplotlib pillow` + `acados_template`. CMake uses
  `./.venv/bin/python` if it exists, otherwise `python3` (override: `-DRR_PYTHON=...`).
- Fetched automatically by CMake: Eigen 3.4, raylib 5.5.
- **Optional, for Gazebo**: ROS 2 with Gazebo Harmonic (gz sim 8) and the `ros_gz` bridge:
  Humble on Ubuntu 22.04 (`ros-humble-ros-gzharmonic`) or Jazzy on 24.04 (`ros-jazzy-ros-gz`). The ROS 2 nodes are built only if ROS 2 is
  sourced when running CMake.

```bash
python3 -m venv .venv
.venv/bin/pip install -e <acados>/interfaces/acados_template casadi numpy scipy matplotlib pillow
```

Shared constants (car, limits, walls, sensors) are in `constants.py`; `./check.sh` verifies that
the C++ defaults match.

## Build and run

```bash
source gazebo/ros_env.sh                   # optional: also builds the Gazebo/ROS 2 nodes
cmake -S . -B build -DACADOS_DIR=<acados>   # generates the solver for tracks/random22.csv (~40 s)
cmake --build build -j8

./build/roboRacer                           # own simulator with graphics (two cars)
./build/roboRacer --dynamic                 # same with tire-slip physics (closer to Gazebo)
./check.sh                                  # headless checks: model consistency, racing,
                                            # estimation, localization, SLAM on every track
./build/mapping_lap map.yaml                # mapping lap in the own simulator
.venv/bin/python tools/show_mapping.py      # mapping lap -> map and extracted track plot

./gazebo/run.sh                             # race in Gazebo (window)
./gazebo/run.sh --mapping                   # SLAM mapping lap in Gazebo
./gazebo/slam_race.sh                       # mapping lap -> track -> solver -> race,
                                            # localization on the SLAM map
./gazebo/check.sh                           # headless Gazebo checks
```

Another track: `cmake -S . -B build_hairpin -DRR_TRACK=$PWD/tracks/hairpin.csv`, then
`./gazebo/run.sh --build build_hairpin`.

## Documentation

- `docs/ARCHITECTURE.md`: design, data flow diagrams, coordinate frames, open problems.
- `docs/HISTORY.md`: measured results and lessons from moving from the own simulator to Gazebo.
- `MPC.md`: the MPCC formulation.

Code identifiers are in English; comments and the documentation above are in Finnish
(the project is developed in Finnish). Source comments document coordinate frames, units,
vector orderings and the reasons for limits.

## License

MIT, see `LICENSE`.
