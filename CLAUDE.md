# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

`aaucns_rio` is a ROS 1 (catkin) C++17 package from the Control of Networked Systems group (AAU
Klagenfurt) implementing Radar-Inertial Odometry for a single-chip FMCW radar (TI AWR1843, via
`ti_mmwave_rospkg`) plus an IMU, with two estimation back-ends:

- **EKF**: multi-state EKF with stochastic cloning of past poses, radar Doppler (ego-velocity)
  updates and distance-to-feature updates (incl. persistent landmarks).
- **FG** ("FgRIO", the IROS 2024 paper *Tightly-Coupled Factor Graph Formulation For Radar-Inertial
  Odometry*): sliding-window GTSAM factor graph with IMU preintegration, radar velocity factors,
  radar point-distance factors, persistent-feature factors and marginalization.

Target stack: Ubuntu 20.04, ROS Noetic, PCL 1.10, Eigen 3.4, GTSAM 4.3 (the checkout's FG headers
use the GTSAM 4.3 `NoiseModelFactorN` API).

## Build

```bash
# in a catkin workspace with ti_mmwave_rospkg and serial as siblings, GTSAM installed system-wide
catkin_make --force-cmake -DCMAKE_BUILD_TYPE=Release
```

`CMakeLists.txt` builds the bundled `external/yaml-cpp`, one static library `aaucns_rio_rio`
(EKF *and* FG sources, so GTSAM is required even for the EKF), the two replay libraries, four
executables (`aaucns_rio_node`, `aaucns_rio_fg_node`, `aaucns_rio_replay_node`,
`aaucns_rio_fg_replay_node`) and a Jacobian test (`aaucns_rio_test_radial_velocity_extrinsic_factor`).
CMake also copies `config/config.yaml` into `~/.ros`. Compile-time options are in
`include/aaucns_rio/config.h` (window size, persistent features, logging).

## Run

- Live nodes subscribe to `/ti_mmwave/radar_scan_pcl` (PointCloud2 with `x,y,z,intensity,velocity`)
  and `/mavros/imu/data_raw`, publish `/pose` and `/aaucns_rio_state`, and start after
  `rosservice call /rio_node/init_service "data: true"` (FG: `/rio_fg_node/init_service`).
  They read `config.yaml` (FG: `config_fg.yaml`) from the current working directory.
- Replay nodes read a bag directly (deterministic, no `rosbag play`), self-initialize, and write
  `replayed_<bag>` / `replayed_fg_<bag>` in the cwd with `/pose`, `/aaucns_rio_state` and the
  copied-through input and Vicon GT (`/twins_cns4/vrpn_client/raw_pose`). A roscore must be running.
  ```bash
  rosrun aaucns_rio aaucns_rio_replay_node /path/awr_6.bag            # EKF, reads ./config.yaml
  rosrun aaucns_rio aaucns_rio_fg_replay_node /path/awr_6.bag config.yaml [imu_topic] [pc2_topic] [gt_topic]
  ```
- Example bags: https://cns-data.aau.at/rio_dataset/awr_6.bag and `awr_7.bag` (~90 MB each).
  `config/config.yaml` carries the initial quaternion for awr_6; awr_7's is commented out below it.

## Architecture

- `src/rio.cpp` (`RIO`): ROS wrapper of the EKF; `state_predictor.cpp` (IMU propagation),
  `state_updater.cpp` (radar updates), `points_associator.cpp` (scan-to-scan point matching with
  the bundled Munkres solver), `velocity_provider.cpp` (RANSAC ego-velocity from Doppler),
  `state.cpp`, `pcl_conversions_rio.cpp`.
- `src/fg/rio_fg.cpp` (`RIOFg`): factor-graph back-end; factors in `include/aaucns_rio/fg/*.h`,
  `marginalization.cpp`, `imu_measurement.cpp`.
- `src/rio_replay.cpp`, `src/fg/rio_fg_replay.cpp`: bag-replay subclasses.
- `external/`: vendored yaml-cpp and munkres-algorithm.

## Docker

- `docker/Dockerfile` (upstream, kept untouched): ROS Noetic perception + Eigen 3.4 + CMake 3.28 +
  GTSAM 4.3.0 from source + `ti_mmwave_rospkg`/`serial` + `catkin_make`. Build from the repo root:
  `docker build --progress=plain -f docker/Dockerfile -t osrr/aau-cns__aaucns_rio:upstream .`
- `docker/Dockerfile.demo` (replication): layered on that image, bakes in awr_6/awr_7, runs
  `docker/demo/run_demo.bash`: both replay nodes on both bags, then `docker/demo/eval_traj.py`
  (SE(3)-aligned ATE vs. Vicon GT), printing `[demo] RESULT: PASS|FAIL`. The upstream
  `.dockerignore` hides `docker/` from a repo-root context, so build it with context `docker`:
  ```bash
  docker build --progress=plain -f docker/Dockerfile.demo -t osrr/aau-cns__aaucns_rio:demo docker
  docker run --rm --name osrr_aaucns_rio osrr/aau-cns__aaucns_rio:demo
  ```
  CPU only; options `-e DEMO_BAGS`, `-e DEMO_BACKENDS`, `-e DEMO_ATE_MAX`, `-v $PWD/out:/data/out`.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/aau-cns__aaucns_rio:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/aau-cns__aaucns_rio:demo osrr/aau-cns__aaucns_rio:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
