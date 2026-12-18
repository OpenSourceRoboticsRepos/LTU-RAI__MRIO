# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

MRIO — 2-stage Multi-Radar Inertial Odometry for ground robots in subterranean terrain (ICRA 2026,
"How IMU Drift Influences Multi-Radar Inertial Odometry for Ground Robots in Subterranean Terrains",
arXiv 2602.24192). Six TI IWR6843AOP mmWave radars + a VectorNav/Pixhawk IMU on a Pioneer 3-AT.
Pure Python ROS 2 nodes; no dataset is released with the repository.

## Layout

- `mrio/` — ament_python package (only installs `config/` and `launch/`; the nodes have no entry points).
  - `mrio/mrio/filter_and_merge_pcl.py` — subscribes to each radar `PointCloud2` (x,y,z,velocity), transforms to `base_link` via TF, radius/height filter, merges at `radarPublishPeriod` → `rio/merged_pcl`.
  - `mrio/mrio/estimate_ego_velocity_from_doppler.py` — least squares (optional sklearn RANSAC) of `u_i · v = -doppler_i` → `rio/ego_velocity[_with_cov]`.
  - `mrio/mrio/ekf.py` — generic EKF (model class supplies f, F, h, H).
  - `mrio/mrio/ekf_stage1.py` — 1-state EKF (v_x) fusing IMU acc_x with radar v_x; differentiates + moving-averages v_x → bias-compensated acc_x on `rio/stage1/acc_x`.
  - `mrio/mrio/ekf_stage2.py` — 4-state EKF (p_x, p_y, v_x, yaw); input acc_x (stage-1 output if available, else raw IMU) and gyro z; updates with radar v_x and AHRS yaw → `rio/odometry/pose|twist`, TF `odom→base_link`.
  - `mrio/mrio/mapping.py` — accumulates merged clouds in `odom` → `rio/mapping/map` every 30 clouds.
  - `mrio/config/default.yaml`, `radar_setup_6radars.yaml` — parameters / radar topics and radii.
  - `mrio/launch/static_tf_launch.py` — Pioneer sensor extrinsics; `mrio_launch.yml` — tmuxinator launcher.
- `rio_msgs/` — `StateWithCovarianceStamped.msg` (ament_cmake).

## Build / run (native)

```
colcon build --base-paths <repo>          # builds rio_msgs + mrio (config share dir is needed)
ros2 launch mrio static_tf_launch.py
cd mrio/mrio && python3 ekf_stage1.py --ros-args --params-file ../config/default.yaml   # etc.
```
Nodes must be started from `mrio/mrio/` (or with it on `PYTHONPATH`) because stage 1/2 do `from ekf import EKF`.
Deps: `python3-sklearn`, `ros-<distro>-tf-transformations`, `sensor_msgs_py`, `example_interfaces`.

## Docker (replication)

- `Dockerfile` (ROS 2 Humble `ros:humble-ros-base`, colcon `--parallel-workers 3`, non-root user `mrio`).
- `docker/run_demo.sh` (default CMD) runs `docker/demo.launch.py` twice: full MRIO, then `stage1:=false`;
  prints a comparison table and `[demo] RESULT: PASS|FAIL` (verdict of the full MRIO run: all stages
  publish, map non-empty, final drift < 5 % of distance).
- `docker/sim_radar_imu.py` — synthetic 6-radar Doppler clouds + biased IMU (extrinsics read from the
  upstream static TFs) on a ~32 m loop, and the evaluator (ATE, final drift, velocity/acc errors,
  IMU-only dead-reckoning baseline). Env: `MRIO_DEMO_OUT`, `MRIO_SIM_ACC_BIAS`, `MRIO_SIM_DOPPLER_SIGMA`,
  `MRIO_DEMO_VERBOSE=1` (show the upstream nodes' console output).

```
docker build -t osrr/ltu-rai__mrio:demo .
docker run --rm -e ROS_DOMAIN_ID=84 osrr/ltu-rai__mrio:demo
```

## Gotchas

- `default.yaml` keys `odometryFrame` and `egoVelocityWithCovTopic` do not match the declared
  parameter names (`odomFrame`, `egoVelocityWithCovarianceTopic`); they are ignored, the defaults coincide.
- On Humble every node prints an `RCLError: rcl_shutdown already called` traceback on Ctrl-C/launch
  shutdown (`rclpy.shutdown()` after the signal handler already shut down) — harmless.
