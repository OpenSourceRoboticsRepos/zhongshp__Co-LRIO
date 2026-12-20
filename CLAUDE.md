# CLAUDE.md

## What this is

CoLRIO (ICRA 2024, Zhong et al., DOI 10.1109/ICRA57147.2024.10611672): a ROS 2 (Foxy) package for
centralized collaborative LiDAR-ranging-inertial state estimation of a robot swarm. Each robot runs a
light front end (GICP LiDAR-inertial odometry with IMU preintegration, UWB ranging); a central server
does place recognition (ScanContext / LiDAR-Iris), outlier rejection (PCM / max-clique, GNC) and global
pose-graph optimisation (GTSAM ISAM2 / riSAM) and sends corrections back. Evaluated on the authors'
S3E multi-robot dataset (3 UGVs: Alpha, Bob, Carol) and their own campus sequences.

## Build

Native (README): Ubuntu 20.04, ROS 2 Foxy, PCL, Eigen, OpenCV, GTSAM **4.2a8** from source, then
`colcon build` in a workspace with this repo in `src/`. Undeclared runtime dependency: `ros-foxy-xacro`
(launch files run `xacro config/robot.urdf.xacro`).

## Run

- `ros2 launch co_lrio run.launch.py`: 3 robots (`robot_0..2`) + `co_lrio_concentrated_mapping` + RViz,
  parameters `config/co_lrio_params.yaml` (`use_sim_time: true`).
- `ros2 launch co_lrio run_sim.launch.py`: simulator mode (`co_lrio_sim_params.yaml`, 10 drones; no data released).
- Topics per robot (relative to the namespace): `velodyne_points`, `imu/data`,
  `nlink_linktrack_nodeframe2` (UWB, `std_msgs/Float64MultiArray`). The S3E bags publish
  `/Alpha|/Bob|/Carol/...`, so they must be remapped Alpha->robot_0, Bob->robot_1, Carol->robot_2
  (the per-robot IMU noise/extrinsics in the params file match `odom_params_s3e_a/b/c.yaml`), and a
  `/clock` must be published (Foxy's `ros2 bag play` cannot). The README's
  `ros2 bag play <bag>` does neither, which is why nothing happens (upstream issue #7).
- Results: `ros2 service call /save_files co_lrio/srv/SaveFiles "{destination: ''}"` writes
  `~/co_lrio_output/robot_<i>_tum_trajectory.txt` (keyframe poses, world frame), pose graphs (.dot) and maps (.pcd).

## Architecture

- `src/lidarOdometry.cpp` -> `co_lrio_lidar_odometry` (per robot front end, publishes
  `OptimizationRequest` keyframes with scans/descriptors/UWB ranges).
- `src/concentratedMapping.cpp` -> `co_lrio_concentrated_mapping` (server: loop detection, PCM, global
  optimisation, `/save_files` service). Helpers in `include/` (`robustOptimizer.h`, `outlierRejection.h`,
  `mapDatabase.h`, `imuPreintegration.h`, descriptors); vendored third parties in `include/third_parties`
  (fast_gicp, ikd_tree, nabo, flann, riSAM, max-clique finder).
- `msg/`, `srv/`: OptimizationRequest/Response, LoopClosure, SaveFiles.

## Docker (replication)

Untracked files added for the replication: `Dockerfile`, `docker/`.

- `Dockerfile`: `osrf/ros:foxy-desktop` (apt now from snapshots.ros.org/foxy/final) + xacro + evo 1.26 +
  GTSAM 4.2a8 + colcon build (3 jobs).
- `docker/run_demo.sh [SEQ] [RATE] [MAX_ATE]` (default CMD): fetches the S3E sequence into `/data`
  (`docker/fetch_s3e.sh`), runs `docker/headless.launch.py` (= `run.launch.py` without RViz), plays the
  bag with `docker/s3e_player.py` (sqlite reader, remaps, `/clock`), calls `/save_files`, computes ATE
  per robot with `evo_ape -a` and prints `[demo] RESULT: PASS|FAIL`.

```
docker build -t osrr/zhongshp__co-lrio:demo .
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=37 -v <data>:/data osrr/zhongshp__co-lrio:demo
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=37 -v <data>:/data osrr/zhongshp__co-lrio:demo \
    /colcon_ws/src/Co-LRIO/docker/run_demo.sh S3E_Playground_2 0.25     # paper's Table II sequence
```

The 2025 ROS2Rep image (github.com/RobInLabUJI/ROS2Rep, `co-lrio/`) builds the same stack but plays
the bag without remapping or clock, so the estimator never receives data.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/zhongshp__co-lrio:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/zhongshp__co-lrio:demo osrr/zhongshp__co-lrio:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
