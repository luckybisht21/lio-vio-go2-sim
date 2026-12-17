# LIO vs VIO on a simulated Unitree Go2

Comparative study of **LiDAR-inertial odometry (FAST-LIO)** and **visual-inertial odometry (VINS-Fusion)** on a simulated Unitree Go2 quadruped in Gazebo (ROS 2 Humble, inside Docker).

ARP-455 minor project, B.Tech Automation & Robotics, USAR, GGSIPU Delhi.

> Status: LIO vs VIO comparison. EKF fusion (`ros2_ws/ekf.yaml`, `ros2_ws/ekf_drive.sh`) and Nav2 navigation are future work.

## Repo layout

| Path | What it holds |
|---|---|
| `Dockerfile`, `docker-compose.yml` | The ROS 2 Humble environment |
| `ros2_ws/vio_drive.sh`, `cmp_drive.sh`, `ekf_drive.sh` | Scripts that record a rosbag while driving the robot |
| `ros2_ws/ekf.yaml` | robot_localization config (future work) |
| `ros2_ws/src/*` | Git submodules, see the next section |
| `results/` | Result plots and one evo APE output (`lio_run01_ape/`) |
| `docs/math/` | My notes on the maths and code behind each algorithm |

Raw rosbags (`*.db3`, several GB) are not in the repo.

## Upstream code and what I changed

Each repo is a submodule that points to **my fork, branch `lucky/minor-project`**.

| Submodule | Upstream | My change | Why |
|---|---|---|---|
| `VINS-Fusion-ROS2` | zinuok/VINS-Fusion-ROS2 | `relativePose()`: minimum correspondences 20 -> 12. New `go2_sim_config.yaml` and `go2_cam0_pinhole.yaml` | The simulated camera tracks few features. VINS needs topics, camera intrinsics, camera-IMU extrinsic and IMU noise for the Go2 |
| `FAST_LIO_ROS2` | Ericsii/FAST_LIO_ROS2 | `mid360.yaml`: `lidar_type` 1 -> 4, `scan_line` 4 -> 16 | The simulated LiDAR publishes a standard 16-beam point cloud, not the Livox format |
| `unitree-go2-gazebo-ros2` | YasiruDEX/unitree-go2-gazebo-ros2 | `robot_VLP.xacro`: +54 lines (front camera) | VINS needs an image stream |
| `go2` | abizovnuralem/go2_ros2_sdk | none | |

## Rebuild

```bash
git clone --recurse-submodules https://github.com/luckybisht21/lio-vio-go2-sim.git
cd lio-vio-go2-sim
# TODO: exact docker build / run commands
```

### Restart procedure

<!-- TODO: paste your exact restart procedure here (what to stop and restart before each recorded run). -->

## Experiment protocol

`ros2_ws/vio_drive.sh` records `/odometry`, `/odom/ground_truth`, `/tf` and `/tf_static`, then sends 4 cycles of velocity commands:

1. 3 s at 0.5 m/s forward with +0.3 rad/s yaw
2. 2 s at 0.1 m/s forward with -0.3 rad/s yaw

That is about 20 s, a commanded path of roughly 6.8 m, with a net commanded heading change of about 69 degrees. The speed changes between 0.5 and 0.1 m/s give the IMU acceleration to work with. Constant velocity would leave the metric scale unobservable for a monocular VIO.

Evaluation uses [evo](https://github.com/MichaelGrupp/evo) APE on translation, with SE(3) Umeyama alignment, reference `/odom/ground_truth`, estimate `/Odometry` (FAST-LIO).

```bash
# TODO: confirm the exact flags you used
evo_ape bag2 <bag_folder> /odom/ground_truth /Odometry -a --plot --save_results
```

## Results

APE translation, metres, SE(3) alignment.

| Run | Method | RMSE | Mean | Max | Notes |
|---|---|---|---|---|---|
| FAST-LIO baseline | LIO | 0.220 | 0.197 | 0.533 | |
| FAST-LIO, driven motion (run 2 / run 3) | LIO | 0.133 | | 0.258 / 0.234 | |
| `lio_run01` | LIO | 0.434 | 0.428 | 0.635 | Raw numbers in `results/lio_run01_ape/stats.json` |
| VINS-Fusion | VIO | diverged | | | TODO: add the best run's numbers |

<!-- TODO: confirm which bag each FAST-LIO row came from, and fill the empty cells. -->

Plots are in `results/plots/` (`*_raw.png` is trajectory against time, `*_map.png` is the top-down path).

## Findings

- **VINS initialization is the weak point.** Details and maths: [`docs/math/06-vins-fusion.md`](docs/math/06-vins-fusion.md).
- **VINS needs a restart for every recorded run.** <!-- TODO: one or two lines on what goes wrong otherwise. -->
- <!-- TODO: add your other failure notes -->

## Future work

- EKF fusion of LIO and VIO with `robot_localization`
- Nav2 navigation on the fused estimate
- Stereo VINS, a watchdog node, and a benchmark script that runs and scores every run automatically

## Credits

FAST-LIO (HKU-MARS), FAST_LIO_ROS2 (Ericsii), VINS-Fusion (HKUST Aerial Robotics Group), VINS-Fusion-ROS2 (zinuok), unitree-go2-gazebo-ros2 (YasiruDEX), go2_ros2_sdk (abizovnuralem), evo (Michael Grupp).
