# SENTINEL — Core Reliability Extraction Pipeline

Training-free, locally-computed reliability primitives for **range-only LiDAR robots**.
A minimal ROS 2 (Humble) package that scores how much SLAM should trust the LiDAR,
frame by frame, with **no GPU and no learned model**.

This is the reference artifact accompanying the position paper
*"Failure Recovery Without the GPU: Training-Free, Locally-Computed Reliability
Primitives for Range-Only LiDAR Robots."*

## Nodes

| Node | Subscribes | Publishes | Role |
|------|------------|-----------|------|
| `reliability_monitor` | `/scan` | `/reliability/lidar` (`Float32`) | Geometric LiDAR reliability score |
| `cross_modal_consistency` | `/scan`, depth/camera | `/reliability/cross_modal` (`Float32`) | LiDAR-vs-other-modality agreement |
| `reliability_adapter` | `/reliability/lidar`, `/reliability/cross_modal`, `/scan` | `/reliability/combined` (`Float32`), `/scan_adapted` (`LaserScan`) | Fuses scores, gates the scan into SLAM with hysteresis |

### Adaptation logic (`reliability_adapter`)

```
R > 0.6 : pass scan unchanged   (SLAM trusts LiDAR fully)
R > 0.3 : inflate range noise   (SLAM trusts LiDAR less)
R < 0.3 : publish empty scan    (SLAM ignores LiDAR)
```

Hysteresis prevents rapid toggling: switch **to** degraded after `R < 0.3` for 5
consecutive frames; switch **back** after `R > 0.6` for 10 consecutive frames.

## Build & run

```bash
# from your colcon workspace src/
git clone <this-repo> sentinel_reliability
cd ..
colcon build --packages-select sentinel_reliability
source install/setup.bash
ros2 launch sentinel_reliability reliability_pipeline.launch.py
```

## Dataset

Real-robot recordings from the SENTINEL campaign (September 2026) are published as a
GitHub Release: **[bags-2026-09](https://github.com/Sreerammv/sentinel_reliability_artifact/releases/tag/bags-2026-09)**.

- **58 ROS 2 bags** (rosbag2, SQLite `.db3`), about **117 minutes** in total, packed into 8 archives (466 MB).
- **LiDAR:** SLAMTEC RPLIDAR S2M1 on `/scan` (`sensor_msgs/LaserScan`).
- **Ground truth:** OptiTrack motion capture on `/mocap/pose` and `/mocap/time_reference`.
- Some bags also carry `/sentinel/reliability`, `/sentinel/approach`, `/cmd_vel`, `/imu/data`. There is no camera or depth data.

| Archive | Bags | Duration | Contents |
|---|---:|---:|---|
| `a2_cov.tar.gz` | 6 | 14.2 min | Arena 2, `a2_cov_01_cw` … `a2_cov_06_ccw` |
| `a2_exp.tar.gz` | 6 | 10.1 min | Arena 2, `a2_exp_01_cw` … `a2_exp_06_ccw` |
| `cal.tar.gz` | 20 | 42.9 min | Calibration laps, `cal_01_ccw` … `cal_20_ccw` |
| `demo.tar.gz` | 6 | 6.2 min | Demos B and C, range-only vs SENTINEL |
| `fit.tar.gz` | 3 | 9.4 min | `fit`, `fit_2026-09-09`, `fit_built8` |
| `misc.tar.gz` | 5 | 9.6 min | `dry_covered`, `gapcheck*`, `mirror_2026-09-09`, `redate_2026-09-11` |
| `test.tar.gz` | 4 | 8.6 min | `test_01` … `test_04` |
| `train.tar.gz` | 8 | 15.6 min | `train_01` … `train_08` |

`BAGS_MANIFEST.json` lists every bag with its archive, duration, per-topic message
counts and the sha256 of every file.

```bash
gh release download bags-2026-09 --repo Sreerammv/sentinel_reliability_artifact
for f in *.tar.gz; do tar -xzf "$f"; done      # creates bags/<bag_name>/
ros2 bag info bags/cal_01_ccw
```

Replay a bag through the pipeline (the bags have no depth camera, so the adapter
uses the geometric LiDAR score alone):

```bash
ros2 launch sentinel_reliability reliability_pipeline.launch.py   # terminal 1
ros2 bag play bags/cal_01_ccw                                      # terminal 2
ros2 topic echo /reliability/combined                              # terminal 3
```

## Requirements

ROS 2 Humble · `rclpy` · `sensor_msgs` · `std_msgs` · `numpy`. CPU-only.

## License

Code: Apache-2.0 (`LICENSE`). Dataset: CC BY 4.0 (`DATA_LICENSE.md`).
