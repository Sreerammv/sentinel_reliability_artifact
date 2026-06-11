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

## Requirements

ROS 2 Humble · `rclpy` · `sensor_msgs` · `std_msgs` · `numpy`. CPU-only.

## License

Apache-2.0.
