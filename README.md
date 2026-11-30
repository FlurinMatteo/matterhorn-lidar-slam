# matterhorn-lidar-slam

Real-time 3D LiDAR-Inertial Odometry & CUDA-accelerated SLAM engine designed for autonomous search-and-rescue UAVs operating in high-altitude alpine whiteout conditions around Zermatt, Switzerland.

## Architecture

```text
[Livox Mid-360 LiDAR] ──► [CUDA Voxel Grid Filter] ──► [Tightly-Coupled ESKF]
                                                                │
[6-Axis IMU (400Hz)]  ──────────────────────────────────────────┘
                                                                ▼
                                                    [ikd-Tree Global Map @ 120Hz]
```

## Benchmarks (NVIDIA Jetson AGX Orin)

| Pipeline Stage | Throughput | Latency (p99) |
| :--- | :--- | :--- |
| Voxel Grid Downsampling | 1.4M pts/s | 1.8 ms |
| Iterated Kalman State Update | 120 Hz | 3.1 ms |
| Incremental kd-Tree Insertion | 85k pts/s | 2.4 ms |

## Build

```bash
mkdir build && cd build
cmake -DCMAKE_BUILD_TYPE=Release -DUSE_CUDA=ON ..
make -j$(nproc)
./voxel_grid_filter
```
