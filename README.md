# SpatioFuse-3D: Zero-Dependency Real-Time LiDAR-Camera Sensor Fusion & 3D MOT Engine

**SpatioFuse-3D** is an ultra-low-latency, deterministic **Pure C++17** perception and spatial tracking engine engineered for autonomous driving pipelines. Built completely from scratch with **zero external runtime dependencies** (no OpenCV, Eigen, or Boost required), it implements hardware-aligned 3D linear algebra, Brown-Conrady optical distortion projection, a 6-DOF 3D Kalman Filter, and $O(N^3)$ Kuhn-Munkres (Hungarian) optimal data association.

---

## Visual Outputs (Generated Directly by Pure C++17 Engine)

### 1. LiDAR-to-Camera Perspective Projection (Depth-Encoded Jet Colormap)
3D LiDAR point clouds (~25,000 points/frame) transformed via $SE(3)$ extrinsic calibration and projected onto the 2D image plane with radial/tangential lens distortion modeling:
![LiDAR Camera Projection](assets/fusion_camera_projection.png)

### 2. Bird's-Eye View (BEV) Spatial Radar & 3D Kalman Trajectory Tracking
Top-down metric occupancy map showing the ego vehicle (cyan), multi-frame Kalman trajectory estimates (amber), and tracked dynamic bounding boxes (emerald):
![BEV Radar Tracking](assets/bev_radar_tracking.png)

---

## Core Architecture & Mathematical Foundations

### 1. Hardware-Aligned Linear Algebra (`include/spatiofuse/core/math_core.hpp`)
* **Cache-Friendly Memory Layout:** 16-byte and 32-byte aligned primitives (`alignas(16) Vec3`, `alignas(32) LidarPoint`) designed to eliminate cache-line splits during high-throughput point cloud ingestion.
* **$SE(3)$ Rigid Body Transformations:** Exact $4 \times 4$ homogeneous matrix operations mapping sensor frames ($\mathbf{p}_{\text{cam}} = \mathbf{R}\,\mathbf{p}_{\text{lidar}} + \mathbf{t}$).

### 2. Physical Optical Projection (`include/spatiofuse/fusion/extrinsic_fusion.hpp`)
* **Brown-Conrady Lens Distortion Model:** Models radial ($k_1, k_2, k_3$) and tangential ($p_1, p_2$) optical aberrations prior to pinhole intrinsics mapping $(f_x, f_y, c_x, c_y)$.

### 3. 3D Multi-Object Tracking (`include/spatiofuse/tracking/`)
* **6-State Kinematic Kalman Filter:** Estimates full 3D position and velocity state vector $\mathbf{x} = [p_x, p_y, p_z, v_x, v_y, v_z]^T$ with analytical Gauss-Jordan $3 \times 3$ innovation covariance inversion ($\mathbf{S}^{-1}$).
* **Global Optimal Data Association:** Custom $O(N^3)$ **Hungarian (Kuhn-Munkres) Algorithm** (`hungarian.hpp`) solving global minimum-cost track-to-detection assignment under sensor noise and occlusion.

---

## Real-Time Benchmark Performance

Evaluated on Apple Silicon (ARM64) with `-O3` compiler optimizations across 50 consecutive 10 Hz LiDAR frames (~25,000 points/frame, $\sigma = 12\text{ cm}$ Gaussian sensor noise):

| Pipeline Stage | Mean Latency | Throughput |
| :--- | :---: | :---: |
| **LiDAR $\rightarrow$ Camera $SE(3)$ Projection** | `0.094 ms` | `~10,600 FPS` |
| **3D Kalman Filter + Hungarian Association** | `0.001 ms` | `>100,000 FPS` |
| **End-to-End Perception Pipeline** | **`0.095 ms`** | **`10,508 FPS`** |

---

## Build & Run (Single-Command Universal Build)

### Local Build (macOS / Linux)
```bash
mkdir -p build && cd build
cmake -DCMAKE_BUILD_TYPE=Release ..
make -j4
ctest --output-on-failure
./spatiofuse_demo
```

### Docker Build & Verification
```bash
docker build -t spatiofuse-3d .
docker run --rm spatiofuse-3d
```
