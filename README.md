# SpatioFuse-3D: Sub-Lux Illumination-Aware Real-Time LiDAR-Camera Sensor Fusion & 3D MOT Engine

**SpatioFuse-3D** is an ultra-low-latency, deterministic **Pure C++17 & CUDA** perception and spatial tracking engine engineered for autonomous driving pipelines. Built completely from scratch with **zero external runtime dependencies** (no OpenCV, Eigen, or Boost required), it unifies **sub-lux photon noise modeling** (bridging radiometric calibration principles from [OptoCalib-Lab](https://github.com)) with hardware-aligned 3D linear algebra, Brown-Conrady optical distortion projection, a 6-DOF 3D Kalman Filter, and $O(N^3)$ Kuhn-Munkres (Hungarian) optimal data association.

---

## Visual Outputs (Generated Directly by Pure C++17 Engine)

### 1. Sub-Lux Zifiri Karanlık / Starlight-Free Night Vision (`0.002 Lux`)
Comparison under moonless darkness (`0.002 lux`): **Top:** Passive camera blinded by photon shot noise. **Bottom:** `SpatioFuse-3D` dynamically shifting sensor trust to 98% active LiDAR via photometric SNR adaptation to resolve road geometry and oncoming/leading vehicles in full 3D:
![Sub-Lux Night Vision Comparison](assets/starlight_night_vision_comparison.png)

### 2. LiDAR-to-Camera Perspective Projection (Depth-Encoded Jet Colormap)
3D LiDAR point clouds (~25,000 points/frame) transformed via $SE(3)$ extrinsic calibration and projected onto the 2D image plane with radial/tangential lens distortion modeling:
![LiDAR Camera Projection](assets/fusion_camera_projection.png)

### 3. Bird's-Eye View (BEV) Spatial Radar & 3D Kalman Trajectory Tracking
Top-down metric occupancy map showing the ego vehicle (cyan), multi-frame Kalman trajectory estimates (amber), and tracked dynamic bounding boxes (emerald):
![BEV Radar Tracking](assets/bev_radar_tracking.png)

---

## Core Architecture & Mathematical Foundations

### 1. Illumination-Aware Adaptive Sensor Fusion (`include/spatiofuse/fusion/photometric_adapter.hpp`)
* **Photon Shot-Noise & SNR Estimation:** Evaluates ambient illuminance ($\text{Lux}$) using Poisson photon statistics ($\text{SNR} \propto \Phi / \sqrt{\Phi + \sigma_{\text{read}}^2}$).
* **Dynamic Covariance Re-Weighting:** Automatically scales the 3D Kalman Filter measurement noise covariance ($\mathbf{R}$) and shifts sensor trust up to **98% active LiDAR** in sub-lux conditions (`< 0.05 lux`), preventing perception blindness.

### 2. Hardware-Aligned Linear Algebra & Hybrid GPU Dispatch (`core/` & `gpu/`)
* **Cache-Friendly Memory Layout:** 16-byte and 32-byte aligned primitives (`alignas(16) Vec3`, `alignas(32) LidarPoint`) designed to eliminate cache-line splits.
* **Optional NVIDIA CUDA Acceleration:** Auto-detects `nvcc` at CMake configuration time to dispatch parallel projection kernels (`src/gpu/fusion_kernel.cu`) with seamless Pure C++17 CPU fallback.

### 3. Physical Optical Projection & 3D Multi-Object Tracking (`fusion/` & `tracking/`)
* **Brown-Conrady Lens Distortion Model:** Models radial ($k_1, k_2, k_3$) and tangential ($p_1, p_2$) optical aberrations prior to pinhole intrinsics mapping $(f_x, f_y, c_x, c_y)$.
* **6-State 3D Kalman Filter & $O(N^3)$ Hungarian Algorithm:** Estimates full 3D position and velocity $[p_x, p_y, p_z, v_x, v_y, v_z]^T$ with analytical Gauss-Jordan $3 \times 3$ matrix inversion and global minimum-cost track association.

---

## Real-Time Benchmark Performance

Evaluated on Apple Silicon (ARM64) with `-O3` compiler optimizations across 50 consecutive 10 Hz LiDAR frames (~25,000 points/frame, $\sigma = 12\text{ cm}$ Gaussian sensor noise, `0.002 lux` sub-lux environment):

| Pipeline Stage | Mean Latency | Throughput |
| :--- | :---: | :---: |
| **LiDAR $\rightarrow$ Camera $SE(3)$ Projection** | `0.084 ms` | `~11,900 FPS` |
| **Photometric SNR + 3D Kalman + Hungarian** | `0.001 ms` | `>100,000 FPS` |
| **End-to-End Perception Pipeline** | **`0.085 ms`** | **`11,775 FPS`** |

---

## Build & Run (Single-Command Universal Build)

### Local Build (macOS / Linux)
```bash
mkdir -p build && cd build
cmake -DCMAKE_BUILD_TYPE=Release ..
make -j4
ctest --output-on-failure
./spatiofuse_demo
./spatiofuse_night_vision
```

### Docker Build & Verification
```bash
docker build -t spatiofuse-3d .
docker run --rm spatiofuse-3d
```
