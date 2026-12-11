# SpatioFuse-3D: Photon-Budget SNR-Adaptive LiDAR–Camera Sensor Fusion & 3D MOT Engine

**SpatioFuse-3D** is a zero-dependency **Pure C++17 & CUDA** spatial perception and 3D Multi-Object Tracking (MOT) engine. Built from scratch without external runtime dependencies (no OpenCV, Eigen, or Boost), it bridges radiometric photon-budget modeling from [OptoCalib-Lab](https://github.com) with $SE(3)$ extrinsic projection, Brown-Conrady lens distortion, a 6-DOF 3D Kalman Filter, and $O(N^3)$ Kuhn-Munkres (Hungarian) optimal data association.

> **Evaluation Scope:** All benchmarks, visualizations, and consistency checks in this repository are evaluated on deterministic synthetic driving scenarios with controlled Gaussian/Poisson noise models and known ground-truth kinematics.

---

## Visual Outputs (Generated Directly by Pure C++17 Engine)

### 1. Low-Light (`0.02 Lux`) Sensor Degradation vs. Active LiDAR Projection
Synthetic comparison under low illuminance (`0.02 lux`, $f/1.8$, $3.75\,\mu\text{m}$ pixel pitch, $10\text{ ms}$ exposure): **Top:** Passive camera frame dominated by photon shot noise and read noise. **Bottom:** Depth-encoded 3D LiDAR point cloud projected onto the camera plane via $SE(3)$ calibration:
![Low-Light Sensor Comparison](assets/starlight_night_vision_comparison.png)

### 2. LiDAR-to-Camera Perspective Projection (Depth-Encoded Jet Colormap)
3D LiDAR point clouds (~25,000 points/frame) transformed via $SE(3)$ extrinsic calibration and projected onto the 2D image plane with radial/tangential Brown-Conrady lens distortion modeling:
![LiDAR Camera Projection](assets/fusion_camera_projection.png)

### 3. Bird's-Eye View (BEV) Spatial Occupancy & 3D Kalman Trajectory Tracking
Top-down metric map illustrating the ego vehicle (cyan), multi-frame 3D Kalman state estimates (amber), and tracked dynamic bounding boxes (emerald):
![BEV Radar Tracking](assets/bev_radar_tracking.png)

---

## Mathematical & Physical Architecture

### 1. Radiometric Photon-Budget to Covariance Chain (`include/spatiofuse/fusion/photometric_adapter.hpp`)
To couple optical sensor physics with state estimation, **SpatioFuse-3D** computes expected signal photoelectrons ($S_e$) per pixel from ambient illuminance ($E_{\text{lux}}$), pixel area ($A_{\text{px}}$), lens $f$-number ($N$), scene albedo ($\rho$), exposure time ($t_{\text{exp}}$), and quantum efficiency ($\eta$):

$$\Phi_{\text{px}} = E_{\text{lux}} \cdot \kappa_{\text{vis}} \cdot A_{\text{px}} \cdot \frac{\pi \rho}{4 N^2} \cdot t_{\text{exp}}, \quad \text{SNR}_{\text{cam}} = \frac{\eta \Phi_{\text{px}}}{\sqrt{\eta \Phi_{\text{px}} + I_{\text{dark}} t_{\text{exp}} + \sigma_{\text{read}}^2}}$$

Camera 3D position uncertainty ($\sigma_{\text{cam}}$) scales inversely with $\text{SNR}_{\text{cam}}$, yielding analytical **Inverse-Variance Optimal Fusion** weights for the 3D Kalman Filter measurement covariance ($\mathbf{R}$):

$$w_{\text{LiDAR}} = \frac{\sigma_{\text{cam}}^2}{\sigma_{\text{cam}}^2 + \sigma_{\text{LiDAR}}^2}, \quad \sigma_{\text{fused}}^2 = \frac{\sigma_{\text{cam}}^2 \sigma_{\text{LiDAR}}^2}{\sigma_{\text{cam}}^2 + \sigma_{\text{LiDAR}}^2}$$

### 2. Hardware-Aligned Linear Algebra & Hybrid GPU Dispatch (`core/` & `gpu/`)
* **Cache-Line Memory Layout:** 16-byte and 32-byte aligned primitives (`alignas(16) Vec3`, `alignas(32) LidarPoint`) designed to prevent cache-line splits.
* **Optional NVIDIA CUDA Acceleration:** Auto-detects `nvcc` at CMake configuration time to dispatch parallel projection kernels (`src/gpu/fusion_kernel.cu`) with Pure C++17 CPU fallback.

### 3. 6-DOF 3D Kalman Filter & Filter Consistency Verification (`tracking/` & `tests/`)
* **Analytical State Estimation:** Tracks 3D position and velocity $[p_x, p_y, p_z, v_x, v_y, v_z]^T$ using closed-form Gauss-Jordan $3 \times 3$ innovation covariance inversion ($\mathbf{S}^{-1}$) and $O(N^3)$ Hungarian data association.
* **NEES Chi-Square Consistency (`tests/test_engine.cpp`):** Verified via Monte Carlo **Normalized Estimation Error Squared (NEES)** testing across 40 trials to ensure covariance calibration aligns with theoretical $\chi^2_3$ bounds ($\mathbb{E}[\text{NEES}] \approx 3.0$).

---

## Quantitative Benchmark & Baseline Comparison

Evaluated on Apple Silicon (ARM64, `-O3` Release) across 50 consecutive 10 Hz frames under low-light conditions (`0.02 lux`, $\sigma_{\text{cam}} = 1.45\text{ m}$, $\sigma_{\text{LiDAR}} = 0.08\text{ m}$):

### 1. Low-Light (`0.02 Lux`) 3D Position RMSE Across Fusion Baselines

| Estimation Method | 3D Position RMSE | Behavior Under Low-Light SNR Drop |
| :--- | :---: | :--- |
| **Camera-Only Baseline** | `7.375 m` | Severe degradation due to photon shot/read noise |
| **Fixed-Weight Fusion (50/50)** | `3.851 m` | Corrupted by unmodeled camera variance growth |
| **LiDAR-Only Baseline** | `0.102 m` | Unaffected by ambient illuminance |
| **SNR-Adaptive Fusion (Ours)** | **`0.103 m`** | **37× error reduction vs. fixed fusion** via inverse-variance $\mathbf{R}$ scaling |

### 2. Runtime Throughput (25,000 LiDAR Points / Frame)

| Pipeline Stage | Mean Latency | Throughput |
| :--- | :---: | :---: |
| **LiDAR $\rightarrow$ Camera $SE(3)$ + Brown-Conrady Projection** | **`0.270 ms`** | **`3,699 FPS`** |

---

## Build & Verification

```bash
mkdir -p build && cd build
cmake -DCMAKE_BUILD_TYPE=Release ..
make -j4
ctest -V
./spatiofuse_demo
```

### Docker Verification
```bash
docker build -t spatiofuse-3d .
docker run --rm spatiofuse-3d
```
