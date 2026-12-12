# LuxFusion-3D: Photon-Budget SNR-Adaptive LiDAR–Camera Sensor Fusion, Low-Light Enhancement & 3D MOT Engine

**LuxFusion-3D** is a zero-dependency **Pure C++17 & CUDA** spatial perception and 3D Multi-Object Tracking (MOT) engine. Built from scratch without external runtime dependencies (no OpenCV, Eigen, or Boost), it bridges radiometric photon-budget modeling from [OptoCalib-Lab](https://github.com) with **multi-frame motion-compensated LiDAR-guided low-light enhancement**, **road surface traction/slip estimation**, $SE(3)$ extrinsic projection, Brown-Conrady lens distortion, a 6-DOF 3D Kalman Filter, and $O(N^3)$ Kuhn-Munkres (Hungarian) optimal data association.

> **Evaluation Scope:** All benchmarks, visualizations, and consistency checks in this repository are evaluated on deterministic synthetic driving scenarios with controlled Gaussian/Poisson noise models and known ground-truth kinematics.

---

## Visual Outputs (Generated Directly by Pure C++17 Engine)

### 1. Low-Light (`0.005 Lux`) Perception & LiDAR-Guided Enhancement Pipeline
Four-panel end-to-end perception overview generated directly by the C++17 engine: **(1)** Raw passive camera degraded by photon shot noise at `0.005 lux`; **(2)** $SE(3)$ projected 3D LiDAR depth map; **(3)** LiDAR-guided Joint Bilateral enhanced night vision with 3D MOT bounding boxes (`ID-1: 18.4 m`, `ID-2: 27.8 m`); and **(4)** Metric Bird's-Eye View (BEV) radar with 3D Kalman trajectory predictions:
![Low-Light Perception & Enhancement Overview](assets/luxfusion_showcase.png)

### 2. LiDAR-to-Camera Perspective Projection (Depth-Encoded Jet Colormap)
3D LiDAR point clouds (~25,000 points/frame) transformed via $SE(3)$ extrinsic calibration and projected onto the 2D image plane with radial/tangential Brown-Conrady lens distortion modeling:
![LiDAR Camera Projection](assets/fusion_camera_projection.png)

### 3. Bird's-Eye View (BEV) Spatial Occupancy & 3D Kalman Trajectory Tracking
Top-down metric map illustrating the ego vehicle (cyan), multi-frame 3D Kalman state estimates (amber), and tracked dynamic bounding boxes (emerald):
![BEV Radar Tracking](assets/bev_radar_tracking.png)

---

## Mathematical & Physical Architecture

### 1. Radiometric Photon-Budget to Covariance Chain (`photometric_adapter.hpp`)
To couple optical sensor physics with state estimation, the engine computes expected signal photoelectrons ($S_e$) per pixel from ambient illuminance ($E_{\text{lux}}$), pixel area ($A_{\text{px}}$), lens $f$-number ($N$), scene albedo ($\rho$), exposure time ($t_{\text{exp}}$), and quantum efficiency ($\eta$):

$$\Phi_{\text{px}} = E_{\text{lux}} \cdot \kappa_{\text{vis}} \cdot A_{\text{px}} \cdot \frac{\pi \rho}{4 N^2} \cdot t_{\text{exp}}, \quad \text{SNR}_{\text{cam}} = \frac{\eta \Phi_{\text{px}}}{\sqrt{\eta \Phi_{\text{px}} + I_{\text{dark}} t_{\text{exp}} + \sigma_{\text{read}}^2}}$$

Camera 3D position uncertainty ($\sigma_{\text{cam}}$) scales inversely with $\text{SNR}_{\text{cam}}$, yielding analytical **Inverse-Variance Optimal Fusion** weights for the 3D Kalman Filter measurement covariance ($\mathbf{R}$):

$$w_{\text{LiDAR}} = \frac{\sigma_{\text{cam}}^2}{\sigma_{\text{cam}}^2 + \sigma_{\text{LiDAR}}^2}, \quad \sigma_{\text{fused}}^2 = \frac{\sigma_{\text{cam}}^2 \sigma_{\text{LiDAR}}^2}{\sigma_{\text{cam}}^2 + \sigma_{\text{LiDAR}}^2}$$

### 2. Motion-Compensated Low-Light Enhancement & Surface Slip Guard (`lidar_guided_enhancer.hpp`, `motion_and_slip_guard.hpp`)
* **3D SE(3) Ego-Motion Frame Alignment:** Reprojects prior low-light frames onto the current camera plane using per-pixel LiDAR depth ($Z$) and ego-velocity ($v_x \Delta t$) with bilinear interpolation to prevent temporal motion ghosting.
* **LiDAR-Guided Joint Bilateral Denoising:** Uses projected LiDAR depth discontinuities ($w_{\text{depth}} = \exp(-\Delta d^2 / 2\sigma_d^2)$) as a noise-free structural guide to sharpen vehicle boundaries while denoising uniform road/sky regions.
* **Road Surface Traction & Black-Ice Slip Estimator:** Fuses road-plane LiDAR laser reflectance intensity, ambient temperature, and kinematic wheel-vs-IMU slip ratio to estimate surface friction ($\mu \approx 0.147$ under black-ice conditions) and dynamically scale safe Time-To-Collision (TTC) margins.

### 3. 6-DOF 3D Kalman Filter & NEES Filter Consistency (`tracking/` & `tests/`)
* **Analytical State Estimation:** Tracks 3D position and velocity $[p_x, p_y, p_z, v_x, v_y, v_z]^T$ using closed-form Gauss-Jordan $3 \times 3$ innovation covariance inversion ($\mathbf{S}^{-1}$) and $O(N^3)$ Hungarian data association.
* **NEES Chi-Square Consistency (`tests/test_engine.cpp`):** Verified via Monte Carlo **Normalized Estimation Error Squared (NEES)** testing across 40 trials, achieving **Mean NEES = `2.58`** (within theoretical $\chi^2_3$ bounds around `3.0`).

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
| :--- | :---: | :--- |
| **LiDAR $\rightarrow$ Camera $SE(3)$ + Brown-Conrady Projection** | **`0.270 ms`** | **`3,699 FPS`** |

---

## Build & Verification

```bash
mkdir -p build && cd build
cmake -DCMAKE_BUILD_TYPE=Release ..
make -j4
ctest -V
./luxfusion_demo
./luxfusion_lowlight
```

### Docker Verification
```bash
docker build -t luxfusion-3d .
docker run --rm luxfusion-3d
```
