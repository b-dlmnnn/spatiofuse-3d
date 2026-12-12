# LuxFusion-3D

![C++17](https://shields.io)
![CUDA](https://shields.io)
![Dependencies](https://shields.io)
![License](https://shields.io)

**Zero-dependency Pure C++17 & CUDA engine for photon-budget SNR-adaptive LiDAR–Camera sensor fusion, multi-frame low-light image enhancement, and 3D Multi-Object Tracking (MOT).**

![LuxFusion-3D End-to-End Perception Overview](assets/luxfusion_showcase.png)

> **Evaluation Scope:** All benchmarks, visualizations, and consistency checks in this repository are evaluated on deterministic synthetic driving scenarios with controlled Gaussian/Poisson noise models and known ground-truth kinematics.

---

## Side-by-Side Quantitative Benchmarks

Evaluated on Apple Silicon (ARM64, `-O3` Release) across 50 consecutive 10 Hz frames under low-light conditions (`0.02 lux`, $\sigma_{\text{cam}} = 1.45\text{ m}$, $\sigma_{\text{LiDAR}} = 0.08\text{ m}$):

### 1. Low-Light (`0.02 Lux`) 3D Position RMSE Across Fusion Baselines

| Estimation Method | 3D Position RMSE | Error vs. Fixed Fusion | Behavior Under Low-Light SNR Drop |
| :--- | :---: | :---: | :--- |
| **Camera-Only Baseline** | `7.375 m` | `+91.5%` | Severe degradation due to photon shot/read noise |
| **Fixed-Weight Fusion (50/50)** | `3.851 m` | `Baseline` | Corrupted by unmodeled camera variance growth |
| **LiDAR-Only Baseline** | `0.102 m` | `-97.3%` | Unaffected by ambient illuminance |
| **SNR-Adaptive Fusion (Ours)** | **`0.103 m`** | **`-97.3% (37× better)`** | Optimal inverse-variance $\mathbf{R}$ scaling from photon budget |

### 2. Runtime Throughput & Filter Consistency

| Module / Metric | Measured Result | Specification |
| :--- | :---: | :--- |
| **LiDAR $\rightarrow$ Camera $SE(3)$ + Brown-Conrady Projection** | **`0.270 ms` (`3,699 FPS`)** | ~25,000 LiDAR points/frame, `alignas(16/32)` cache-aligned |
| **Kalman Filter NEES Consistency (`CTest`)** | **`Mean NEES = 2.58`** | 40-trial Monte Carlo check (theoretical $\chi^2_3 \approx 3.0$) |
| **Black-Ice Surface Friction Estimator** | **`µ = 0.147`** | LiDAR road reflectance + kinematic wheel-vs-IMU slip ratio |

---

## Quickstart: Single-Command Build & Verification

### Native CMake Build & Test Suite
```bash
git clone https://github.com && cd luxfusion-3d
cmake -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j4 && ctest --test-dir build -V && ./build/luxfusion_demo
```

### Portable Docker Execution
```bash
docker build -t luxfusion-3d . && docker run --rm luxfusion-3d
```

---

## Additional Visual Outputs

### LiDAR-to-Camera Perspective Projection (Depth-Encoded Jet Colormap)
![LiDAR Camera Projection](assets/fusion_camera_projection.png)

### Bird's-Eye View (BEV) Spatial Occupancy & 3D Kalman Trajectory Tracking
![BEV Radar Tracking](assets/bev_radar_tracking.png)

---

## Mathematical & Physical Architecture

### 1. Radiometric Photon-Budget to Covariance Chain (`include/spatiofuse/fusion/photometric_adapter.hpp`)
Couples optical sensor parameters from [OptoCalib-Lab](https://github.com) (pixel area $A_{\text{px}}$, lens $f$-number $N$, scene albedo $\rho$, exposure $t_{\text{exp}}$, quantum efficiency $\eta$) with Kalman measurement covariance ($\mathbf{R}$):

$$\Phi_{\text{px}} = E_{\text{lux}} \cdot \kappa_{\text{vis}} \cdot A_{\text{px}} \cdot \frac{\pi \rho}{4 N^2} \cdot t_{\text{exp}}, \quad \text{SNR}_{\text{cam}} = \frac{\eta \Phi_{\text{px}}}{\sqrt{\eta \Phi_{\text{px}} + I_{\text{dark}} t_{\text{exp}} + \sigma_{\text{read}}^2}}$$

$$w_{\text{LiDAR}} = \frac{\sigma_{\text{cam}}^2}{\sigma_{\text{cam}}^2 + \sigma_{\text{LiDAR}}^2}, \quad \sigma_{\text{fused}}^2 = \frac{\sigma_{\text{cam}}^2 \sigma_{\text{LiDAR}}^2}{\sigma_{\text{cam}}^2 + \sigma_{\text{LiDAR}}^2}$$

### 2. Motion-Compensated Low-Light Enhancement & Surface Slip Guard
* **3D $SE(3)$ Ego-Motion Frame Alignment (`motion_and_slip_guard.hpp`):** Reprojects prior low-light frames onto the current camera plane using per-pixel LiDAR depth ($Z$) and ego-velocity ($v_x \Delta t$) with bilinear interpolation to prevent temporal motion ghosting.
* **LiDAR-Guided Joint Bilateral Denoising (`lidar_guided_enhancer.hpp`):** Uses projected LiDAR depth discontinuities ($w_{\text{depth}} = \exp(-\Delta d^2 / 2\sigma_d^2)$) as a noise-free structural guide to sharpen vehicle boundaries while denoising uniform road/sky regions.
* **6-DOF 3D Kalman Filter & $O(N^3)$ Hungarian Association (`tracking/`):** Tracks $[p_x, p_y, p_z, v_x, v_y, v_z]^T$ using closed-form Gauss-Jordan $3 \times 3$ innovation covariance inversion ($\mathbf{S}^{-1}$).
