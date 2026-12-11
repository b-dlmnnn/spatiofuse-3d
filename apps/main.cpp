#include "spatiofuse/core/math_core.hpp"
#include "spatiofuse/fusion/extrinsic_fusion.hpp"
#include "spatiofuse/fusion/photometric_adapter.hpp"
#include "spatiofuse/gpu/cuda_fusion.hpp"
#include "spatiofuse/tracking/kalman_tracker_3d.hpp"
#include <iostream>
#include <iomanip>
#include <chrono>
#include <random>
#include <cmath>

using namespace spatiofuse::core;
using namespace spatiofuse::fusion;
using namespace spatiofuse::gpu;
using namespace spatiofuse::tracking;

int main() {
    std::cout << "====================================================================\n";
    std::cout << "  SpatioFuse-3D | Photon-Budget SNR Fusion & 3D MOT Evaluation      \n";
    std::cout << "====================================================================\n";
    std::cout << "[BACKEND] Compute Dispatch: "
              << (HybridFusionBackend::isCudaAvailable() ? "NVIDIA CUDA GPU" : "Pure C++17 CPU (ARM64/x86)")
              << "\n\n";

    // 1. Radyometrik Foton Butcesi -> SNR -> Kovaryans Zinciri Analizi (Gunduz vs Dusuk Isik)
    double test_lux_levels[3] = {500.0, 1.0, 0.02};
    std::cout << "[RADIOMETRY] Photon Budget & Inverse-Variance Weighting Chain:\n";
    std::cout << std::fixed << std::setprecision(3);
    for (double lux : test_lux_levels) {
        auto m = PhotometricAdaptiveController::computeSensorCovariance(lux);
        std::cout << "  Lux: " << std::setw(7) << lux
                  << " | Photons/px: " << std::setw(8) << m.photons_per_pixel
                  << " | Cam SNR: " << std::setw(6) << m.camera_snr_db << " dB"
                  << " | sigma_cam: " << m.sigma_cam_m << " m"
                  << " | w_LiDAR: " << m.lidar_weight << "\n";
    }
    std::cout << "\n";

    // 2. 4-Way Fusion Baseline Comparison (Camera-Only vs LiDAR-Only vs Fixed vs SNR-Adaptive)
    // Dusuk isik senaryosu (0.02 lux: sigma_cam = 1.45 m, sigma_lidar = 0.08 m)
    auto low_light = PhotometricAdaptiveController::computeSensorCovariance(0.02);
    const int num_frames = 50;
    const double dt = 0.1;

    std::mt19937 rng(42);
    std::normal_distribution<double> cam_noise(0.0, low_light.sigma_cam_m);
    std::normal_distribution<double> lidar_noise(0.0, low_light.sigma_lidar_m);

    MultiObjectTracker3D trk_cam, trk_lidar, trk_fixed, trk_adaptive;
    double err_cam = 0.0, err_lidar = 0.0, err_fixed = 0.0, err_adaptive = 0.0;

    for (int f = 0; f != num_frames; ++f) {
        double t = f * dt;
        Vec3 truth(15.0 + 6.0 * t, -1.5, -0.8);

        Vec3 z_cam(truth.x + cam_noise(rng), truth.y + cam_noise(rng), truth.z + cam_noise(rng));
        Vec3 z_lidar(truth.x + lidar_noise(rng), truth.y + lidar_noise(rng), truth.z + lidar_noise(rng));

        // Sabit agirlikli fuzyon (%50 kamera, %50 LiDAR)
        Vec3 z_fixed = z_cam * 0.5 + z_lidar * 0.5;
        // Ters-varyans SNR-uyarlamali fuzyon
        double wL = low_light.lidar_weight;
        double wC = 1.0 - wL;
        Vec3 z_adaptive = z_cam * wC + z_lidar * wL;

        trk_cam.step({z_cam}, dt, low_light.sigma_cam_m * low_light.sigma_cam_m);
        trk_lidar.step({z_lidar}, dt, low_light.sigma_lidar_m * low_light.sigma_lidar_m);
        trk_fixed.step({z_fixed}, dt, 0.25);
        trk_adaptive.step({z_adaptive}, dt, low_light.fused_variance_m2);

        if (f >= 5) { // Filtre yakinsadiktan sonraki kareler
            err_cam      += std::pow((trk_cam.tracks()[0].position() - truth).norm(), 2);
            err_lidar    += std::pow((trk_lidar.tracks()[0].position() - truth).norm(), 2);
            err_fixed    += std::pow((trk_fixed.tracks()[0].position() - truth).norm(), 2);
            err_adaptive += std::pow((trk_adaptive.tracks()[0].position() - truth).norm(), 2);
        }
    }

    int eval_n = num_frames - 5;
    std::cout << "[BENCHMARK] Low-Light (0.02 Lux) 3D Position RMSE Comparison:\n";
    std::cout << "  1. Camera-Only Baseline       : " << std::sqrt(err_cam / eval_n) << " m\n";
    std::cout << "  2. Fixed-Weight Fusion (50/50): " << std::sqrt(err_fixed / eval_n) << " m\n";
    std::cout << "  3. LiDAR-Only Baseline        : " << std::sqrt(err_lidar / eval_n) << " m\n";
    std::cout << "  4. SNR-Adaptive Fusion (Ours) : " << std::sqrt(err_adaptive / eval_n) << " m\n\n";

    // 3. Projection Throughput Benchmark (~25,000 points/frame)
    CameraIntrinsics cam_K;
    Mat4x4 T_ext = {{
        0.0, -1.0,  0.0,  0.0,
        0.0,  0.0, -1.0, -0.08,
        1.0,  0.0,  0.0, -0.27,
        0.0,  0.0,  0.0,  1.0
    }};
    std::vector<LidarPoint> cloud(25000, {20.0, 1.0, -0.5, 0.8});
    std::vector<ProjectedPoint> projected;

    auto t0 = std::chrono::high_resolution_clock::now();
    for (int i = 0; i != 50; ++i) {
        HybridFusionBackend::projectCloudAccelerated(cloud, cam_K, T_ext, projected);
    }
    auto t1 = std::chrono::high_resolution_clock::now();
    double mean_ms = std::chrono::duration<double, std::milli>(t1 - t0).count() / 50.0;

    std::cout << "[THROUGHPUT] SE(3) + Brown-Conrady Projection (25k pts): "
              << mean_ms << " ms (" << static_cast<int>(1000.0 / mean_ms) << " FPS)\n";

    return 0;
}
