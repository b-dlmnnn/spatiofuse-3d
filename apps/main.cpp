#include "spatiofuse/core/math_core.hpp"
#include "spatiofuse/fusion/extrinsic_fusion.hpp"
#include "spatiofuse/fusion/photometric_adapter.hpp"
#include "spatiofuse/gpu/cuda_fusion.hpp"
#include "spatiofuse/tracking/kalman_tracker_3d.hpp"
#include <iostream>
#include <iomanip>
#include <chrono>
#include <random>

using namespace spatiofuse::core;
using namespace spatiofuse::fusion;
using namespace spatiofuse::gpu;
using namespace spatiofuse::tracking;

int main() {
    std::cout << "==============================================================\n";
    std::cout << "  SpatioFuse-3D | Illumination-Aware Fusion & 3D MOT Engine   \n";
    std::cout << "==============================================================\n";
    std::cout << "[HARDWARE] Compute Backend: "
              << (HybridFusionBackend::isCudaAvailable() ? "NVIDIA CUDA GPU (Accelerated)" : "Pure C++17 CPU (Zero-Dependency)")
              << "\n\n";

    double ambient_lux = 0.002;
    PhotometricState photo_state = PhotometricAdaptiveController::evaluateLighting(ambient_lux);

    std::cout << std::fixed << std::setprecision(3);
    std::cout << "[PHOTOMETRIC] Ortam Isigi (Lux)    : " << photo_state.ambient_lux << " lux (Ay isigi alti zifiri karanlik)\n";
    std::cout << "[PHOTOMETRIC] Kamera Foton SNR     : " << photo_state.camera_snr_db << " dB\n";
    std::cout << "[PHOTOMETRIC] Aktif LiDAR Agirligi : %" << photo_state.lidar_trust_weight * 100.0 << " (Otomatik Adaptasyon)\n\n";

    CameraIntrinsics cam_K;
    Mat4x4 T_lidar_to_cam = {{
        0.0, -1.0,  0.0,  0.0,
        0.0,  0.0, -1.0, -0.08,
        1.0,  0.0,  0.0, -0.27,
        0.0,  0.0,  0.0,  1.0
    }};

    MultiObjectTracker3D tracker;
    std::mt19937 rng(42);
    std::normal_distribution<double> sensor_noise(0.0, 0.12);

    double total_fusion_us = 0.0;
    double total_tracking_us = 0.0;
    const int num_frames = 50;
    const double dt = 0.1;

    std::vector<LidarPoint> last_cloud;
    std::vector<ProjectedPoint> projected_points;

    for (int frame = 0; frame != num_frames; ++frame) {
        double t = frame * dt;
        Vec3 car1_true(14.0 + 6.5 * t, -1.8, -0.8);
        Vec3 car2_true(32.0 - 4.0 * t,  2.1, -0.8);

        std::vector<LidarPoint> cloud;
        cloud.reserve(25000);

        for (int ix = 0; ix != 145; ++ix) {
            double x = 4.0 + ix * 0.35;
            for (int iy = -22; iy != 23; ++iy) {
                double y = iy * 0.35;
                cloud.push_back({x, y, -1.73 + sensor_noise(rng) * 0.1, 0.3});
            }
        }

        auto addVehiclePoints = [&](const Vec3& c) {
            for (int dx = -10; dx != 11; ++dx)
                for (int dy = -4; dy != 5; ++dy)
                    for (int dz = -3; dz != 4; ++dz)
                        cloud.push_back({c.x + dx * 0.2 + sensor_noise(rng), c.y + dy * 0.2 + sensor_noise(rng), c.z + dz * 0.2, 0.9});
        };
        addVehiclePoints(car1_true);
        addVehiclePoints(car2_true);

        auto t0 = std::chrono::high_resolution_clock::now();
        HybridFusionBackend::projectCloudAccelerated(cloud, cam_K, T_lidar_to_cam, projected_points);
        auto t1 = std::chrono::high_resolution_clock::now();
        total_fusion_us += std::chrono::duration<double, std::micro>(t1 - t0).count();

        std::vector<Vec3> noisy_detections = {
            {car1_true.x + sensor_noise(rng), car1_true.y + sensor_noise(rng), car1_true.z},
            {car2_true.x + sensor_noise(rng), car2_true.y + sensor_noise(rng), car2_true.z}
        };

        auto t2 = std::chrono::high_resolution_clock::now();
        tracker.step(noisy_detections, dt, photo_state.adaptive_meas_noise);
        auto t3 = std::chrono::high_resolution_clock::now();
        total_tracking_us += std::chrono::duration<double, std::micro>(t3 - t2).count();

        if (frame == num_frames - 1) last_cloud = std::move(cloud);
    }

    double avg_fusion_ms = (total_fusion_us / num_frames) / 1000.0;
    double avg_tracking_ms = (total_tracking_us / num_frames) / 1000.0;
    double total_pipeline_ms = avg_fusion_ms + avg_tracking_ms;

    std::cout << "[BENCHMARK] Ortalama Nokta Sayisi   : " << last_cloud.size() << " nokta/kare\n";
    std::cout << "[BENCHMARK] Toplam Gecikme (Latency): " << total_pipeline_ms << " ms ("
              << static_cast<int>(1000.0 / total_pipeline_ms) << " FPS)\n\n";

    std::cout << "[TRACKING] Zifiri Karanlikta Aktif 3B Nesne Durumlari (Frame 50):\n";
    for (const auto& trk : tracker.tracks()) {
        std::cout << "  -> Nesne ID #" << trk.id
                  << " | Konum: (" << trk.position().x << "m, " << trk.position().y << "m)"
                  << " | Tahmini Hiz: " << trk.speedKmh() << " km/h\n";
    }

    return 0;
}
