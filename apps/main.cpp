#include "spatiofuse/core/math_core.hpp"
#include "spatiofuse/fusion/extrinsic_fusion.hpp"
#include "spatiofuse/tracking/kalman_tracker_3d.hpp"
#include "spatiofuse/fusion/bev_visualizer.hpp"
#include <iostream>
#include <iomanip>
#include <chrono>
#include <random>

using namespace spatiofuse::core;
using namespace spatiofuse::fusion;
using namespace spatiofuse::tracking;

int main() {
    std::cout << "==============================================================\n";
    std::cout << "  SpatioFuse-3D | Real-Time Sensor Fusion & 3D EKF Engine     \n";
    std::cout << "==============================================================\n\n";

    // 1. KITTI Standart Kamera Kalibrasyonu ve LiDAR->Kamera SE(3) Donusumu
    CameraIntrinsics cam_K;
    Mat4x4 T_lidar_to_cam = {{
        0.0, -1.0,  0.0,  0.0,   // LiDAR Y (sol) -> Kamera -X
        0.0,  0.0, -1.0, -0.08,  // LiDAR Z (yukari) -> Kamera -Y
        1.0,  0.0,  0.0, -0.27,  // LiDAR X (ileri) -> Kamera +Z
        0.0,  0.0,  0.0,  1.0
    }};

    LidarCameraFusionEngine fusion_engine(cam_K, T_lidar_to_cam);
    MultiObjectTracker3D tracker;

    // 2. Gercekci Otonom Surus Senaryosu (50 Kare / 5 Saniye @ 10 Hz LiDAR)
    std::mt19937 rng(42);
    std::normal_distribution<double> sensor_noise(0.0, 0.12); // 12 cm LiDAR olcum gurultusu

    double total_fusion_us = 0.0;
    double total_tracking_us = 0.0;
    const int num_frames = 50;
    const double dt = 0.1; // 100 ms (10 Hz)

    std::vector<LidarPoint> last_cloud;
    std::vector<ProjectedPoint> projected_points;

    for (int frame = 0; frame < num_frames; ++frame) {
        double t = frame * dt;

        // Sahnedeki 2 hareketli aracin gercek fiziksel konumu
        Vec3 car1_true(14.0 + 6.5 * t, -1.8, -0.8); // On sag seritte uzaklasan arac (23.4 km/h)
        Vec3 car2_true(32.0 - 4.0 * t,  2.1, -0.8); // Sol seritten yaklasan arac (14.4 km/h)

        // 64-Kanal LiDAR Nokta Bulutu Sentezi (~25,000 nokta / kare)
        std::vector<LidarPoint> cloud;
        cloud.reserve(25000);

        // Yol zemini ve bariyer noktalari
        for (double x = 4.0; x < 55.0; x += 0.35) {
            for (double y = -8.0; y <= 8.0; y += 0.35) {
                cloud.push_back({x, y, -1.73 + sensor_noise(rng) * 0.1, 0.3});
            }
        }

        // Arac 1 ve Arac 2 uzerinden donen yogun LiDAR yansimalari
        auto addVehiclePoints = [&](const Vec3& c) {
            for (double dx = -2.0; dx <= 2.0; dx += 0.2)
                for (double dy = -0.9; dy <= 0.9; dy += 0.2)
                    for (double dz = -0.7; dz <= 0.7; dz += 0.2)
                        cloud.push_back({c.x + dx + sensor_noise(rng), c.y + dy + sensor_noise(rng), c.z + dz, 0.9});
        };
        addVehiclePoints(car1_true);
        addVehiclePoints(car2_true);

        // --- ASAMA A: LiDAR-Kamera Fiziksel Izdusum Benchmark ---
        auto t0 = std::chrono::high_resolution_clock::now();
        fusion_engine.projectCloud(cloud, projected_points);
        auto t1 = std::chrono::high_resolution_clock::now();
        total_fusion_us += std::chrono::duration<double, std::micro>(t1 - t0).count();

        // --- ASAMA B: 3B Kalman Filtresi Nesne Takibi Benchmark ---
        std::vector<Vec3> noisy_detections = {
            {car1_true.x + sensor_noise(rng), car1_true.y + sensor_noise(rng), car1_true.z},
            {car2_true.x + sensor_noise(rng), car2_true.y + sensor_noise(rng), car2_true.z}
        };

        auto t2 = std::chrono::high_resolution_clock::now();
        tracker.step(noisy_detections, dt);
        auto t3 = std::chrono::high_resolution_clock::now();
        total_tracking_us += std::chrono::duration<double, std::micro>(t3 - t2).count();

        if (frame == num_frames - 1) last_cloud = std::move(cloud);
    }

    // 3. Performans ve Fiziksel Dogruluk Raporu
    double avg_fusion_ms = (total_fusion_us / num_frames) / 1000.0;
    double avg_tracking_ms = (total_tracking_us / num_frames) / 1000.0;
    double total_pipeline_ms = avg_fusion_ms + avg_tracking_ms;

    std::cout << std::fixed << std::setprecision(3);
    std::cout << "[BENCHMARK] Ortalama Nokta Sayisi   : " << last_cloud.size() << " nokta/kare\n";
    std::cout << "[BENCHMARK] LiDAR->Kamera Izdusum  : " << avg_fusion_ms << " ms\n";
    std::cout << "[BENCHMARK] 3D Kalman Takip Motoru : " << avg_tracking_ms << " ms\n";
    std::cout << "[BENCHMARK] Toplam Gecikme (Latency): " << total_pipeline_ms << " ms ("
              << static_cast<int>(1000.0 / total_pipeline_ms) << " FPS)\n\n";

    std::cout << "[TRACKING] Aktif 3B Nesne Durumlari (Frame 50):\n";
    for (const auto& trk : tracker.tracks()) {
        std::cout << "  -> Nesne ID #" << trk.id
                  << " | Konum: (" << trk.position().x << "m, " << trk.position().y << "m)"
                  << " | Tahmini Hiz: " << trk.speedKmh() << " km/h\n";
    }

    // 4. Yuksek Cozunurluklu Gorsel Ciktilarin Uretilmesi
    ImageCanvas cam_canvas(cam_K.width, cam_K.height, {10, 14, 22});
    for (const auto& pt : projected_points) {
        cam_canvas.drawCircle(pt.u, pt.v, 1, ImageCanvas::depthToColor(pt.depth, 55.0));
    }
    cam_canvas.savePPM("../fusion_camera_projection.ppm");

    ImageCanvas bev_canvas(600, 800, {14, 18, 26});
    // Ego arac (Kendi aracimiz - alt orta)
    bev_canvas.drawRect(290, 740, 310, 775, {0, 220, 255});
    // LiDAR noktalari kusbakisi
    for (const auto& pt : last_cloud) {
        int px = static_cast<int>(300 - pt.y * 15.0);
        int py = static_cast<int>(760 - pt.x * 13.0);
        bev_canvas.setPixel(px, py, {70, 90, 110});
    }
    // Takip edilen araclar ve Kalman yorunge izleri
    for (const auto& trk : tracker.tracks()) {
        for (const auto& hist : trk.trajectory) {
            int tx = static_cast<int>(300 - hist.y * 15.0);
            int ty = static_cast<int>(760 - hist.x * 13.0);
            bev_canvas.drawCircle(tx, ty, 2, {255, 200, 0});
        }
        int cx = static_cast<int>(300 - trk.position().y * 15.0);
        int cy = static_cast<int>(760 - trk.position().x * 13.0);
        bev_canvas.drawRect(cx - 14, cy - 26, cx + 14, cy + 26, {0, 255, 120});
    }
    bev_canvas.savePPM("../bev_radar_tracking.ppm");

    std::cout << "\n[GORSEL] Ciktilar kaydedildi: fusion_camera_projection.ppm & bev_radar_tracking.ppm\n";
    return 0;
}
