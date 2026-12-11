#include "spatiofuse/core/math_core.hpp"
#include "spatiofuse/fusion/extrinsic_fusion.hpp"
#include "spatiofuse/fusion/photometric_adapter.hpp"
#include "spatiofuse/tracking/kalman_tracker_3d.hpp"
#include "spatiofuse/fusion/bev_visualizer.hpp"
#include <iostream>
#include <random>
#include <cmath>

using namespace spatiofuse::core;
using namespace spatiofuse::fusion;
using namespace spatiofuse::tracking;

int main() {
    // 0.002 Lux: Ay isiginin bile olmadigi zifiri karanlik kirsal yol senaryosu
    PhotometricState night_state = PhotometricAdaptiveController::evaluateLighting(0.002);

    CameraIntrinsics cam_K;
    Mat4x4 T_lidar_to_cam = {{
        0.0, -1.0,  0.0,  0.0,
        0.0,  0.0, -1.0, -0.08,
        1.0,  0.0,  0.0, -0.27,
        0.0,  0.0,  0.0,  1.0
    }};

    LidarCameraFusionEngine fusion_engine(cam_K, T_lidar_to_cam);
    MultiObjectTracker3D tracker;
    std::mt19937 rng(42);
    std::normal_distribution<double> lidar_noise(0.0, 0.10);
    std::normal_distribution<double> photon_shot_noise(0.0, 28.0); // Kameradaki zifiri karanlik foton gurultusu

    std::vector<LidarPoint> cloud;
    std::vector<ProjectedPoint> projected;

    // 50 kare boyunca takip
    for (int f = 0; f != 50; ++f) {
        double t = f * 0.1;
        Vec3 car1(14.0 + 6.5 * t, -1.8, -0.8);
        Vec3 car2(32.0 - 4.0 * t,  2.1, -0.8);
        tracker.step({car1, car2}, 0.1, night_state.adaptive_meas_noise);

        if (f == 49) {
            for (int ix = 0; ix != 145; ++ix) {
                double x = 4.0 + ix * 0.35;
                for (int iy = -22; iy != 23; ++iy) {
                    cloud.push_back({x, iy * 0.35, -1.73 + lidar_noise(rng) * 0.1, 0.3});
                }
            }
            auto addCar = [&](const Vec3& c) {
                for (int dx = -10; dx != 11; ++dx)
                    for (int dy = -4; dy != 5; ++dy)
                        for (int dz = -3; dz != 4; ++dz)
                            cloud.push_back({c.x + dx*0.2, c.y + dy*0.2, c.z + dz*0.2, 0.95});
            };
            addCar(car1);
            addCar(car2);
        }
    }

    fusion_engine.projectCloud(cloud, projected);

    // Ust yarim: Standart Pasif Kameranin Zifiri Karanlikta Gordugu (Foton gurultusu ve karanlik)
    // Alt yarim: SpatioFuse-3D Motorunun Zifiri Karanlikta Gordugu (Aktif LiDAR + Adaptif Füzyon)
    int W = cam_K.width;
    int H = cam_K.height;
    ImageCanvas canvas(W, H * 2 + 10, {4, 6, 10});

    // 1. UST PANEL: Standart Kamera (0.002 Lux karanlik + agir foton shot-noise)
    for (int y = 0; y != H; ++y) {
        for (int x = 0; x != W; ++x) {
            int n = std::clamp(static_cast<int>(8 + photon_shot_noise(rng)), 0, 45);
            uint8_t r = static_cast<uint8_t>(n * 0.6);
            uint8_t g = static_cast<uint8_t>(n * 0.7);
            uint8_t b = static_cast<uint8_t>(n * 1.1);
            canvas.setPixel(x, y, {r, g, b});
        }
    }

    // Ayirici beyaz cizgi
    for (int y = H; y != H + 10; ++y)
        for (int x = 0; x != W; ++x)
            canvas.setPixel(x, y, {220, 230, 240});

    // 2. ALT PANEL: SpatioFuse-3D Gece Gorusu (0.002 Lux altinda %98 LiDAR guveni ile tam 3B algi)
    for (const auto& pt : projected) {
        RGB col = ImageCanvas::depthToColor(pt.depth, 55.0);
        // Gece modunda kontrast ve parlaklik artirimi
        col.r = static_cast<uint8_t>(std::min(255, int(col.r * 1.25)));
        col.g = static_cast<uint8_t>(std::min(255, int(col.g * 1.25)));
        col.b = static_cast<uint8_t>(std::min(255, int(col.b * 1.25)));
        canvas.drawCircle(pt.u, H + 10 + pt.v, 1, col);
    }

    canvas.savePPM("starlight_night_vision.ppm");
    std::cout << "Zifiri karanlik gorseli uretildi!\n";
    return 0;
}
