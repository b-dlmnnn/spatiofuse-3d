#include "spatiofuse/core/math_core.hpp"
#include "spatiofuse/fusion/extrinsic_fusion.hpp"
#include "spatiofuse/fusion/lidar_guided_enhancer.hpp"
#include "spatiofuse/fusion/bev_visualizer.hpp"
#include <iostream>
#include <iomanip>
#include <random>
#include <cmath>

using namespace spatiofuse::core;
using namespace spatiofuse::fusion;

int main() {
    const int W = 640, H = 320;
    CameraIntrinsics cam_K;
    cam_K.width = W;
    cam_K.height = H;
    cam_K.fx = 480.0;
    cam_K.fy = 480.0;
    cam_K.cx = W * 0.5;
    cam_K.cy = H * 0.5;

    Mat4x4 T_lidar_to_cam = {{
        0.0, -1.0,  0.0,  0.0,
        0.0,  0.0, -1.0, -0.08,
        1.0,  0.0,  0.0, -0.27,
        0.0,  0.0,  0.0,  1.0
    }};

    LidarCameraFusionEngine fusion_engine(cam_K, T_lidar_to_cam);

    std::vector<double> clean_scene(W * H, 0.03);
    for (int y = H / 2; y != H; ++y) {
        double road_t = static_cast<double>(y - H / 2) / (H / 2);
        for (int x = 0; x != W; ++x) {
            double lane_center = W * 0.5;
            double half_road = 42.0 + road_t * 255.0;
            if (std::abs(x - lane_center) < half_road) {
                clean_scene[y * W + x] = 0.20;
                if (std::abs(std::abs(x - lane_center) - (half_road - 4.0)) < 2.2) {
                    clean_scene[y * W + x] = 0.78;
                }
                if (std::abs(x - lane_center) < 3.0 && ((y / 14) % 2 == 0)) {
                    clean_scene[y * W + x] = 0.90;
                }
            }
        }
    }

    std::vector<LidarPoint> cloud;
    auto addVehicle = [&](double dist_x, double lat_y, int u0, int v0, int bw, int bh, double albedo) {
        for (int y = v0; y != v0 + bh; ++y)
            for (int x = u0; x != u0 + bw; ++x)
                if (x >= 0 && x < W && y >= 0 && y < H)
                    clean_scene[y * W + x] = albedo;

        for (int y = v0 + bh - 12; y != v0 + bh - 5; ++y) {
            for (int x = u0 + 4; x != u0 + 14; ++x) clean_scene[y * W + x] = 0.98;
            for (int x = u0 + bw - 14; x != u0 + bw - 4; ++x) clean_scene[y * W + x] = 0.98;
        }

        for (double dx = -1.8; dx <= 1.8; dx += 0.16)
            for (double dy = -0.9; dy <= 0.9; dy += 0.16)
                for (double dz = -0.6; dz <= 0.6; dz += 0.16)
                    cloud.push_back({dist_x + dx, lat_y + dy, -0.8 + dz, albedo});
    };

    addVehicle(18.0,  2.2, 185, 155, 76, 52, 0.76);
    addVehicle(28.0, -2.5, 365, 150, 52, 38, 0.72);

    for (double x = 6.0; x < 48.0; x += 0.35)
        for (double y = -7.0; y <= 7.0; y += 0.35)
            cloud.push_back({x, y, -1.73, 0.22});

    std::mt19937 rng(42);
    std::normal_distribution<double> noise(0.0, 0.030);
    std::vector<std::vector<double>> dark_stack(8, std::vector<double>(W * H, 0.0));
    for (int k = 0; k != 8; ++k) {
        for (int i = 0; i != W * H; ++i) {
            dark_stack[k][i] = std::clamp(clean_scene[i] * 0.055 + noise(rng), 0.0, 1.0);
        }
    }

    std::vector<ProjectedPoint> projected;
    fusion_engine.projectCloud(cloud, projected);

    std::vector<double> lidar_depth(W * H, 0.0);
    std::vector<double> lidar_refl(W * H, 0.0);
    for (const auto& pt : projected) {
        int idx = pt.v * W + pt.u;
        if (lidar_depth[idx] == 0.0 || pt.depth < lidar_depth[idx]) {
            lidar_depth[idx] = pt.depth;
            lidar_refl[idx] = pt.intensity;
        }
    }

    std::vector<double> enhanced;
    LidarGuidedLowLightEnhancer::enhanceMultiFrame(dark_stack, lidar_depth, lidar_refl, W, H, 18.2, enhanced);

    double psnr_raw = LidarGuidedLowLightEnhancer::computePSNR(clean_scene, dark_stack[0]);
    double psnr_enh = LidarGuidedLowLightEnhancer::computePSNR(clean_scene, enhanced);

    std::cout << std::fixed << std::setprecision(2);
    std::cout << "=== Multi-Frame + LiDAR-Guided Low-Light Enhancement ===\n";
    std::cout << "  Ham Karanlik Tek Kare PSNR      : " << psnr_raw << " dB\n";
    std::cout << "  Netlestirilmis Cikti PSNR       : " << psnr_enh << " dB (+" << (psnr_enh - psnr_raw) << " dB iyilesme)\n";

    ImageCanvas canvas(W, H * 2 + 8, {200, 210, 220});
    for (int y = 0; y != H; ++y) {
        for (int x = 0; x != W; ++x) {
            uint8_t v_dark = static_cast<uint8_t>(dark_stack[0][y * W + x] * 255.0);
            uint8_t v_enh  = static_cast<uint8_t>(enhanced[y * W + x] * 255.0);
            canvas.setPixel(x, y, {v_dark, v_dark, static_cast<uint8_t>(std::min(255, int(v_dark * 1.15)))});
            canvas.setPixel(x, H + 8 + y, {static_cast<uint8_t>(v_enh * 0.94), v_enh, static_cast<uint8_t>(std::min(255, int(v_enh * 1.04)))});
        }
    }

    canvas.savePPM("lidar_guided_enhancement.ppm");
    return 0;
}
