#pragma once

#include "spatiofuse/core/math_core.hpp"
#include <vector>
#include <optional>
#include <cstdint>

namespace spatiofuse::fusion {

using namespace spatiofuse::core;

// Kamera Ic Kalibrasyon ve Mercek Bozulma (Brown-Conrady) Parametreleri
struct CameraIntrinsics {
    double fx{721.5377}; // Odak uzakligi X (KITTI standart degeri)
    double fy{721.5377}; // Odak uzakligi Y
    double cx{609.5593}; // Optik merkez X
    double cy{172.8540}; // Optik merkez Y
    double k1{0.0}, k2{0.0}, p1{0.0}, p2{0.0}, k3{0.0}; // Lens distorsiyon katsayilari
    int width{1242};
    int height{375};
};

// Kamera Goruntusu Uzerine Izdusurulmus 2B+Derinlik Noktasi
struct ProjectedPoint {
    int u{0};
    int v{0};
    double depth{0.0};     // Aractan gercek uzaklik (metre)
    double intensity{0.0}; // LiDAR yansima siddeti
};

class LidarCameraFusionEngine {
public:
    LidarCameraFusionEngine(const CameraIntrinsics& intrinsics, const Mat4x4& T_lidar_to_cam)
        : K_(intrinsics), T_ext_(T_lidar_to_cam) {}

    // Tek bir 3B LiDAR noktasini fiziksel mercek modeliyle 2B kamera duzlemine izdusurur
    std::optional<ProjectedPoint> projectPoint(const LidarPoint& pt) const {
        // 1. LiDAR koordinatindan Kamera koordinatina SE(3) donusumu
        Vec3 p_cam = T_ext_.transformPoint({pt.x, pt.y, pt.z});

        // Kameranin arkasinda kalan veya cok yakin noktalari ele (Z <= 0.5m)
        if (p_cam.z <= 0.5) {
            return std::nullopt;
        }

        // 2. Normalize goruntu duzlemine gecis (x' = X/Z, y' = Y/Z)
        double inv_z = 1.0 / p_cam.z;
        double x_norm = p_cam.x * inv_z;
        double y_norm = p_cam.y * inv_z;

        // 3. Brown-Conrady Radyal ve Tegetsel Distorsiyon Duzeltmesi
        double r2 = x_norm * x_norm + y_norm * y_norm;
        double r4 = r2 * r2;
        double r6 = r4 * r2;
        double radial = 1.0 + K_.k1 * r2 + K_.k2 * r4 + K_.k3 * r6;

        double x_dist = x_norm * radial + 2.0 * K_.p1 * x_norm * y_norm + K_.p2 * (r2 + 2.0 * x_norm * x_norm);
        double y_dist = y_norm * radial + K_.p1 * (r2 + 2.0 * y_norm * y_norm) + 2.0 * K_.p2 * x_norm * y_norm;

        // 4. Piksel koordinatlarina donusum (u, v)
        int u = static_cast<int>(std::round(K_.fx * x_dist + K_.cx));
        int v = static_cast<int>(std::round(K_.fy * y_dist + K_.cy));

        // Goruntu sinirlari icinde mi kontrol et
        if (u < 0 || u >= K_.width || v < 0 || v >= K_.height) {
            return std::nullopt;
        }

        return ProjectedPoint{u, v, p_cam.z, pt.intensity};
    }

    // Tum nokta bulutunu sifir gereksiz kopyalama ile toplu olarak isler
    void projectCloud(const std::vector<LidarPoint>& cloud, std::vector<ProjectedPoint>& out_projected) const {
        out_projected.clear();
        out_projected.reserve(cloud.size() / 2);

        for (const auto& pt : cloud) {
            if (auto proj = projectPoint(pt)) {
                out_projected.push_back(*proj);
            }
        }
    }

private:
    CameraIntrinsics K_;
    Mat4x4 T_ext_;
};

} // namespace spatiofuse::fusion
