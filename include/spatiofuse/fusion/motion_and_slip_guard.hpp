#pragma once

#include "spatiofuse/core/math_core.hpp"
#include "spatiofuse/fusion/extrinsic_fusion.hpp"
#include <vector>
#include <cmath>
#include <algorithm>

namespace spatiofuse::fusion {

using namespace spatiofuse::core;

// Yol Tutusu ve Kayma Riski Raporu (Black-Ice / Wet Asphalt Slip Estimator)
struct SurfaceTractionState {
    double estimated_friction_mu{0.85}; // Kuru asfalt ~0.85, Islak ~0.50, Buzlu ~0.18
    double slip_risk_index{0.0};        // [0.0 (Guvenli) - 1.0 (Kritik Kayma Riski)]
    double recommended_ttc_sec{1.8};    // Guvenli takip suresi (Time-To-Collision)
    bool black_ice_warning{false};
};

class MotionAndSlipGuard {
public:
    // 1. GORUNTU KAYMASI ONLEYICI (3B SE(3) Ego-Motion Warping / Temporal Frame Alignment)
    // Arac hareket halindeyken gecmis karanlik kareleri 3B LiDAR derinligiyle mevcut kareye hizalar
    static std::vector<double> alignFrameToCurrent(
        const std::vector<double>& past_frame,
        const std::vector<double>& current_depth_map,
        const CameraIntrinsics& K,
        double ego_velocity_mps,
        double delta_t_sec
    ) {
        int W = K.width;
        int H = K.height;
        std::vector<double> aligned(W * H, 0.0);

        double dz = ego_velocity_mps * delta_t_sec; // Aracin iki kare arasinda ileri gittigi mesafe (m)

        for (int v = 0; v != H; ++v) {
            for (int u = 0; u != W; ++u) {
                int idx = v * W + u;
                double Z = current_depth_map[idx];

                if (Z <= 1.0) {
                    aligned[idx] = past_frame[idx];
                    continue;
                }

                // Mevcut pikselin 3B kamera uzayindaki konumu -> gecmis karedeki 3B konumu
                double X = (u - K.cx) * Z / K.fx;
                double Y = (v - K.cy) * Z / K.fy;
                double Z_past = Z + dz;

                // Gecmis karedeki piksel koordinatina geri izdusum (Bilinear Interpolation)
                double u_past = (X * K.fx) / Z_past + K.cx;
                double v_past = (Y * K.fy) / Z_past + K.cy;

                int u0 = static_cast<int>(std::floor(u_past));
                int v0 = static_cast<int>(std::floor(v_past));

                if (u0 >= 0 && u0 < W - 1 && v0 >= 0 && v0 < H - 1) {
                    double du = u_past - u0;
                    double dv = v_past - v0;
                    double p00 = past_frame[v0 * W + u0];
                    double p10 = past_frame[v0 * W + (u0 + 1)];
                    double p01 = past_frame[(v0 + 1) * W + u0];
                    double p11 = past_frame[(v0 + 1) * W + (u0 + 1)];

                    aligned[idx] = (1.0 - du) * (1.0 - dv) * p00 +
                                   du * (1.0 - dv) * p10 +
                                   (1.0 - du) * dv * p01 +
                                   du * dv * p11;
                } else {
                    aligned[idx] = past_frame[idx];
                }
            }
        }
        return aligned;
    }

    // 2. YOL TUTUSU VE KAYMA RISK KESTIRICISI (LiDAR Yansima + Kinematik Slip Analizi)
    static SurfaceTractionState evaluateRoadTraction(
        const std::vector<LidarPoint>& road_points,
        double ambient_temp_c,
        double wheel_speed_mps,
        double imu_body_speed_mps
    ) {
        SurfaceTractionState state;

        // Yol yuzeyindeki LiDAR lazer yansima ortalamasi (Buz ve su birikintisi lazeri aynasal yansitir -> dusuk intensity)
        double mean_intensity = 0.0;
        int count = 0;
        for (const auto& pt : road_points) {
            if (pt.z < -1.4 && pt.x > 4.0 && pt.x < 30.0) {
                mean_intensity += pt.intensity;
                count++;
            }
        }
        mean_intensity = (count > 0) ? (mean_intensity / count) : 0.25;

        // Kinematik tekerlek kayma orani (Wheel Slip Ratio)
        double slip_ratio = std::abs(wheel_speed_mps - imu_body_speed_mps) / std::max(1.0, wheel_speed_mps);

        // Fiziksel yol surtunme katsayisi (mu) kestirimi
        double mu = 0.85;
        if (ambient_temp_c <= 2.0 && mean_intensity < 0.14) {
            mu = 0.18; // Gizli buzlanma (Black Ice) imzasi
            state.black_ice_warning = true;
        } else if (mean_intensity < 0.18) {
            mu = 0.48; // Islak asfalt
        }

        mu = std::clamp(mu - slip_ratio * 0.4, 0.10, 0.90);
        state.estimated_friction_mu = mu;
        state.slip_risk_index = std::clamp(1.0 - (mu / 0.85), 0.0, 1.0);
        state.recommended_ttc_sec = std::clamp(1.5 / std::max(0.18, mu), 1.8, 4.5);

        return state;
    }
};

} // namespace spatiofuse::fusion
