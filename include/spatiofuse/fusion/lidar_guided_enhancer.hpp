#pragma once

#include "spatiofuse/fusion/extrinsic_fusion.hpp"
#include <vector>
#include <cmath>
#include <algorithm>
#include <cstdint>

namespace spatiofuse::fusion {

// OptoCalib-Lab Temporal Accumulation + LiDAR-Guided Joint Bilateral Enhancement Engine
class LidarGuidedLowLightEnhancer {
public:
    static void enhanceMultiFrame(
        const std::vector<std::vector<double>>& dark_frames, // Ardisik N karanlik kare (Temporal stack)
        const std::vector<double>& lidar_depth,              // Kamera duzlemine izdusurulmus LiDAR derinligi
        const std::vector<double>& lidar_refl,               // LiDAR yansima siddeti (intensity)
        int width,
        int height,
        double exposure_gain,
        std::vector<double>& out_enhanced
    ) {
        const size_t N = width * height;
        out_enhanced.assign(N, 0.0);
        if (dark_frames.empty()) return;

        // 1. Multi-Frame Temporal Accumulation (OptoCalib-Lab Foton Gurultusu Bastirma: SNR sqrt(K) artar)
        std::vector<double> accum_luma(N, 0.0);
        for (const auto& frame : dark_frames) {
            for (size_t i = 0; i != N; ++i) {
                accum_luma[i] += frame[i];
            }
        }
        double inv_frames = 1.0 / static_cast<double>(dark_frames.size());
        for (size_t i = 0; i != N; ++i) {
            accum_luma[i] *= inv_frames;
        }

        // 2. LiDAR Derinlik ve Yansima Rehberini Yogunlastir (4-pass Morphological Closing)
        std::vector<double> guide_depth = lidar_depth;
        std::vector<double> guide_refl = lidar_refl;
        for (int pass = 0; pass != 4; ++pass) {
            std::vector<double> next_d = guide_depth;
            std::vector<double> next_r = guide_refl;
            for (int y = 1; y != height - 1; ++y) {
                for (int x = 1; x != width - 1; ++x) {
                    int idx = y * width + x;
                    if (guide_depth[idx] <= 0.0) {
                        double sum_d = 0.0, sum_r = 0.0;
                        int cnt = 0;
                        for (int dy = -1; dy <= 1; ++dy) {
                            for (int dx = -1; dx <= 1; ++dx) {
                                int nidx = (y + dy) * width + (x + dx);
                                if (guide_depth[nidx] > 0.0) {
                                    sum_d += guide_depth[nidx];
                                    sum_r += guide_refl[nidx];
                                    cnt++;
                                }
                            }
                        }
                        if (cnt > 0) {
                            next_d[idx] = sum_d / cnt;
                            next_r[idx] = sum_r / cnt;
                        }
                    }
                }
            }
            guide_depth = std::move(next_d);
            guide_refl = std::move(next_r);
        }

        // 3. 9x9 LiDAR-Guided Joint Bilateral Filter + Photometric Range Gate (Arka plan gurultusunu sifirlar)
        const double sigma_spatial = 3.2;
        const double sigma_range = 0.015;  // Kenar koruyucu radyometrik esik
        const double sigma_depth = 0.85;   // Arac sinirlarinda kesin derinlik izolasyonu

        for (int y = 4; y != height - 4; ++y) {
            for (int x = 4; x != width - 4; ++x) {
                int c_idx = y * width + x;
                double v_center = accum_luma[c_idx];
                double d_center = guide_depth[c_idx];
                double r_center = guide_refl[c_idx];

                double sum_val = 0.0;
                double sum_w = 0.0;

                for (int dy = -4; dy <= 4; ++dy) {
                    for (int dx = -4; dx <= 4; ++dx) {
                        int n_idx = (y + dy) * width + (x + dx);
                        double w_sp = std::exp(-(dx*dx + dy*dy) / (2.0 * sigma_spatial * sigma_spatial));

                        double dv = v_center - accum_luma[n_idx];
                        double w_rng = std::exp(-(dv * dv) / (2.0 * sigma_range * sigma_range));

                        double w_guide = 1.0;
                        if (d_center > 0.0 && guide_depth[n_idx] > 0.0) {
                            double dd = d_center - guide_depth[n_idx];
                            w_guide = std::exp(-(dd * dd) / (2.0 * sigma_depth * sigma_depth));
                        } else if ((d_center > 0.0) != (guide_depth[n_idx] > 0.0)) {
                            w_guide = 0.02; // Nesne sinirini asla bulandirma
                        }

                        double w = w_sp * w_rng * w_guide;
                        sum_val += accum_luma[n_idx] * w;
                        sum_w += w;
                    }
                }

                double clean_luma = (sum_w > 1e-9) ? (sum_val / sum_w) : v_center;

                // Dusuk gurultu tabani kesimi (Dark-Frame Noise Floor Subtraction)
                clean_luma = std::max(0.0, clean_luma - 0.0018);

                double lifted = clean_luma * exposure_gain;
                if (d_center > 0.0) {
                    // LiDAR lazer yansima haritasiyla nesne yuzey netligini guclendir
                    lifted = 0.72 * lifted + 0.28 * r_center;
                }
                out_enhanced[c_idx] = std::clamp(lifted, 0.0, 1.0);
            }
        }
    }

    static double computePSNR(const std::vector<double>& ref, const std::vector<double>& test) {
        double mse = 0.0;
        for (size_t i = 0; i != ref.size(); ++i) {
            double e = ref[i] - test[i];
            mse += e * e;
        }
        mse /= std::max<size_t>(1, ref.size());
        return (mse > 1e-12) ? (10.0 * std::log10(1.0 / mse)) : 100.0;
    }
};

} // namespace spatiofuse::fusion
