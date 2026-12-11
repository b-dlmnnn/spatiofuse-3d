#pragma once

#include "spatiofuse/core/math_core.hpp"
#include <cmath>
#include <algorithm>

namespace spatiofuse::fusion {

struct PhotometricState {
    double ambient_lux{100.0};
    double camera_snr_db{35.0};
    double lidar_trust_weight{0.5};
    double adaptive_meas_noise{0.04};
};

class PhotometricAdaptiveController {
public:
    static PhotometricState evaluateLighting(double ambient_lux) {
        PhotometricState state;
        state.ambient_lux = std::max(0.0005, ambient_lux);

        double photon_flux = state.ambient_lux * 120.0;
        double snr_linear = photon_flux / std::sqrt(photon_flux + 15.0);
        state.camera_snr_db = 20.0 * std::log10(std::max(1.0, snr_linear));

        double log_lux = std::log10(state.ambient_lux);
        double normalized_light = std::clamp((log_lux + 3.0) / 5.0, 0.0, 1.0);

        state.lidar_trust_weight = 0.98 - 0.48 * normalized_light;
        state.adaptive_meas_noise = 0.04 + 0.08 * (1.0 - state.lidar_trust_weight);
        return state;
    }
};

} // namespace spatiofuse::fusion
