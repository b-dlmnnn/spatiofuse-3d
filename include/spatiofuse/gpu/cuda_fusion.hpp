#pragma once

#include "spatiofuse/core/math_core.hpp"
#include "spatiofuse/fusion/extrinsic_fusion.hpp"
#include <vector>

namespace spatiofuse::gpu {

using namespace spatiofuse::core;
using namespace spatiofuse::fusion;

// NVIDIA GPU mevcutsa CUDA uzerinden, degilse otomatik SIMD-friendly CPU fallback ile calisir
class HybridFusionBackend {
public:
    static bool isCudaAvailable();

    static void projectCloudAccelerated(
        const std::vector<LidarPoint>& cloud,
        const CameraIntrinsics& K,
        const Mat4x4& T_ext,
        std::vector<ProjectedPoint>& out_projected
    );
};

} // namespace spatiofuse::gpu
