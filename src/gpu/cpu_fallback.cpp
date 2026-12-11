#ifndef SPATIOFUSE_ENABLE_CUDA
#include "spatiofuse/gpu/cuda_fusion.hpp"

namespace spatiofuse::gpu {

bool HybridFusionBackend::isCudaAvailable() {
    return false;
}

void HybridFusionBackend::projectCloudAccelerated(
    const std::vector<LidarPoint>& cloud,
    const CameraIntrinsics& K,
    const Mat4x4& T_ext,
    std::vector<ProjectedPoint>& out_projected
) {
    LidarCameraFusionEngine cpu_engine(K, T_ext);
    cpu_engine.projectCloud(cloud, out_projected);
}

} // namespace spatiofuse::gpu
#endif
