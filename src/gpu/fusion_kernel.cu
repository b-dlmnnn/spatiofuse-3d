#ifdef SPATIOFUSE_ENABLE_CUDA
#include "spatiofuse/gpu/cuda_fusion.hpp"
#include <cuda_runtime.h>
#include <cmath>

namespace spatiofuse::gpu {

// Her bir GPU thread'i tek bir 3B LiDAR noktasini bagimsiz olarak 2B piksele izdusurur
__global__ void projectCloudKernel(
    const LidarPoint* __restrict__ d_cloud,
    ProjectedPoint* __restrict__ d_out,
    int* __restrict__ d_valid_flags,
    int num_points,
    CameraIntrinsics K,
    Mat4x4 T_ext
) {
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= num_points) return;

    const LidarPoint pt = d_cloud[idx];

    // 1. SE(3) Rijit Donusum (LiDAR -> Kamera)
    double xc = T_ext.m[0]*pt.x + T_ext.m[1]*pt.y + T_ext.m[2]*pt.z + T_ext.m[3];
    double yc = T_ext.m[4]*pt.x + T_ext.m[5]*pt.y + T_ext.m[6]*pt.z + T_ext.m[7];
    double zc = T_ext.m[8]*pt.x + T_ext.m[9]*pt.y + T_ext.m[10]*pt.z + T_ext.m[11];

    if (zc <= 0.5) {
        d_valid_flags[idx] = 0;
        return;
    }

    // 2. Brown-Conrady Lens Distorsiyon Modeli
    double inv_z = 1.0 / zc;
    double xn = xc * inv_z;
    double yn = yc * inv_z;
    double r2 = xn * xn + yn * yn;
    double r4 = r2 * r2;
    double r6 = r4 * r2;
    double radial = 1.0 + K.k1 * r2 + K.k2 * r4 + K.k3 * r6;

    double xd = xn * radial + 2.0 * K.p1 * xn * yn + K.p2 * (r2 + 2.0 * xn * xn);
    double yd = yn * radial + K.p1 * (r2 + 2.0 * yn * yn) + 2.0 * K.p2 * xn * yn;

    int u = static_cast<int>(round(K.fx * xd + K.cx));
    int v = static_cast<int>(round(K.fy * yd + K.cy));

    if (u >= 0 && u < K.width && v >= 0 && v < K.height) {
        d_out[idx] = ProjectedPoint{u, v, zc, pt.intensity};
        d_valid_flags[idx] = 1;
    } else {
        d_valid_flags[idx] = 0;
    }
}

bool HybridFusionBackend::isCudaAvailable() {
    int device_count = 0;
    cudaError_t err = cudaGetDeviceCount(&device_count);
    return (err == cudaSuccess && device_count > 0);
}

void HybridFusionBackend::projectCloudAccelerated(
    const std::vector<LidarPoint>& cloud,
    const CameraIntrinsics& K,
    const Mat4x4& T_ext,
    std::vector<ProjectedPoint>& out_projected
) {
    const int n = static_cast<int>(cloud.size());
    if (n == 0) return;

    LidarPoint* d_cloud = nullptr;
    ProjectedPoint* d_out = nullptr;
    int* d_flags = nullptr;

    cudaMalloc(&d_cloud, n * sizeof(LidarPoint));
    cudaMalloc(&d_out, n * sizeof(ProjectedPoint));
    cudaMalloc(&d_flags, n * sizeof(int));

    cudaMemcpy(d_cloud, cloud.data(), n * sizeof(LidarPoint), cudaMemcpyHostToDevice);

    const int threads_per_block = 256;
    const int blocks = (n + threads_per_block - 1) / threads_per_block;
    projectCloudKernel<<<blocks, threads_per_block>>>(d_cloud, d_out, d_flags, n, K, T_ext);
    cudaDeviceSynchronize();

    std::vector<ProjectedPoint> host_out(n);
    std::vector<int> host_flags(n);
    cudaMemcpy(host_out.data(), d_out, n * sizeof(ProjectedPoint), cudaMemcpyDeviceToHost);
    cudaMemcpy(host_flags.data(), d_flags, n * sizeof(int), cudaMemcpyDeviceToHost);

    out_projected.clear();
    out_projected.reserve(n / 2);
    for (int i = 0; i < n; ++i) {
        if (host_flags[i]) out_projected.push_back(host_out[i]);
    }

    cudaFree(d_cloud);
    cudaFree(d_out);
    cudaFree(d_flags);
}

} // namespace spatiofuse::gpu
#endif
