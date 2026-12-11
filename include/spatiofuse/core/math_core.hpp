#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <vector>
#include <stdexcept>

namespace spatiofuse::core {

// 64-byte cache-line hizali 3B Vektor / Nokta (Donanim dostu bellek yerlesimi)
struct alignas(16) Vec3 {
    double x{0.0};
    double y{0.0};
    double z{0.0};
    double pad{0.0}; // SIMD ve 16-byte bellek hizalamasi icin dolgu

    constexpr Vec3() = default;
    constexpr Vec3(double x_, double y_, double z_) : x(x_), y(y_), z(z_), pad(0.0) {}

    constexpr Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    constexpr Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    constexpr Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }

    constexpr double dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
    constexpr Vec3 cross(const Vec3& o) const {
        return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x};
    }

    double norm() const { return std::sqrt(x * x + y * y + z * z); }
};

// LiDAR Noktasi (3B Koordinat + Yansima Yogunlugu / Reflectance)
struct alignas(32) LidarPoint {
    double x{0.0};
    double y{0.0};
    double z{0.0};
    double intensity{0.0};
};

// 3x3 Rotasyon ve Ic Kalibrasyon Matrisi (Row-Major)
struct Mat3x3 {
    std::array<double, 9> m{};

    static constexpr Mat3x3 identity() {
        return {{1.0, 0.0, 0.0,
                 0.0, 1.0, 0.0,
                 0.0, 0.0, 1.0}};
    }

    constexpr double at(size_t r, size_t c) const { return m[r * 3 + c]; }
    constexpr double& at(size_t r, size_t c) { return m[r * 3 + c]; }

    constexpr Vec3 operator*(const Vec3& v) const {
        return {
            at(0,0)*v.x + at(0,1)*v.y + at(0,2)*v.z,
            at(1,0)*v.x + at(1,1)*v.y + at(1,2)*v.z,
            at(2,0)*v.x + at(2,1)*v.y + at(2,2)*v.z
        };
    }

    constexpr Mat3x3 operator*(const Mat3x3& o) const {
        Mat3x3 res{};
        for (size_t i = 0; i < 3; ++i)
            for (size_t j = 0; j < 3; ++j)
                for (size_t k = 0; k < 3; ++k)
                    res.at(i, j) += at(i, k) * o.at(k, j);
        return res;
    }
};

// 4x4 SE(3) Kati Cisim Donusum Matrisi (Extrinsic Calibration: LiDAR -> Kamera)
struct Mat4x4 {
    std::array<double, 16> m{};

    static constexpr Mat4x4 identity() {
        return {{1.0, 0.0, 0.0, 0.0,
                 0.0, 1.0, 0.0, 0.0,
                 0.0, 0.0, 1.0, 0.0,
                 0.0, 0.0, 0.0, 1.0}};
    }

    constexpr double at(size_t r, size_t c) const { return m[r * 4 + c]; }
    constexpr double& at(size_t r, size_t c) { return m[r * 4 + c]; }

    // 3B noktayi homojen koordinatlarda donusturur (R*p + t)
    constexpr Vec3 transformPoint(const Vec3& p) const {
        return {
            at(0,0)*p.x + at(0,1)*p.y + at(0,2)*p.z + at(0,3),
            at(1,0)*p.x + at(1,1)*p.y + at(1,2)*p.z + at(1,3),
            at(2,0)*p.x + at(2,1)*p.y + at(2,2)*p.z + at(2,3)
        };
    }
};

} // namespace spatiofuse::core
