#pragma once

#include "spatiofuse/core/math_core.hpp"
#include "spatiofuse/tracking/hungarian.hpp"
#include <array>
#include <vector>
#include <cmath>
#include <algorithm>

namespace spatiofuse::tracking {

using namespace spatiofuse::core;

struct Mat6x6 {
    std::array<double, 36> m{};

    static Mat6x6 identity() {
        Mat6x6 res{};
        for (size_t i = 0; i != 6; ++i) res.at(i, i) = 1.0;
        return res;
    }

    double at(size_t r, size_t c) const { return m[r * 6 + c]; }
    double& at(size_t r, size_t c) { return m[r * 6 + c]; }

    Mat6x6 operator+(const Mat6x6& o) const {
        Mat6x6 res{};
        for (size_t i = 0; i != 36; ++i) res.m[i] = m[i] + o.m[i];
        return res;
    }

    Mat6x6 operator-(const Mat6x6& o) const {
        Mat6x6 res{};
        for (size_t i = 0; i != 36; ++i) res.m[i] = m[i] - o.m[i];
        return res;
    }

    Mat6x6 operator*(const Mat6x6& o) const {
        Mat6x6 res{};
        for (size_t i = 0; i != 6; ++i)
            for (size_t j = 0; j != 6; ++j)
                for (size_t k = 0; k != 6; ++k)
                    res.at(i, j) += at(i, k) * o.at(k, j);
        return res;
    }

    Mat6x6 transpose() const {
        Mat6x6 res{};
        for (size_t i = 0; i != 6; ++i)
            for (size_t j = 0; j != 6; ++j)
                res.at(j, i) = at(i, j);
        return res;
    }
};

inline Mat3x3 invert3x3(const Mat3x3& A) {
    double det = A.at(0,0)*(A.at(1,1)*A.at(2,2) - A.at(2,1)*A.at(1,2))
               - A.at(0,1)*(A.at(1,0)*A.at(2,2) - A.at(1,2)*A.at(2,0))
               + A.at(0,2)*(A.at(1,0)*A.at(2,1) - A.at(1,1)*A.at(2,0));
    double invDet = 1.0 / (std::abs(det) > 1e-12 ? det : 1e-12);
    Mat3x3 inv{};
    inv.at(0,0) =  (A.at(1,1)*A.at(2,2) - A.at(2,1)*A.at(1,2)) * invDet;
    inv.at(0,1) = -(A.at(0,1)*A.at(2,2) - A.at(0,2)*A.at(2,1)) * invDet;
    inv.at(0,2) =  (A.at(0,1)*A.at(1,2) - A.at(0,2)*A.at(1,1)) * invDet;
    inv.at(1,0) = -(A.at(1,0)*A.at(2,2) - A.at(1,2)*A.at(2,0)) * invDet;
    inv.at(1,1) =  (A.at(0,0)*A.at(2,2) - A.at(0,2)*A.at(2,0)) * invDet;
    inv.at(1,2) = -(A.at(0,0)*A.at(1,2) - A.at(1,0)*A.at(0,2)) * invDet;
    inv.at(2,0) =  (A.at(1,0)*A.at(2,1) - A.at(2,0)*A.at(1,1)) * invDet;
    inv.at(2,1) = -(A.at(0,0)*A.at(2,1) - A.at(2,0)*A.at(0,1)) * invDet;
    inv.at(2,2) =  (A.at(0,0)*A.at(1,1) - A.at(1,0)*A.at(0,1)) * invDet;
    return inv;
}

struct TrackedObject3D {
    int id{0};
    std::array<double, 6> x{};
    Mat6x6 P{};
    int hits{0};
    int age{0};
    std::vector<Vec3> trajectory;

    TrackedObject3D(int obj_id, const Vec3& initial_pos) : id(obj_id), hits(1), age(0) {
        x = {initial_pos.x, initial_pos.y, initial_pos.z, 0.0, 0.0, 0.0};
        P = Mat6x6::identity();
        for (size_t i = 3; i != 6; ++i) P.at(i, i) = 10.0;
        trajectory.push_back(initial_pos);
    }

    void predict(double dt) {
        Mat6x6 F = Mat6x6::identity();
        F.at(0, 3) = dt;
        F.at(1, 4) = dt;
        F.at(2, 5) = dt;

        std::array<double, 6> x_pred{};
        for (size_t i = 0; i != 6; ++i)
            for (size_t j = 0; j != 6; ++j)
                x_pred[i] += F.at(i, j) * x[j];
        x = x_pred;

        Mat6x6 Q = Mat6x6::identity();
        for (size_t i = 0; i != 3; ++i) Q.at(i, i) = 0.05 * dt;
        for (size_t i = 3; i != 6; ++i) Q.at(i, i) = 0.50 * dt;

        P = F * P * F.transpose() + Q;
        age++;
    }

    void update(const Vec3& z) {
        std::array<double, 3> y = {z.x - x[0], z.y - x[1], z.z - x[2]};

        Mat3x3 S{};
        for (size_t i = 0; i != 3; ++i) {
            for (size_t j = 0; j != 3; ++j) S.at(i, j) = P.at(i, j);
            S.at(i, i) += 0.04;
        }

        Mat3x3 S_inv = invert3x3(S);

        double K[6][3]{};
        for (size_t i = 0; i != 6; ++i)
            for (size_t j = 0; j != 3; ++j)
                for (size_t k = 0; k != 3; ++k)
                    K[i][j] += P.at(i, k) * S_inv.at(k, j);

        for (size_t i = 0; i != 6; ++i)
            for (size_t j = 0; j != 3; ++j)
                x[i] += K[i][j] * y[j];

        Mat6x6 I_KH = Mat6x6::identity();
        for (size_t i = 0; i != 6; ++i)
            for (size_t j = 0; j != 3; ++j)
                I_KH.at(i, j) -= K[i][j];

        P = I_KH * P;
        hits++;
        age = 0;
        trajectory.push_back(position());
    }

    Vec3 position() const { return {x[0], x[1], x[2]}; }
    Vec3 velocity() const { return {x[3], x[4], x[5]}; }
    double speedKmh() const { return velocity().norm() * 3.6; }
};

class MultiObjectTracker3D {
public:
    void step(const std::vector<Vec3>& detections, double dt) {
        for (auto& trk : tracks_) trk.predict(dt);

        if (!tracks_.empty() && !detections.empty()) {
            // Global Okid Mesafesi Maliyet Matrisi Olustur
            std::vector<std::vector<double>> cost_matrix(
                tracks_.size(), std::vector<double>(detections.size(), 0.0)
            );
            for (size_t i = 0; i != tracks_.size(); ++i) {
                for (size_t j = 0; j != detections.size(); ++j) {
                    cost_matrix[i][j] = (tracks_[i].position() - detections[j]).norm();
                }
            }

            // Optimal Macar Algoritmasi ile Eslesmeleri Coz
            std::vector<int> assignments = HungarianOptimizer::solve(cost_matrix, 3.5);
            std::vector<bool> det_matched(detections.size(), false);

            for (size_t i = 0; i != tracks_.size(); ++i) {
                int det_idx = assignments[i];
                if (det_idx != -1) {
                    tracks_[i].update(detections[det_idx]);
                    det_matched[det_idx] = true;
                }
            }

            for (size_t j = 0; j != detections.size(); ++j) {
                if (!det_matched[j]) tracks_.emplace_back(next_id_++, detections[j]);
            }
        } else {
            for (const auto& det : detections) {
                tracks_.emplace_back(next_id_++, det);
            }
        }

        tracks_.erase(
            std::remove_if(tracks_.begin(), tracks_.end(), [](const TrackedObject3D& t) { return t.age > 5; }),
            tracks_.end()
        );
    }

    const std::vector<TrackedObject3D>& tracks() const { return tracks_; }

private:
    std::vector<TrackedObject3D> tracks_;
    int next_id_{1};
};

} // namespace spatiofuse::tracking
