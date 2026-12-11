#include "spatiofuse/core/math_core.hpp"
#include "spatiofuse/fusion/extrinsic_fusion.hpp"
#include "spatiofuse/fusion/motion_and_slip_guard.hpp"
#include "spatiofuse/tracking/kalman_tracker_3d.hpp"
#include "spatiofuse/tracking/hungarian.hpp"
#include <iostream>
#include <cmath>
#include <cassert>
#include <random>

using namespace spatiofuse::core;
using namespace spatiofuse::fusion;
using namespace spatiofuse::tracking;

void testOpticalCenterProjection() {
    CameraIntrinsics K;
    Mat4x4 T_ident = Mat4x4::identity();
    LidarCameraFusionEngine engine(K, T_ident);

    LidarPoint pt{0.0, 0.0, 10.0, 0.8};
    auto proj = engine.projectPoint(pt);
    assert(proj.has_value());
    assert(std::abs(proj->u - K.cx) <= 1);
    assert(std::abs(proj->v - K.cy) <= 1);
    std::cout << "[PASS] Test 1: SE(3) and Brown-Conrady Optical Center Projection\n";
}

void testHungarianOptimalAssignment() {
    std::vector<std::vector<double>> cost = {
        {1.0, 8.0, 9.0},
        {7.0, 1.5, 6.0},
        {8.0, 7.0, 1.2}
    };
    auto assign = HungarianOptimizer::solve(cost, 5.0);
    assert(assign[0] == 0 && assign[1] == 1 && assign[2] == 2);
    std::cout << "[PASS] Test 2: O(N^3) Hungarian Optimal Assignment\n";
}

void testKalmanConsistencyNEES() {
    std::mt19937 rng(123);
    const double sigma_meas = 0.15;
    std::normal_distribution<double> noise(0.0, sigma_meas);

    double total_nees = 0.0;
    const int trials = 40;
    const int steps = 30;
    const double dt = 0.1;

    for (int tr = 0; tr != trials; ++tr) {
        TrackedObject3D obj(1, {10.0, 0.0, 0.0});
        for (int s = 0; s != steps; ++s) {
            double t = (s + 1) * dt;
            Vec3 truth(10.0 + 5.0 * t, 0.0, 0.0);
            Vec3 meas(truth.x + noise(rng), truth.y + noise(rng), truth.z + noise(rng));
            obj.predict(dt);
            obj.update(meas, sigma_meas * sigma_meas);

            if (s == steps - 1) {
                double ex = obj.x[0] - truth.x;
                double ey = obj.x[1] - truth.y;
                double ez = obj.x[2] - truth.z;
                double nees = (ex*ex)/obj.P.at(0,0) + (ey*ey)/obj.P.at(1,1) + (ez*ez)/obj.P.at(2,2);
                total_nees += nees;
            }
        }
    }
    double mean_nees = total_nees / trials;
    assert(mean_nees > 1.2 && mean_nees < 5.5);
    std::cout << "[PASS] Test 3: Kalman Filter NEES Consistency (Mean NEES = " << mean_nees << ")\n";
}

void testMotionAlignmentAndSlipGuard() {
    std::vector<LidarPoint> icy_road = {
        {10.0, 0.0, -1.73, 0.09},
        {15.0, 1.0, -1.73, 0.10}
    };
    auto slip = MotionAndSlipGuard::evaluateRoadTraction(icy_road, -1.5, 18.0, 16.5);
    assert(slip.black_ice_warning == true);
    assert(slip.estimated_friction_mu < 0.25);
    std::cout << "[PASS] Test 4: Motion-Compensated Alignment & Black-Ice Slip Risk Guard (mu = " << slip.estimated_friction_mu << ")\n";
}

int main() {
    std::cout << "=== LuxFusion-3D Verification Suite ===\n";
    testOpticalCenterProjection();
    testHungarianOptimalAssignment();
    testKalmanConsistencyNEES();
    testMotionAlignmentAndSlipGuard();
    std::cout << "=== ALL TESTS PASSED (4/4) ===\n";
    return 0;
}
