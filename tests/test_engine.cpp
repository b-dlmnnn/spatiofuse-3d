#include "spatiofuse/core/math_core.hpp"
#include "spatiofuse/fusion/extrinsic_fusion.hpp"
#include "spatiofuse/tracking/kalman_tracker_3d.hpp"
#include <iostream>
#include <cmath>
#include <cassert>

using namespace spatiofuse::core;
using namespace spatiofuse::fusion;
using namespace spatiofuse::tracking;

void testVectorOrthogonality() {
    Vec3 a(3.0, -4.0, 1.5);
    Vec3 b(-1.2, 2.5, 7.0);
    Vec3 c = a.cross(b);
    assert(std::abs(a.dot(c)) < 1e-12);
    assert(std::abs(b.dot(c)) < 1e-12);
    std::cout << "[PASS] Test 1: 3B Vektor Ortogonallik ve Capraz Carpim\n";
}

void testOpticalCenterProjection() {
    CameraIntrinsics K;
    Mat4x4 T = {{
        0.0, -1.0,  0.0, 0.0,
        0.0,  0.0, -1.0, 0.0,
        1.0,  0.0,  0.0, 0.0,
        0.0,  0.0,  0.0, 1.0
    }};
    LidarCameraFusionEngine engine(K, T);

    // Tam kamera optik ekseni uzerindeki nokta (X=20m ileri, Y=0, Z=0)
    LidarPoint pt{20.0, 0.0, 0.0, 1.0};
    auto proj = engine.projectPoint(pt);
    assert(proj.has_value());
    assert(proj->u == static_cast<int>(std::round(K.cx)));
    assert(proj->v == static_cast<int>(std::round(K.cy)));
    assert(std::abs(proj->depth - 20.0) < 1e-9);
    std::cout << "[PASS] Test 2: Optik Eksen Izdusumu ve Derinlik Korunumu\n";
}

void testKalmanVelocityConvergence() {
    MultiObjectTracker3D tracker;
    double dt = 0.1;
    double true_vx = 10.0; // 10 m/s = 36.0 km/h

    for (int step = 0; step != 30; ++step) {
        double t = step * dt;
        tracker.step({Vec3(5.0 + true_vx * t, 0.0, 0.0)}, dt);
    }

    assert(tracker.tracks().size() == 1);
    double est_speed_kmh = tracker.tracks()[0].speedKmh();
    assert(std::abs(est_speed_kmh - 36.0) < 0.5);
    std::cout << "[PASS] Test 3: 3D Kalman Filtresi Hiz Yakinsama (" << est_speed_kmh << " km/h)\n";
}

int main() {
    std::cout << "=== SpatioFuse-3D Birim Test Paketi Baslatildi ===\n";
    testVectorOrthogonality();
    testOpticalCenterProjection();
    testKalmanVelocityConvergence();
    std::cout << "=== TUM TESTLER BASARIYLA GECTI (3/3) ===\n";
    return 0;
}
