#include <doctest/doctest.h>

#include <cmath>
#include <vector>

#include "simcore/rigid_body.hpp"

using namespace simcore;

namespace {

const Vec3 kNoGravity{0, 0, 0};
const WrenchFunction kNoWrench = [](const RigidBodyState&) { return Wrench{}; };

// Axisymmetric body (Jx = Jy = I, Jz = I3), torque-free: wz is constant and (wx, wy) rotate at
// Omega = (I3 - I) / I * wz. Exact solution: wx = A cos(Omega t), wy = A sin(Omega t).
double precessionError(double dt, double T) {
    const double I = 0.5, I3 = 0.8, A = 0.7, wz = 3.0;
    const MassProperties mp = MassProperties::make(2.0, Mat3::diag(I, I, I3));
    RigidBodyState s;
    s.omega_b = {A, 0.0, wz};
    const long n = std::lround(T / dt);
    for (long i = 0; i < n; ++i) s = rk4Step(s, dt, mp, kNoGravity, kNoWrench);
    const double Om = (I3 - I) / I * wz;
    const Vec3 exact{A * std::cos(Om * T), A * std::sin(Om * T), wz};
    return (s.omega_b - exact).norm();
}

}  // namespace

TEST_CASE("SIM-CORE-003 RK4 converges with order 4") {
    const double T = 10.0;
    const double e1 = precessionError(0.04, T), e2 = precessionError(0.02, T), e3 = precessionError(0.01, T);
    const double p1 = std::log2(e1 / e2), p2 = std::log2(e2 / e3);
    MESSAGE("RK4 errors: " << e1 << " " << e2 << " " << e3 << ", observed orders " << p1 << " " << p2);
    CHECK(p1 == doctest::Approx(4.0).epsilon(0.05));
    CHECK(p2 == doctest::Approx(4.0).epsilon(0.05));
    // Sanity check of the test itself: explicit Euler on the same problem is first order.
    auto eulerErr = [&](double dt) {
        const MassProperties mp = MassProperties::make(2.0, Mat3::diag(0.5, 0.5, 0.8));
        RigidBodyState s;
        s.omega_b = {0.7, 0.0, 3.0};
        for (long i = 0; i < std::lround(T / dt); ++i) s = eulerStep(s, dt, mp, kNoGravity, kNoWrench);
        const double Om = (0.8 - 0.5) / 0.5 * 3.0;
        return (s.omega_b - Vec3{0.7 * std::cos(Om * T), 0.7 * std::sin(Om * T), 3.0}).norm();
    };
    CHECK(std::log2(eulerErr(0.002) / eulerErr(0.001)) == doctest::Approx(1.0).epsilon(0.1));
}

TEST_CASE("SIM-CORE-004 torque-free body conserves angular momentum and energy over 60 s") {
    const Mat3 J = Mat3::diag(0.8244, 1.135, 1.759);  // asymmetric: the motion is not trivial
    const MassProperties mp = MassProperties::make(11.0, J);
    RigidBodyState s;
    s.q_nb = Quat::fromEuler(0.3, -0.2, 1.0);
    s.omega_b = {0.9, -0.4, 0.6};
    auto L = [&](const RigidBodyState& x) { return x.q_nb.rotate(J * x.omega_b); };
    auto E = [&](const RigidBodyState& x) { return 0.5 * x.omega_b.dot(J * x.omega_b); };
    const Vec3 L0 = L(s);
    const double E0 = E(s);
    for (int i = 0; i < 60000; ++i) s = rk4Step(s, 0.001, mp, kNoGravity, kNoWrench);
    MESSAGE("relative drift: L " << (L(s) - L0).norm() / L0.norm() << ", E " << std::abs(E(s) - E0) / E0);
    CHECK((L(s) - L0).norm() / L0.norm() < 1e-9);
    CHECK(std::abs(E(s) - E0) / E0 < 1e-9);
}

TEST_CASE("free fall matches the analytic parabola (RK4 is exact for polynomials)") {
    const MassProperties mp = MassProperties::make(1.0, Mat3::identity());
    RigidBodyState s;
    s.vel_ned = {3.0, -1.0, -5.0};
    for (int i = 0; i < 2000; ++i) s = rk4Step(s, 0.001, mp, Vec3{0, 0, kG0}, kNoWrench);
    CHECK(s.pos_ned.x == doctest::Approx(6.0));
    CHECK(s.pos_ned.y == doctest::Approx(-2.0));
    CHECK(s.pos_ned.z == doctest::Approx(-10.0 + 0.5 * kG0 * 4.0));
}

TEST_CASE("a body-frame force is applied in the rotated direction") {
    const MassProperties mp = MassProperties::make(2.0, Mat3::identity());
    RigidBodyState s;
    s.q_nb = Quat::fromEuler(0, 0, kPi / 2);  // nose to the East
    const WrenchFunction push = [](const RigidBodyState&) { return Wrench{{4.0, 0, 0}, {}}; };
    s = rk4Step(s, 1.0, mp, kNoGravity, push);
    CHECK(s.vel_ned.x == doctest::Approx(0.0).epsilon(1e-12));
    CHECK(s.vel_ned.y == doctest::Approx(2.0));
}
