// 6-DOF rigid body: Newton-Euler equations, RK4 integration.
#pragma once

#include <functional>

#include "simcore/math.hpp"

namespace simcore {

struct RigidBodyState {
    Vec3 pos_ned;     // position of the centre of gravity in NED [m]
    Vec3 vel_ned;     // inertial velocity in NED [m/s]
    Quat q_nb;        // attitude, body (FRD) to NED
    Vec3 omega_b;     // angular rate in body frame [rad/s]
};

// External forces and moments in the body frame, about the centre of gravity, gravity excluded.
struct Wrench {
    Vec3 force_b;
    Vec3 moment_b;
    Wrench& operator+=(const Wrench& o) { force_b += o.force_b; moment_b += o.moment_b; return *this; }
};

struct MassProperties {
    double mass = 1.0;   // kg
    Mat3 inertia = Mat3::identity();  // kg m^2, body frame, about the CG
    Mat3 inertiaInv = Mat3::identity();

    static MassProperties make(double m, const Mat3& J) { return {m, J, J.inverse()}; }
};

struct StateDerivative {
    Vec3 pos_dot;
    Vec3 vel_dot;
    Quat q_dot;
    Vec3 omega_dot;
};

using WrenchFunction = std::function<Wrench(const RigidBodyState&)>;

// Equations of motion. gravity_ned is the gravity acceleration vector (normally (0, 0, g0)).
StateDerivative computeDerivative(const RigidBodyState& s, const Wrench& w, const MassProperties& mp,
                                  const Vec3& gravity_ned);

// One classical 4th-order Runge-Kutta step. The wrench is re-evaluated at each stage, so the
// aerodynamics see the intermediate states. The quaternion is renormalised at the end of the step.
RigidBodyState rk4Step(const RigidBodyState& s, double dt, const MassProperties& mp, const Vec3& gravity_ned,
                       const WrenchFunction& wrench);

// Explicit Euler, kept only as a reference to measure the convergence order of RK4 in the tests.
RigidBodyState eulerStep(const RigidBodyState& s, double dt, const MassProperties& mp, const Vec3& gravity_ned,
                         const WrenchFunction& wrench);

}  // namespace simcore
