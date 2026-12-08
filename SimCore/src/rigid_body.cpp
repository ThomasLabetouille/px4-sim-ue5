#include "simcore/rigid_body.hpp"

namespace simcore {

StateDerivative computeDerivative(const RigidBodyState& s, const Wrench& w, const MassProperties& mp,
                                  const Vec3& gravity_ned) {
    StateDerivative d;
    d.pos_dot = s.vel_ned;
    d.vel_dot = s.q_nb.rotate(w.force_b) / mp.mass + gravity_ned;
    d.q_dot = s.q_nb.derivative(s.omega_b);
    // Euler's equation: J w_dot = M - w x (J w)
    const Vec3 Jw = mp.inertia * s.omega_b;
    d.omega_dot = mp.inertiaInv * (w.moment_b - s.omega_b.cross(Jw));
    return d;
}

namespace {

RigidBodyState advance(const RigidBodyState& s, const StateDerivative& d, double h) {
    RigidBodyState r;
    r.pos_ned = s.pos_ned + d.pos_dot * h;
    r.vel_ned = s.vel_ned + d.vel_dot * h;
    r.q_nb = s.q_nb + d.q_dot * h;
    r.omega_b = s.omega_b + d.omega_dot * h;
    return r;
}

}  // namespace

RigidBodyState rk4Step(const RigidBodyState& s, double dt, const MassProperties& mp, const Vec3& g,
                       const WrenchFunction& wrench) {
    const StateDerivative k1 = computeDerivative(s, wrench(s), mp, g);
    const RigidBodyState s2 = advance(s, k1, 0.5 * dt);
    const StateDerivative k2 = computeDerivative(s2, wrench(s2), mp, g);
    const RigidBodyState s3 = advance(s, k2, 0.5 * dt);
    const StateDerivative k3 = computeDerivative(s3, wrench(s3), mp, g);
    const RigidBodyState s4 = advance(s, k3, dt);
    const StateDerivative k4 = computeDerivative(s4, wrench(s4), mp, g);

    const double h6 = dt / 6.0;
    RigidBodyState r;
    r.pos_ned = s.pos_ned + (k1.pos_dot + k2.pos_dot * 2.0 + k3.pos_dot * 2.0 + k4.pos_dot) * h6;
    r.vel_ned = s.vel_ned + (k1.vel_dot + k2.vel_dot * 2.0 + k3.vel_dot * 2.0 + k4.vel_dot) * h6;
    r.q_nb = (s.q_nb + (k1.q_dot + k2.q_dot * 2.0 + k3.q_dot * 2.0 + k4.q_dot) * h6).normalized();
    r.omega_b = s.omega_b + (k1.omega_dot + k2.omega_dot * 2.0 + k3.omega_dot * 2.0 + k4.omega_dot) * h6;
    return r;
}

RigidBodyState eulerStep(const RigidBodyState& s, double dt, const MassProperties& mp, const Vec3& g,
                         const WrenchFunction& wrench) {
    RigidBodyState r = advance(s, computeDerivative(s, wrench(s), mp, g), dt);
    r.q_nb = r.q_nb.normalized();
    return r;
}

}  // namespace simcore
