#include "simcore/quadrotor.hpp"

#include <cmath>
#include <utility>

namespace simcore {

Multirotor::Multirotor(std::string name, const MassProperties& mp, MultirotorParams p, std::vector<ContactPoint> contacts)
    : p_(std::move(p)) {
    name_ = std::move(name);
    mass_ = mp;
    contacts_ = std::move(contacts);
    resetActuators();
}

void Multirotor::resetActuators() {
    cmd_.assign(p_.rotors.size(), 0.0);
    omega_.assign(p_.rotors.size(), 0.0);
}

void Multirotor::setActuatorOutputs(const ActuatorOutputs& u) {
    for (size_t i = 0; i < p_.rotors.size(); ++i) {
        const int idx = p_.rotors[i].output;
        const double v = (idx >= 0 && idx < kNumActuatorOutputs) ? u[static_cast<size_t>(idx)] : 0.0;
        cmd_[i] = clamp(v, 0.0, 1.0) * p_.max_rot_velocity;
    }
}

void Multirotor::updateActuators(double dt) {
    for (size_t i = 0; i < omega_.size(); ++i) {
        const double tau = cmd_[i] > omega_[i] ? p_.tau_up : p_.tau_down;
        // Exact discretisation of a first-order lag over dt.
        omega_[i] += (cmd_[i] - omega_[i]) * (1.0 - std::exp(-dt / tau));
    }
}

Wrench Multirotor::wrench(const RigidBodyState& s, const Environment& env) const {
    Wrench w{};
    for (size_t i = 0; i < p_.rotors.size(); ++i) {
        const auto& r = p_.rotors[i];
        const double thrust = p_.motor_constant * omega_[i] * omega_[i];
        const Vec3 f{0.0, 0.0, -thrust};  // along -z (up)
        w.force_b += f;
        w.moment_b += r.pos_b.cross(f) + Vec3{0.0, 0.0, r.direction * p_.moment_constant * thrust};
    }
    const Vec3 v_air_b = s.q_nb.rotateInverse(s.vel_ned - env.wind_ned);
    w.force_b += Vec3{-p_.linear_drag.x * v_air_b.x, -p_.linear_drag.y * v_air_b.y, -p_.linear_drag.z * v_air_b.z};
    return w;
}

double Multirotor::hoverRotorSpeed() const {
    const double n = static_cast<double>(p_.rotors.size());
    return std::sqrt(mass_.mass * kG0 / (n * p_.motor_constant));
}

}  // namespace simcore
