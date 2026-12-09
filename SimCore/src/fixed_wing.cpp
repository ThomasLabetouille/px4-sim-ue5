#include "simcore/fixed_wing.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace simcore {

AirData computeAirData(const RigidBodyState& s, const Environment& env) {
    AirData a{};
    a.v_air_b = s.q_nb.rotateInverse(s.vel_ned - env.wind_ned);
    a.Va = a.v_air_b.norm();
    a.alpha = std::atan2(a.v_air_b.z, a.v_air_b.x);
    a.beta = a.Va > 1e-3 ? std::asin(clamp(a.v_air_b.y / a.Va, -1.0, 1.0)) : 0.0;
    return a;
}

FixedWing::FixedWing(std::string name, const MassProperties& mp, AeroCoefficients a, PropulsionParams p, FwOutputMap map,
                     std::vector<ContactPoint> contacts)
    : a_(a), p_(p), map_(map) {
    name_ = std::move(name);
    mass_ = mp;
    contacts_ = std::move(contacts);
}

void FixedWing::resetActuators() { cmd_ = {}; u_ = {}; }

void FixedWing::setActuatorOutputs(const ActuatorOutputs& out) {
    auto at = [&](int i) { return (i >= 0 && i < kNumActuatorOutputs) ? out[static_cast<size_t>(i)] : 0.0; };
    const double md = map_.max_deflection;
    cmd_.throttle = clamp(at(map_.throttle), 0.0, 1.0);
    if (map_.aileron_left == map_.aileron_right) {
        cmd_.aileron = clamp(at(map_.aileron_right), -1.0, 1.0) * md;
    } else {
        cmd_.aileron = 0.5 * (clamp(at(map_.aileron_right), -1.0, 1.0) - clamp(at(map_.aileron_left), -1.0, 1.0)) * md;
    }
    cmd_.elevator = -clamp(at(map_.elevator), -1.0, 1.0) * md;  // PX4 +pitch up, book +delta_e nose down
    cmd_.rudder = -clamp(at(map_.rudder), -1.0, 1.0) * md;      // PX4 +yaw right, book +delta_r nose left
}

void FixedWing::updateActuators(double dt) {
    const double k = 1.0 - std::exp(-dt / map_.servo_tau);
    u_.aileron += (cmd_.aileron - u_.aileron) * k;
    u_.elevator += (cmd_.elevator - u_.elevator) * k;
    u_.rudder += (cmd_.rudder - u_.rudder) * k;
    u_.throttle += (cmd_.throttle - u_.throttle) * k;
}

std::vector<double> FixedWing::actuatorStates() const { return {u_.aileron, u_.elevator, u_.rudder, u_.throttle}; }

void FixedWing::propeller(double Va, double throttle, double rho, double& thrust, double& torque) const {
    thrust = 0.0;
    torque = 0.0;
    if (throttle <= 1e-6) return;
    if (p_.thrust_map) {
        thrust = std::max(0.0, rho * (p_.t2 * throttle * throttle + p_.t1 * throttle * Va));
        return;
    }
    const double D = p_.D_prop;
    const double twoPi = 2.0 * kPi;
    const double V_in = p_.V_max * throttle;
    const double a = rho * std::pow(D, 5) * p_.C_Q0 / (twoPi * twoPi);
    const double b = rho * std::pow(D, 4) * p_.C_Q1 * Va / twoPi + p_.KQ * p_.KV / p_.R_motor;
    const double c = rho * std::pow(D, 3) * p_.C_Q2 * Va * Va - p_.KQ * V_in / p_.R_motor + p_.KQ * p_.i0;
    const double disc = b * b - 4.0 * a * c;
    if (disc < 0.0) return;
    const double Omega = (-b + std::sqrt(disc)) / (2.0 * a);
    if (Omega <= 0.0) return;
    const double J = twoPi * Va / (Omega * D);
    const double CT = p_.C_T2 * J * J + p_.C_T1 * J + p_.C_T0;
    const double CQ = p_.C_Q2 * J * J + p_.C_Q1 * J + p_.C_Q0;
    const double n = Omega / twoPi;
    thrust = rho * n * n * std::pow(D, 4) * CT;
    torque = rho * n * n * std::pow(D, 5) * CQ;
}

Wrench FixedWing::wrenchFor(const RigidBodyState& s, const Environment& env, const FwControls& u) const {
    const AirData ad = computeAirData(s, env);
    const double Va = ad.Va, alpha = ad.alpha, beta = ad.beta;
    const Vec3& w = s.omega_b;
    const double p = w.x, q = w.y, r = w.z;

    Wrench out{};
    if (Va > 0.5) {
        const double qbar = 0.5 * env.density * Va * Va;
        const double AR = a_.b * a_.b / a_.S_wing;

        // Lift with a smooth transition to flat-plate behaviour past the stall angle alpha0.
        const double e1 = std::exp(-a_.M * (alpha - a_.alpha0));
        const double e2 = std::exp(a_.M * (alpha + a_.alpha0));
        const double sigma = (1.0 + e1 + e2) / ((1.0 + e1) * (1.0 + e2));
        const double sa = std::sin(alpha), ca = std::cos(alpha);
        const double CL_lin = a_.C_L_0 + a_.C_L_alpha * alpha;
        const double CL = (1.0 - sigma) * CL_lin + sigma * 2.0 * (alpha >= 0.0 ? 1.0 : -1.0) * sa * sa * ca;
        const double CD = a_.C_D_p + CL_lin * CL_lin / (kPi * a_.e * AR);

        const double cq = a_.c / (2.0 * Va), bp = a_.b / (2.0 * Va);
        const double F_lift = qbar * a_.S_wing * (CL + a_.C_L_q * cq * q + a_.C_L_delta_e * u.elevator);
        const double F_drag = qbar * a_.S_wing * (CD + a_.C_D_q * cq * q + a_.C_D_delta_e * u.elevator);

        out.force_b.x = -ca * F_drag + sa * F_lift;
        out.force_b.z = -sa * F_drag - ca * F_lift;
        out.force_b.y = qbar * a_.S_wing *
                        (a_.C_Y_0 + a_.C_Y_beta * beta + a_.C_Y_p * bp * p + a_.C_Y_r * bp * r +
                         a_.C_Y_delta_a * u.aileron + a_.C_Y_delta_r * u.rudder);
        out.moment_b.x = qbar * a_.S_wing * a_.b *
                         (a_.C_ell_0 + a_.C_ell_beta * beta + a_.C_ell_p * bp * p + a_.C_ell_r * bp * r +
                          a_.C_ell_delta_a * u.aileron + a_.C_ell_delta_r * u.rudder);
        out.moment_b.y = qbar * a_.S_wing * a_.c *
                         (a_.C_m_0 + a_.C_m_alpha * alpha + a_.C_m_q * cq * q + a_.C_m_delta_e * u.elevator);
        out.moment_b.z = qbar * a_.S_wing * a_.b *
                         (a_.C_n_0 + a_.C_n_beta * beta + a_.C_n_p * bp * p + a_.C_n_r * bp * r +
                          a_.C_n_delta_a * u.aileron + a_.C_n_delta_r * u.rudder);
    }

    double thrust = 0.0, torque = 0.0;
    propeller(Va, u.throttle, env.density, thrust, torque);
    out.force_b.x += thrust;
    out.moment_b.x += -torque;  // reaction of the propeller torque on the airframe
    return out;
}

Wrench FixedWing::wrench(const RigidBodyState& s, const Environment& env) const { return wrenchFor(s, env, u_); }

}  // namespace simcore
