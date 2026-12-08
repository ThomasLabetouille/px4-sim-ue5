#include "simcore/flight_analysis.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace simcore {

namespace {

const Vec3 kGravity{0.0, 0.0, kG0};

RigidBodyState trimState(double Va, double gamma, double alpha, double beta) {
    RigidBodyState s;
    const Vec3 v_b{Va * std::cos(alpha) * std::cos(beta), Va * std::sin(beta), Va * std::sin(alpha) * std::cos(beta)};
    s.q_nb = Quat::fromEuler(0.0, alpha + gamma, 0.0);
    s.vel_ned = s.q_nb.rotate(v_b);
    s.pos_ned = {0.0, 0.0, -100.0};
    return s;
}

std::array<double, 6> trimResidual(const FixedWing& fw, double Va, double gamma, const Environment& env,
                                   const std::array<double, 6>& x) {
    const RigidBodyState s = trimState(Va, gamma, x[0], x[1]);
    const FwControls u{x[4], x[2], x[5], x[3]};
    const StateDerivative d = computeDerivative(s, fw.wrenchFor(s, env, u), fw.massProperties(), kGravity);
    // Steady straight flight: inertial acceleration and angular acceleration are zero.
    return {d.vel_dot.x, d.vel_dot.y, d.vel_dot.z, d.omega_dot.x, d.omega_dot.y, d.omega_dot.z};
}

double infNorm(const std::array<double, 6>& r) {
    double m = 0.0;
    for (double v : r) m = std::max(m, std::abs(v));
    return m;
}

}  // namespace

TrimResult trimStraight(const FixedWing& fw, double Va, double gamma, const Environment& env) {
    // x = [alpha, beta, elevator, throttle, aileron, rudder]
    std::array<double, 6> x{0.05, 0.0, -0.1, 0.5, 0.0, 0.0};
    TrimResult res;
    for (int it = 0; it < 50; ++it) {
        const auto r = trimResidual(fw, Va, gamma, env, x);
        res.iterations = it;
        res.residual = infNorm(r);
        if (res.residual < 1e-10) { res.converged = true; break; }
        MatX J(6, 6);
        for (int j = 0; j < 6; ++j) {
            const double h = 1e-6;
            auto xp = x, xm = x;
            xp[static_cast<size_t>(j)] += h;
            xm[static_cast<size_t>(j)] -= h;
            const auto rp = trimResidual(fw, Va, gamma, env, xp), rm = trimResidual(fw, Va, gamma, env, xm);
            for (int i = 0; i < 6; ++i) J(i, j) = (rp[static_cast<size_t>(i)] - rm[static_cast<size_t>(i)]) / (2.0 * h);
        }
        std::vector<double> dx;
        if (!solveLinear(J, {-r[0], -r[1], -r[2], -r[3], -r[4], -r[5]}, dx)) break;
        // Damped step: never move alpha/beta by more than 0.1 rad at once.
        double scale = 1.0;
        for (int k = 0; k < 2; ++k) scale = std::min(scale, 0.1 / std::max(1e-12, std::abs(dx[static_cast<size_t>(k)])));
        for (int k = 0; k < 6; ++k) x[static_cast<size_t>(k)] += scale * dx[static_cast<size_t>(k)];
    }
    res.alpha = x[0];
    res.beta = x[1];
    res.controls = {x[4], x[2], x[5], x[3]};
    res.state = trimState(Va, gamma, x[0], x[1]);
    // A trim with a throttle outside [0, 1] is not physically achievable.
    if (x[3] < 0.0 || x[3] > 1.0) res.converged = false;
    return res;
}

State12 toState12(const RigidBodyState& s) {
    const Vec3 v_b = s.q_nb.rotateInverse(s.vel_ned);
    const Vec3 e = s.q_nb.toEuler();
    return {s.pos_ned.x, s.pos_ned.y, s.pos_ned.z, v_b.x, v_b.y, v_b.z, e.x, e.y, e.z, s.omega_b.x, s.omega_b.y, s.omega_b.z};
}

RigidBodyState fromState12(const State12& x) {
    RigidBodyState s;
    s.pos_ned = {x[0], x[1], x[2]};
    s.q_nb = Quat::fromEuler(x[6], x[7], x[8]);
    s.vel_ned = s.q_nb.rotate({x[3], x[4], x[5]});
    s.omega_b = {x[9], x[10], x[11]};
    return s;
}

State12 derivative12(const FixedWing& fw, const State12& x, const FwControls& u, const Environment& env) {
    const RigidBodyState s = fromState12(x);
    const StateDerivative d = computeDerivative(s, fw.wrenchFor(s, env, u), fw.massProperties(), kGravity);
    const Vec3 v_b{x[3], x[4], x[5]};
    // Body-axis velocity derivative: R^T a_n - w x v_b
    const Vec3 vb_dot = s.q_nb.rotateInverse(d.vel_dot) - s.omega_b.cross(v_b);
    const double phi = x[6], theta = x[7];
    const double p = x[9], q = x[10], r = x[11];
    const double phi_dot = p + (q * std::sin(phi) + r * std::cos(phi)) * std::tan(theta);
    const double theta_dot = q * std::cos(phi) - r * std::sin(phi);
    const double psi_dot = (q * std::sin(phi) + r * std::cos(phi)) / std::cos(theta);
    return {d.pos_dot.x, d.pos_dot.y, d.pos_dot.z, vb_dot.x, vb_dot.y, vb_dot.z, phi_dot, theta_dot, psi_dot,
            d.omega_dot.x, d.omega_dot.y, d.omega_dot.z};
}

MatX linearise(const FixedWing& fw, const State12& x0, const FwControls& u0, const Environment& env) {
    MatX A(12, 12);
    for (int j = 0; j < 12; ++j) {
        const double h = 1e-6 * std::max(1.0, std::abs(x0[static_cast<size_t>(j)]));
        State12 xp = x0, xm = x0;
        xp[static_cast<size_t>(j)] += h;
        xm[static_cast<size_t>(j)] -= h;
        const State12 fp = derivative12(fw, xp, u0, env), fm = derivative12(fw, xm, u0, env);
        for (int i = 0; i < 12; ++i) A(i, j) = (fp[static_cast<size_t>(i)] - fm[static_cast<size_t>(i)]) / (2.0 * h);
    }
    return A;
}

namespace {

Mode makeMode(std::complex<double> l) {
    Mode m;
    m.lambda = l;
    m.wn = std::abs(l);
    m.zeta = m.wn > 0 ? -l.real() / m.wn : 0.0;
    m.time_constant = (std::abs(l.imag()) < 1e-12 && l.real() != 0.0) ? -1.0 / l.real() : 0.0;
    return m;
}

}  // namespace

FlightModes flightModes(const MatX& A) {
    FlightModes fm;
    fm.longitudinal = eigenvalues(A.select({3, 5, 10, 7}));  // u, w, q, theta
    fm.lateral = eigenvalues(A.select({4, 9, 11, 6}));       // v, p, r, phi

    std::vector<std::complex<double>> lc, lr;
    for (auto l : fm.longitudinal) (std::abs(l.imag()) > 1e-9 ? lc : lr).push_back(l);
    if (lc.size() == 4) {
        std::sort(lc.begin(), lc.end(), [](auto a, auto b) { return std::abs(a) < std::abs(b); });
        fm.phugoid = makeMode(lc[0]);
        fm.short_period = makeMode(lc[2]);
    } else {
        throw std::runtime_error("flightModes: longitudinal modes are not two oscillatory pairs");
    }

    std::vector<std::complex<double>> latc, latr;
    for (auto l : fm.lateral) (std::abs(l.imag()) > 1e-9 ? latc : latr).push_back(l);
    if (latc.size() == 2 && latr.size() == 2) {
        fm.dutch_roll = makeMode(latc[0]);
        std::sort(latr.begin(), latr.end(), [](auto a, auto b) { return a.real() < b.real(); });
        fm.roll = makeMode(latr[0]);    // fast, strongly damped
        fm.spiral = makeMode(latr[1]);  // slow, near zero
    } else {
        throw std::runtime_error("flightModes: unexpected lateral eigenstructure");
    }
    return fm;
}

ModeApproximations approximateModes(const FixedWing& fw, const TrimResult& trim, const Environment& env) {
    const auto& a = fw.aero();
    const auto& mp = fw.massProperties();
    const double Va = trim.state.vel_ned.norm();
    const double qbar = 0.5 * env.density * Va * Va;
    const double S = a.S_wing, c = a.c, b = a.b;
    const double Jx = mp.inertia(0, 0), Jy = mp.inertia(1, 1), Jz = mp.inertia(2, 2), Jxz = -mp.inertia(0, 2);
    const double AR = b * b / S;
    const double CL_lin = a.C_L_0 + a.C_L_alpha * trim.alpha;
    const double CD = a.C_D_p + CL_lin * CL_lin / (kPi * a.e * AR);

    ModeApproximations ap{};
    // Short period (constant speed): Z_alpha [m/s^2/rad], M_alpha [1/s^2], M_q [1/s].
    const double Z_alpha = -qbar * S * (a.C_L_alpha + CD) / mp.mass;
    const double M_alpha = qbar * S * c * a.C_m_alpha / Jy;
    const double M_q = qbar * S * c * a.C_m_q * c / (2.0 * Va) / Jy;
    ap.short_period_wn = std::sqrt(Z_alpha * M_q / Va - M_alpha);
    ap.short_period_zeta = -(M_q + Z_alpha / Va) / (2.0 * ap.short_period_wn);
    ap.phugoid_wn = std::sqrt(2.0) * kG0 / Va;
    // Roll subsidence: L_p with the inertia coupling of Beard & McLain (Gamma3, Gamma4).
    const double G = Jx * Jz - Jxz * Jxz;
    const double Cp_p = (Jz / G) * a.C_ell_p + (Jxz / G) * a.C_n_p;
    ap.roll_lambda = qbar * S * b * Cp_p * b / (2.0 * Va);
    return ap;
}

}  // namespace simcore
