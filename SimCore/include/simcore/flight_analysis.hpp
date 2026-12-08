// Off-line analysis of the fixed-wing model: trim, linearisation and flight modes.
#pragma once

#include <array>
#include <complex>
#include <vector>

#include "simcore/fixed_wing.hpp"
#include "simcore/linalg.hpp"

namespace simcore {

struct TrimResult {
    bool converged = false;
    int iterations = 0;
    double residual = 0.0;   // infinity norm of the 6 accelerations at the solution
    double alpha = 0.0, beta = 0.0;
    FwControls controls;
    RigidBodyState state;
};

// Steady, wings-level, straight flight at airspeed Va and flight-path angle gamma (positive climbing).
// Solves the six force and moment equations for (alpha, beta, elevator, throttle, aileron, rudder)
// with a Newton iteration on a finite-difference Jacobian.
TrimResult trimStraight(const FixedWing& fw, double Va, double gamma, const Environment& env);

// 12-state Euler-angle model used for the modal analysis:
//   x = [pn pe pd u v w phi theta psi p q r], body velocities in FRD.
using State12 = std::array<double, 12>;
State12 toState12(const RigidBodyState& s);
RigidBodyState fromState12(const State12& x);
State12 derivative12(const FixedWing& fw, const State12& x, const FwControls& u, const Environment& env);

// Jacobian A = df/dx at (x0, u0), central differences.
MatX linearise(const FixedWing& fw, const State12& x0, const FwControls& u0, const Environment& env);

struct Mode {
    std::complex<double> lambda;
    double wn = 0.0;    // natural frequency [rad/s]
    double zeta = 0.0;  // damping ratio (1 for a stable real root, -1 for an unstable one)
    double time_constant = 0.0;  // -1/re for real roots [s]
};

struct FlightModes {
    Mode short_period, phugoid, roll, spiral, dutch_roll;
    std::vector<std::complex<double>> longitudinal, lateral;
};

// Longitudinal subsystem (u, w, q, theta) and lateral subsystem (v, p, r, phi).
FlightModes flightModes(const MatX& A);

// Classical literal approximations, computed directly from the coefficients (independent of the Jacobian).
struct ModeApproximations {
    double short_period_wn, short_period_zeta;
    double phugoid_wn;      // Lanchester: sqrt(2) g / Va
    double roll_lambda;     // pure roll subsidence
};
ModeApproximations approximateModes(const FixedWing& fw, const TrimResult& trim, const Environment& env);

}  // namespace simcore
