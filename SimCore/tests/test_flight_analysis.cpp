#include <doctest/doctest.h>

#include <string>

#include "simcore/flight_analysis.hpp"

using namespace simcore;

namespace {
const std::string kConfig = PX4SIM_CONFIG_DIR;

struct Fixture {
    std::unique_ptr<Vehicle> v = loadVehicleFromFile(kConfig + "/vehicles/aerosonde.json");
    FixedWing* fw = dynamic_cast<FixedWing*>(v.get());
    Environment env;
    Fixture() { env.density = 1.2682; }  // density used by the reference parameter set
};
}  // namespace

TEST_CASE("SIM-FW-001 trim in level flight at 25 m/s converges") {
    Fixture f;
    const TrimResult t = trimStraight(*f.fw, 25.0, 0.0, f.env);
    MESSAGE("trim: alpha " << rad2deg(t.alpha) << " deg, beta " << rad2deg(t.beta) << " deg, elevator "
                          << rad2deg(t.controls.elevator) << " deg, throttle " << t.controls.throttle << ", aileron "
                          << rad2deg(t.controls.aileron) << " deg, rudder " << rad2deg(t.controls.rudder)
                          << " deg, iterations " << t.iterations << ", residual " << t.residual);
    REQUIRE(t.converged);
    CHECK(t.residual < 1e-6);
    CHECK(t.alpha > 0.0);
    CHECK(t.controls.throttle > 0.0);
    CHECK(t.controls.throttle < 1.0);
}

TEST_CASE("SIM-FW-002..006 flight modes (QTG-05)") {
    Fixture f;
    const TrimResult t = trimStraight(*f.fw, 25.0, 0.0, f.env);
    REQUIRE(t.converged);
    const MatX A = linearise(*f.fw, toState12(t.state), t.controls, f.env);
    const FlightModes m = flightModes(A);
    const ModeApproximations ap = approximateModes(*f.fw, t, f.env);

    MESSAGE("short period: wn " << m.short_period.wn << " rad/s, zeta " << m.short_period.zeta
                                << " | approx wn " << ap.short_period_wn << ", zeta " << ap.short_period_zeta);
    MESSAGE("phugoid: wn " << m.phugoid.wn << " rad/s, zeta " << m.phugoid.zeta << " | Lanchester " << ap.phugoid_wn);
    MESSAGE("roll: " << m.roll.lambda.real() << " 1/s | approx " << ap.roll_lambda);
    MESSAGE("dutch roll: wn " << m.dutch_roll.wn << " rad/s, zeta " << m.dutch_roll.zeta);
    MESSAGE("spiral: " << m.spiral.lambda.real() << " 1/s (time constant " << m.spiral.time_constant << " s)");

    // SIM-FW-002 (QTG-05a), tolerance fixed in Docs/SRS.md rev A
    CHECK(m.short_period.wn == doctest::Approx(ap.short_period_wn).epsilon(0.10));
    // SIM-FW-003 (QTG-05b)
    CHECK(m.phugoid.wn == doctest::Approx(ap.phugoid_wn).epsilon(0.20));
    // SIM-FW-004 (QTG-05c)
    CHECK(m.roll.lambda.real() == doctest::Approx(ap.roll_lambda).epsilon(0.10));
    // SIM-FW-005
    CHECK(m.short_period.zeta > 0.0);
    CHECK(m.phugoid.zeta > 0.0);
    CHECK(m.dutch_roll.zeta > 0.0);
    CHECK(m.roll.lambda.real() < 0.0);

    // SIM-FW-006: eigenvalues do not depend on the finite-difference step.
    State12 x0 = toState12(t.state);
    MatX A2(12, 12);
    for (int j = 0; j < 12; ++j) {
        const double h = 1e-5 * std::max(1.0, std::abs(x0[static_cast<size_t>(j)]));
        State12 xp = x0, xm = x0;
        xp[static_cast<size_t>(j)] += h;
        xm[static_cast<size_t>(j)] -= h;
        const State12 fp = derivative12(*f.fw, xp, t.controls, f.env), fm = derivative12(*f.fw, xm, t.controls, f.env);
        for (int i = 0; i < 12; ++i) A2(i, j) = (fp[static_cast<size_t>(i)] - fm[static_cast<size_t>(i)]) / (2.0 * h);
    }
    const FlightModes m2 = flightModes(A2);
    CHECK(std::abs(m2.short_period.wn / m.short_period.wn - 1.0) < 1e-4);
    CHECK(std::abs(m2.phugoid.wn / m.phugoid.wn - 1.0) < 1e-4);
    CHECK(std::abs(m2.dutch_roll.wn / m.dutch_roll.wn - 1.0) < 1e-4);
    CHECK(std::abs(m2.roll.lambda.real() / m.roll.lambda.real() - 1.0) < 1e-4);
}

TEST_CASE("trim is a fixed point: the nonlinear model stays in trim for 10 s") {
    Fixture f;
    const TrimResult t = trimStraight(*f.fw, 25.0, 0.0, f.env);
    REQUIRE(t.converged);
    f.fw->setControls(t.controls);
    RigidBodyState s = t.state;
    const WrenchFunction w = [&](const RigidBodyState& x) { return f.fw->wrench(x, f.env); };
    for (int i = 0; i < 10000; ++i) s = rk4Step(s, 0.001, f.fw->massProperties(), {0, 0, kG0}, w);
    CHECK(std::abs(s.pos_ned.z - t.state.pos_ned.z) < 0.05);
    CHECK(std::abs(s.vel_ned.norm() - 25.0) < 0.01);
}

// SIM-FW-005, spiral part. Known failure, see Docs/anomalies/FA-SIM-001.md: the reference coefficient set
// itself gives an unstable spiral (Clb*Cnr - Cnb*Clr < 0). The test is kept, marked as expected to fail,
// so that a change of the model that silently "fixes" it is noticed.
TEST_CASE("SIM-FW-005 spiral time constant above 20 s if unstable (FA-SIM-001)" * doctest::should_fail(true)) {
    Fixture f;
    const TrimResult t = trimStraight(*f.fw, 25.0, 0.0, f.env);
    const FlightModes m = flightModes(linearise(*f.fw, toState12(t.state), t.controls, f.env));
    const auto& a = f.fw->aero();
    const double criterion = a.C_ell_beta * a.C_n_r - a.C_n_beta * a.C_ell_r;
    MESSAGE("spiral criterion Clb*Cnr - Cnb*Clr = " << criterion << " (stable if > 0)");
    CHECK(criterion < 0.0);  // the root cause, asserted explicitly
    if (m.spiral.lambda.real() > 0.0) CHECK(1.0 / m.spiral.lambda.real() > 20.0);
}
