#include <doctest/doctest.h>

#include "test_util.hpp"

#include <cmath>
#include <cstring>
#include <string>
#include <vector>

#include "simcore/simulator.hpp"

using namespace simcore;

namespace {
const std::string kConfig = PX4SIM_CONFIG_DIR;

SimulatorConfig quadConfig(double noise) {
    SimulatorConfig c;
    c.vehicle_file = kConfig + "/vehicles/iris.json";
    c.sensors.noise_scale = noise;
    return c;
}

// Overlapping Allan deviation at cluster time m * dt.
double allanDev(const std::vector<double>& x, double dt, size_t m) {
    std::vector<double> theta(x.size() + 1, 0.0);  // integrated signal
    for (size_t i = 0; i < x.size(); ++i) theta[i + 1] = theta[i] + x[i] * dt;
    const size_t N = theta.size();
    const double tau = static_cast<double>(m) * dt;
    double s = 0.0;
    size_t count = 0;
    for (size_t k = 0; k + 2 * m < N; ++k) {
        const double d = theta[k + 2 * m] - 2.0 * theta[k + m] + theta[k];
        s += d * d;
        ++count;
    }
    return std::sqrt(s / (2.0 * tau * tau * static_cast<double>(count)));
}
}  // namespace

TEST_CASE("SIM-SENS-001 sensor rates on the simulation clock") {
    Simulator sim(quadConfig(1.0));
    int imu = 0, mag = 0, baro = 0, air = 0, gnss = 0;
    for (int i = 0; i < 10000; ++i) {  // 10 s
        if (auto f = sim.step()) {
            ++imu;
            mag += f->mag ? 1 : 0;
            baro += f->baro_pressure_pa ? 1 : 0;
            air += f->diff_pressure_pa ? 1 : 0;
            gnss += f->gnss ? 1 : 0;
        }
    }
    CHECK(imu == 2500);
    CHECK(mag == 500);
    CHECK(baro == 500);
    CHECK(air == 500);
    CHECK(gnss == 99);  // 100 samples produced, the last one still in flight (120 ms latency)
}

TEST_CASE("SIM-SENS-002/005 ideal accelerometer and barometer at rest on the ground") {
    Simulator sim(quadConfig(0.0));
    std::optional<SensorFrame> last;
    for (int i = 0; i < 3000; ++i)
        if (auto f = sim.step(); f && f->baro_pressure_pa) last = f;
    REQUIRE(last);
    CHECK(std::abs(last->accel.x) < 1e-3);
    CHECK(std::abs(last->accel.y) < 1e-3);
    CHECK(relClose(last->accel.z, -kG0, 1e-4));
    // last->time_us is one step behind the current truth; at rest the difference is negligible.
    CHECK(absClose(*last->baro_altitude_m, sim.config().home.alt - sim.truth().pos_ned.z, 1e-6));
}

TEST_CASE("SIM-SENS-003 Allan deviation recovers the white-noise densities (10 min at rest)") {
    Simulator sim(quadConfig(1.0));
    std::vector<double> gx, ax;
    gx.reserve(150000);
    ax.reserve(150000);
    for (int i = 0; i < 600000; ++i)
        if (auto f = sim.step()) { gx.push_back(f->gyro.x); ax.push_back(f->accel.x); }
    const double dt = 0.004;
    // Allan variance of white noise N plus bias random walk K: sigma^2(tau) = N^2 / tau + K^2 tau / 3.
    // Both terms are fitted by linear least squares over tau in [0.04 s, 60 s] (SIM-SENS-003).
    auto fit = [&](const std::vector<double>& x) {
        double a11 = 0, a12 = 0, a22 = 0, b1 = 0, b2 = 0;
        for (size_t m : {10u, 25u, 50u, 100u, 250u, 500u, 1000u, 2500u, 5000u, 10000u, 15000u}) {
            const double tau = static_cast<double>(m) * dt;
            const double av = std::pow(allanDev(x, dt, m), 2);
            // Weighted by 1/av so that every tau counts in relative terms.
            const double w = 1.0 / (av * av);
            const double f1 = 1.0 / tau, f2 = tau / 3.0;
            a11 += w * f1 * f1; a12 += w * f1 * f2; a22 += w * f2 * f2; b1 += w * f1 * av; b2 += w * f2 * av;
        }
        const double det = a11 * a22 - a12 * a12;
        const double N2 = (b1 * a22 - b2 * a12) / det, K2 = (a11 * b2 - a12 * b1) / det;
        return std::pair<double, double>{std::sqrt(std::max(0.0, N2)), std::sqrt(std::max(0.0, K2))};
    };
    const auto [Ng, Kg] = fit(gx);
    const auto [Na, Ka] = fit(ax);
    const auto& imu = sim.config().sensors.imu;
    MESSAGE("gyro  N = " << Ng << " (set " << imu.gyro_noise_density << "), K = " << Kg << " (set " << imu.gyro_bias_rw << ")");
    MESSAGE("accel N = " << Na << " (set " << imu.accel_noise_density << "), K = " << Ka << " (set " << imu.accel_bias_rw << ")");
    CHECK(relClose(Ng, imu.gyro_noise_density, 0.10));
    CHECK(relClose(Na, imu.accel_noise_density, 0.10));
}

TEST_CASE("SIM-SENS-004 GNSS samples are delivered exactly 120 ms after their time of validity") {
    Simulator sim(quadConfig(1.0));
    int n = 0;
    for (int i = 0; i < 5000; ++i)
        if (auto f = sim.step(); f && f->gnss) {
            CHECK(f->time_us - f->gnss->time_us == 120000u);
            ++n;
        }
    CHECK(n > 40);
}

TEST_CASE("SIM-CORE-007 same seed and same commands give a bit-identical trajectory") {
    auto run = [](uint64_t seed) {
        Simulator sim(quadConfig(1.0));
        sim.reset(seed);
        Rng cmd(99);
        double acc = 0.0;
        for (int i = 0; i < 20000; ++i) {
            if (i % 4 == 0) {
                ActuatorOutputs u{};
                for (int m = 0; m < 4; ++m) u[static_cast<size_t>(m)] = 0.70 + 0.05 * cmd.uniform();
                sim.setActuatorOutputs(u);
            }
            if (auto f = sim.step()) acc += f->accel.x + f->gyro.y + (f->gnss ? f->gnss->lla.lat : 0.0);
        }
        const RigidBodyState s = sim.truth();
        return std::vector<double>{s.pos_ned.x, s.pos_ned.y, s.pos_ned.z, s.q_nb.w, s.q_nb.x, s.omega_b.z, acc};
    };
    const auto a = run(5), b = run(5), c = run(6);
    CHECK(std::memcmp(a.data(), b.data(), a.size() * sizeof(double)) == 0);
    CHECK(std::memcmp(a.data(), c.data(), a.size() * sizeof(double)) != 0);
    MESSAGE("final position after 20 s: " << a[0] << ", " << a[1] << ", " << a[2]);
}

TEST_CASE("fixed wing started in the air at trim keeps flying level without autopilot") {
    SimulatorConfig c;
    c.vehicle_file = kConfig + "/vehicles/aerosonde.json";
    c.start_airspeed = 25.0;
    c.start_altitude = 100.0;
    c.initial_yaw = deg2rad(45.0);
    c.sensors.noise_scale = 0.0;
    Simulator sim(c);
    for (int i = 0; i < 5000; ++i) sim.step();
    const auto& s = sim.truth();
    MESSAGE("after 5 s: altitude " << -s.pos_ned.z << " m, speed " << s.vel_ned.norm() << " m/s");
    CHECK(relClose(-s.pos_ned.z, 100.0, 0.01));
    CHECK(relClose(std::atan2(s.vel_ned.y, s.vel_ned.x), deg2rad(45.0), 0.02));
}

TEST_CASE("SIM-SENS-006 the GNSS Gauss-Markov error starts from its stationary distribution") {
    Simulator sim(quadConfig(1.0));
    const auto& g = SensorConfig{}.gnss;
    const int N = 2000;
    double sx = 0, sy = 0, sz = 0, sxx = 0, syy = 0, szz = 0;
    for (int s = 1; s <= N; ++s) {
        sim.reset(static_cast<uint64_t>(s));
        const Vec3 e = sim.gnssCorrelatedError();
        sx += e.x; sy += e.y; sz += e.z;
        sxx += e.x * e.x; syy += e.y * e.y; szz += e.z * e.z;
    }
    const double n = N;
    // Standard error of a sample standard deviation is sigma / sqrt(2N) = 1.6 % here: +-6 % is ~4 sigma.
    CHECK(relClose(std::sqrt(sxx / n - (sx / n) * (sx / n)), g.gm_sigma_h, 0.06));
    CHECK(relClose(std::sqrt(syy / n - (sy / n) * (sy / n)), g.gm_sigma_h, 0.06));
    CHECK(relClose(std::sqrt(szz / n - (sz / n) * (sz / n)), g.gm_sigma_v, 0.06));
    // Mean: standard error sigma / sqrt(N); 4 standard errors.
    CHECK(std::abs(sx / n) < 4.0 * g.gm_sigma_h / std::sqrt(n));
    CHECK(std::abs(sz / n) < 4.0 * g.gm_sigma_v / std::sqrt(n));

    SimulatorConfig ideal = quadConfig(0.1);
    ideal.sensors.correlated_errors = false;
    Simulator si(ideal);
    CHECK(si.gnssCorrelatedError().norm() == 0.0);
}

TEST_CASE("SIM-FLT-001 fault hooks act on the measurements and leave the noise streams untouched") {
    // Same seed, one simulator with faults switched on then off: every measurement outside the fault
    // window is bit-identical to the reference run, inside it differs exactly by the fault.
    SimulatorConfig c = quadConfig(1.0);
    Simulator ref(c), sim(c);
    const Vec3 jump{50.0, -20.0, 0.0}, magd{0.15, 0.0, 0.0};
    int checked = 0;
    for (int i = 0; i < 8000; ++i) {
        const bool on = i >= 2000 && i < 5000;
        if (i == 2000) { sim.setGnssOffset(jump); sim.setMagOffset(magd); sim.setBaroOffset(100.0); }
        if (i == 5000) { sim.setGnssOffset({}); sim.setMagOffset({}); sim.setBaroOffset(0.0); }
        auto a = ref.step();
        auto b = sim.step();
        REQUIRE(a.has_value() == b.has_value());
        if (!a) continue;
        if (a->mag) CHECK((*b->mag - *a->mag - (on ? magd : Vec3{})).norm() < 1e-12);
        if (a->baro_pressure_pa) CHECK(std::abs(*b->baro_pressure_pa - *a->baro_pressure_pa - (on ? 100.0 : 0.0)) < 1e-9);
        if (a->gnss) {
            // GNSS samples are delivered 120 ms after validity: compare in NED at the validity instant.
            const bool valid_on = a->gnss->time_us >= 2000000ull && a->gnss->time_us < 5000000ull;
            const Vec3 d = frames::llaToNed(b->gnss->lla, c.home) - frames::llaToNed(a->gnss->lla, c.home);
            CHECK((d - (valid_on ? jump : Vec3{})).norm() < 1e-6);
            ++checked;
        }
        CHECK(a->accel.x == b->accel.x);
        CHECK(a->gyro.z == b->gyro.z);
    }
    CHECK(checked > 70);
}

TEST_CASE("SIM-FLT-002 blocked Pitot freezes the reading; failed actuator output is forced to zero") {
    SimulatorConfig c;
    c.vehicle_file = kConfig + "/vehicles/aerosonde.json";
    c.start_airspeed = 25.0;
    c.start_altitude = 100.0;
    Simulator sim(c);
    double frozen = -1.0;
    for (int i = 0; i < 3000; ++i) {
        if (i == 1000) sim.setPitotBlocked(true);
        auto f = sim.step();
        if (f && f->diff_pressure_pa && i > 1000) {
            if (frozen < 0) frozen = *f->diff_pressure_pa;
            CHECK(*f->diff_pressure_pa == frozen);
        }
    }
    CHECK(frozen > 100.0);  // ~ 0.5 rho 25^2
    sim.setPitotBlocked(false);
    double last = 0.0;
    int n = 0;
    for (int i = 0; i < 200; ++i)
        if (auto f = sim.step(); f && f->diff_pressure_pa) { last = *f->diff_pressure_pa; ++n; }
    CHECK(n > 0);
    CHECK(last != frozen);

    // Throttle output 0 failed: a full-throttle command leaves the motor stopped.
    ActuatorOutputs u{};
    u[0] = 1.0;
    sim.setActuatorFailed(0, true);
    sim.setActuatorOutputs(u);
    for (int i = 0; i < 500; ++i) sim.advance();
    CHECK(sim.vehicle().actuatorStates()[3] < 1e-4);  // trim throttle decays through the 40 ms servo lag
    sim.setActuatorFailed(0, false);
    sim.setActuatorOutputs(u);
    for (int i = 0; i < 500; ++i) sim.advance();
    CHECK(sim.vehicle().actuatorStates()[3] > 0.99);
}
