#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "navcpp/eskf.hpp"
#include "navest/nav_runner.hpp"
#include "simcore/fixed_wing.hpp"
#include "reference/eskf_r3.hpp"
#include "simcore/simulator.hpp"

using namespace simcore;
using navest::NavRunner;

namespace {
const std::string kConfig = PX4SIM_CONFIG_DIR;

SimulatorConfig planeConfig(uint64_t seed) {
    SimulatorConfig c;
    c.vehicle_file = kConfig + "/vehicles/aerosonde.json";
    c.seed = seed;
    c.start_airspeed = 25.0;
    c.start_altitude = 150.0;
    return c;
}

struct RunResult {
    double sum_nn = 0, sum_ne = 0;   // sums of squared normalised errors, north and east
    double sum_eh2 = 0;              // sum of squared horizontal errors
    double sum_along = 0, sum_v = 0; // along-track error of the predicted GNSS position, speed
    int n = 0;
    double min_alt = 1e9;
};

// Wings level at constant altitude around the trim, flown on the truth. The Aerosonde has an unstable
// spiral (FA-SIM-001): left alone from trim, it ends on the ground within two minutes. This is a test
// rig, not an autopilot under test; the estimator never sees the truth.
struct TestStabiliser {
    FwControls trim;
    double theta0 = 0.0, h0 = 0.0;
    void apply(FixedWing& fw, const RigidBodyState& s) const {
        const Vec3 e = s.q_nb.toEuler();
        const double h_err = h0 - (-s.pos_ned.z);
        const double theta_cmd = theta0 + std::clamp(0.01 * h_err, -0.15, 0.15);
        FwControls u = trim;
        u.aileron = std::clamp(trim.aileron - 0.5 * e.x - 0.1 * s.omega_b.x, -0.35, 0.35);    // + aileron rolls right
        u.elevator = std::clamp(trim.elevator + 1.0 * (e.y - theta_cmd) + 0.2 * s.omega_b.y, -0.35, 0.35);  // + nose down
        fw.setControls(u);
    }
};

// Level flight of the Aerosonde at 25 m/s, realistic sensors. The filter sees the sensor frames only;
// the truth and the injected GNSS error are read from the simulator for scoring.
RunResult runPlane(uint64_t seed, bool model_bias, double delay_s, double duration_s) {
    const SimulatorConfig c = planeConfig(seed);
    Simulator sim(c);
    auto& fw = dynamic_cast<FixedWing&>(sim.vehicle());
    TestStabiliser stab{fw.controls(), sim.truth().q_nb.toEuler().y, -sim.truth().pos_ned.z};
    auto rc = navest::configFor(c.sensors, c.sensors.mag, true, model_bias);
    if (delay_s >= 0.0) rc.delay_s = delay_s;
    NavRunner nav(rc);
    RunResult r;
    const auto end = static_cast<uint64_t>(duration_s * 1e6);
    while (sim.timeUs() < end) {
        if (auto f = sim.pollSensors()) {
            stab.apply(fw, sim.truth());
            nav.push(*f);
            // Score at 50 Hz once the filter has settled (30 s).
            if (f->time_us % 20000 == 0 && f->time_us >= 30000000 && nav.initialised()) {
                const navest::NavOutput o = nav.output();
                REQUIRE(o.time_us == f->time_us);
                const auto& s = sim.truth();
                const Vec3 truth = frames::llaToNed(frames::nedToLla(s.pos_ned, c.home), o.origin);
                const Vec3 e = o.pos_ned - truth;
                r.sum_nn += (e.x / o.pos_sigma.x) * (e.x / o.pos_sigma.x);
                r.sum_ne += (e.y / o.pos_sigma.y) * (e.y / o.pos_sigma.y);
                r.sum_eh2 += e.x * e.x + e.y * e.y;
                // Position the filter expects the GNSS to report, against the one it does report
                // (noise-free part): a latency error shows up along the track.
                const Vec3 gm = sim.gnssCorrelatedError();
                const Vec3 d = (o.pos_ned + o.gnss_bias) - (truth + gm);
                const double vh = std::hypot(s.vel_ned.x, s.vel_ned.y);
                r.sum_along += (d.x * s.vel_ned.x + d.y * s.vel_ned.y) / vh;
                r.sum_v += vh;
                r.min_alt = std::min(r.min_alt, -s.pos_ned.z);
                ++r.n;
            }
        }
        sim.advance();
    }
    return r;
}
}  // namespace

TEST_CASE("SIM-NAV-001 GNSS bias states off: the filter computes what drone-nav-estimation v1.0 computes") {
    // Same inputs to the modified filter (23 states, bias off) and to the original R3 filter (20 states).
    const SimulatorConfig c = planeConfig(7);
    Simulator sim(c);
    const auto rc = navest::configFor(c.sensors, c.sensors.mag, true, false);
    navcpp::Config c23 = rc.eskf;
    navcpp_r3::Config c20;
    c20.gyro_noise = c23.gyro_noise; c20.accel_noise = c23.accel_noise;
    c20.gyro_bias_rw = c23.gyro_bias_rw; c20.accel_bias_rw = c23.accel_bias_rw;
    c20.gyro_bias0 = c23.gyro_bias0; c20.accel_bias0 = c23.accel_bias0;
    c20.gnss_floor_h = c23.gnss_floor_h; c20.gnss_floor_v = c23.gnss_floor_v; c20.gnss_floor_s = c23.gnss_floor_s;
    c20.baro_noise = c23.baro_noise; c20.heading_sigma = c23.heading_sigma; c20.declination = c23.declination;
    c20.pitot_noise = c23.pitot_noise;
    navcpp::Eskf a(c23);
    navcpp_r3::Eskf b(c20);
    bool init = false;
    bool wind = false;
    double max_dp = 0, max_dq = 0, max_dP = 0;
    for (int i = 0; i < 60000; ++i) {
        if (auto f = sim.pollSensors()) {
            const navcpp::Vec3 acc(f->accel.x, f->accel.y, f->accel.z), gyr(f->gyro.x, f->gyro.y, f->gyro.z);
            if (!init && f->gnss && f->mag && f->baro_altitude_m) {
                const navcpp::Vec3 v(f->gnss->vel_ned.x, f->gnss->vel_ned.y, f->gnss->vel_ned.z);
                const navcpp::Vec3 m(f->mag->x, f->mag->y, f->mag->z);
                a.initialise(navcpp::Vec3::Zero(), v, navcpp::Vec3::Zero(), acc, true, m, true, *f->baro_altitude_m);
                b.initialise(navcpp::Vec3::Zero(), v, navcpp::Vec3::Zero(), acc, true, m, true, *f->baro_altitude_m);
                init = true;
            } else if (init) {
                a.predict(gyr * 0.004, acc * 0.004, 0.004);
                b.predict(gyr * 0.004, acc * 0.004, 0.004);
                if (f->gnss) {
                    const Vec3 p = frames::llaToNed(f->gnss->lla, c.home);
                    const navcpp::Vec3 pe(p.x, p.y, p.z), ve(f->gnss->vel_ned.x, f->gnss->vel_ned.y, f->gnss->vel_ned.z);
                    a.update_gnss(pe, ve, navcpp::Vec3::Zero());
                    b.update_gnss(pe, ve, navcpp::Vec3::Zero());
                }
                if (f->baro_altitude_m) {
                    a.update_baro(*f->baro_altitude_m);
                    b.update_baro(*f->baro_altitude_m);
                }
                if (f->mag) {
                    const navcpp::Vec3 m(f->mag->x, f->mag->y, f->mag->z);
                    a.update_mag_heading(m);
                    b.update_mag_heading(m);
                }
                if (f->diff_pressure_pa && *f->diff_pressure_pa > 0) {
                    const double tas = std::sqrt(2.0 * *f->diff_pressure_pa / 1.2);
                    if (!wind) {
                        a.wind_from_airspeed(tas);
                        b.wind_from_airspeed(tas);
                        wind = true;
                    } else {
                        a.update_airspeed(tas);
                        b.update_airspeed(tas);
                        a.update_sideslip();
                        b.update_sideslip();
                    }
                }
                max_dp = std::max(max_dp, (a.p() - b.p()).norm());
                max_dq = std::max(max_dq, (a.q() - b.q()).norm());
                max_dP = std::max(max_dP, (a.P().topLeftCorner<20, 20>() - b.P()).cwiseAbs().maxCoeff());
            }
        }
        sim.advance();
    }
    MESSAGE("60 s, max differences: position " << max_dp << " m, quaternion " << max_dq << ", covariance " << max_dP);
    CHECK(init);
    CHECK(max_dp < 1e-9);
    CHECK(max_dq < 1e-12);
    CHECK(max_dP < 1e-9);
    CHECK(a.gnss_bias().norm() == 0.0);
    CHECK(a.P().bottomRightCorner<3, 3>().norm() == 0.0);
}

TEST_CASE("SIM-NAV-003 delayed horizon: the estimate does not lag the vehicle") {
    // 120 ms of GNSS latency at 25 m/s is 3 m. With the delayed horizon, the position the filter
    // expects the GNSS to report must sit on the reported one, along the track, within 10 ms.
    const RunResult with = runPlane(21, true, -1.0, 120.0);
    const RunResult without = runPlane(21, true, 0.0, 120.0);  // fusion on arrival, no horizon
    const double v = with.sum_v / with.n;
    const double delay_with = -with.sum_along / with.n / v;
    const double delay_without = -without.sum_along / without.n / (without.sum_v / without.n);
    MESSAGE("apparent delay: " << delay_with * 1e3 << " ms with the delayed horizon, " << delay_without * 1e3
                               << " ms when fusing on arrival (" << with.n << " samples, " << v << " m/s)");
    CHECK(std::abs(delay_with) <= 0.010);
    CHECK(delay_without > 0.080);  // the test can see the defect it guards against
    CHECK(with.min_alt > 100.0);
    CHECK(v > 20.0);
}

TEST_CASE("SIM-NAV-004 GNSS bias states make the announced position uncertainty consistent") {
    // 5 seeds, 180 s each, normalised horizontal error e / sigma pooled over all samples. A consistent
    // filter gives an RMS near 1. Folding the correlated GNSS error into white measurement noise, as
    // EKF2 does, makes the filter overconfident.
    double nn = 0, ne = 0, nn0 = 0, ne0 = 0, eh = 0, eh0 = 0;
    int n = 0, n0 = 0;
    for (uint64_t seed = 31; seed <= 35; ++seed) {
        const RunResult a = runPlane(seed, true, -1.0, 180.0);
        const RunResult b = runPlane(seed, false, -1.0, 180.0);
        nn += a.sum_nn; ne += a.sum_ne; eh += a.sum_eh2; n += a.n;
        nn0 += b.sum_nn; ne0 += b.sum_ne; eh0 += b.sum_eh2; n0 += b.n;
    }
    const double rms_n = std::sqrt(nn / n), rms_e = std::sqrt(ne / n);
    const double rms_n0 = std::sqrt(nn0 / n0), rms_e0 = std::sqrt(ne0 / n0);
    MESSAGE("normalised error RMS (north, east): with bias states " << rms_n << ", " << rms_e
                                                                     << "; GNSS error as white noise " << rms_n0
                                                                     << ", " << rms_e0);
    MESSAGE("horizontal error RMS: " << std::sqrt(eh / n) << " m with bias states, " << std::sqrt(eh0 / n0)
                                     << " m without");
    CHECK(rms_n >= 0.5);
    CHECK(rms_n <= 1.5);
    CHECK(rms_e >= 0.5);
    CHECK(rms_e <= 1.5);
    CHECK(rms_n0 > 1.8);  // the defect the bias states correct is visible
    CHECK(rms_e0 > 1.8);
}
