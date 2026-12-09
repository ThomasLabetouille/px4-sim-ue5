#include "navest/nav_runner.hpp"

#include <cmath>

#include "simcore/atmosphere.hpp"

namespace navest {

namespace {
navcpp::Vec3 toEigen(const simcore::Vec3& v) { return {v.x, v.y, v.z}; }
simcore::Vec3 toSim(const navcpp::Vec3& v) { return {v[0], v[1], v[2]}; }
constexpr double kRho0 = 1.225;  // sea-level density, for equivalent airspeed
}  // namespace

RunnerConfig configFor(const simcore::SensorConfig& s, const simcore::MagConfig& mag, bool fixed_wing,
                       bool model_gnss_bias) {
    RunnerConfig r;
    navcpp::Config& c = r.eskf;
    const double k = s.noise_scale;
    // IMU: the densities the SimCore model uses (white noise scaled like the model's).
    c.gyro_noise = s.imu.gyro_noise_density * k;
    c.accel_noise = s.imu.accel_noise_density * k;
    c.gyro_bias_rw = std::max(s.imu.gyro_bias_rw * (s.correlated_errors ? 1.0 : 0.0), 1e-6);
    c.accel_bias_rw = std::max(s.imu.accel_bias_rw * (s.correlated_errors ? 1.0 : 0.0), 1e-5);
    c.gyro_bias0 = 0.005;   // rad/s: the model starts unbiased, the filter is not told so
    c.accel_bias0 = 0.1;    // m/s^2
    // GNSS: the white part is the measurement noise; the Gauss-Markov part is either a state
    // (model_gnss_bias) or, as in EKF2, folded into the measurement noise.
    const auto& g = s.gnss;
    const double kc = s.correlated_errors ? k : 0.0;  // the Gauss-Markov error exists only with correlated errors
    if (model_gnss_bias && kc > 0.0) {
        c.gnss_floor_h = std::max(g.white_noise_h * k, 0.02);
        c.gnss_floor_v = std::max(g.white_noise_v * k, 0.02);
        c.gnss_bias_sigma_h = g.gm_sigma_h * kc;
        c.gnss_bias_sigma_v = g.gm_sigma_v * kc;
        c.gnss_bias_tau = g.gm_tau;
    } else {
        c.gnss_floor_h = std::max(std::hypot(g.white_noise_h * k, g.gm_sigma_h * kc), 0.02);
        c.gnss_floor_v = std::max(std::hypot(g.white_noise_v * k, g.gm_sigma_v * kc), 0.02);
    }
    c.gnss_floor_s = std::max(g.vel_noise * k, 0.02);
    // Barometer: 2 Pa is ~0.17 m near sea level.
    c.baro_noise = std::max(s.baro.noise_pa * k / 12.0, 0.05);
    c.baro_drift_sigma = 5.0;
    c.baro_drift_tau = 600.0;
    // Magnetometer heading: noise over the horizontal field.
    const double bh = std::hypot(mag.field_ned.x, mag.field_ned.y);
    c.heading_sigma = std::max(3.0 * mag.noise * k / bh, 0.01);
    c.declination = std::atan2(mag.field_ned.y, mag.field_ned.x);
    // Air data (drone-nav-estimation R3 values, the SimCore Pitot is better than that).
    c.pitot_noise = 0.5;
    r.fixed_wing = fixed_wing;
    r.delay_s = g.latency + 0.004;
    return r;
}

NavRunner::NavRunner(const RunnerConfig& cfg) : cfg_(cfg), core_(cfg.eskf) {}

navcpp::Vec3 NavRunner::gnssNed(const simcore::frames::Lla& lla) const {
    return toEigen(simcore::frames::llaToNed(lla, origin_));
}

void NavRunner::push(const simcore::SensorFrame& f) {
    const double dt = have_imu_ ? static_cast<double>(f.time_us - last_imu_us_) * 1e-6 : 0.004;
    last_imu_us_ = f.time_us;
    have_imu_ = true;
    ++stats_.imu;
    bool ok = imu_.push({f.time_us, toEigen(f.gyro) * dt, toEigen(f.accel) * dt, dt});
    if (f.mag) {
        last_mag_ = toEigen(*f.mag);
        have_mag_ = true;
        ok &= mag_.push({f.time_us, last_mag_});
    }
    if (f.baro_altitude_m) {
        last_baro_ = *f.baro_altitude_m;
        have_baro_ = true;
        ok &= baro_.push({f.time_us, last_baro_});
    }
    if (f.diff_pressure_pa && cfg_.fixed_wing && have_baro_) {
        const double dp = std::max(*f.diff_pressure_pa, 0.0);
        const double rho = simcore::standardAtmosphere(last_baro_).density_kgm3;
        const double tas = std::sqrt(2.0 * dp / kRho0) * std::sqrt(kRho0 / rho);
        ok &= air_.push({f.time_us, tas});
    }
    if (f.gnss) {
        last_gnss_ = {f.gnss->time_us, f.gnss->lla, toEigen(f.gnss->vel_ned)};
        have_gnss_ = true;
        ok &= gnss_.push(last_gnss_);
    }
    if (!ok) ++stats_.dropped;

    if (!initialised_) {
        f_sum_ += toEigen(f.accel);
        ++f_count_;
        tryInitialise();
        if (!initialised_) {
            // Before alignment nothing is fused: keep only what the delayed horizon could still need.
            while (imu_.size() > 64) imu_.pop();
            while (gnss_.size() > 8) gnss_.pop();
            while (baro_.size() > 16) baro_.pop();
            while (mag_.size() > 16) mag_.pop();
            while (air_.size() > 16) air_.pop();
            return;
        }
    }
    const auto delay_us = static_cast<uint64_t>(std::llround(cfg_.delay_s * 1e6));
    if (f.time_us > delay_us) process(f.time_us - delay_us);
}

void NavRunner::tryInitialise() {
    if (!have_gnss_ || static_cast<double>(last_imu_us_) * 1e-6 < cfg_.align_time_s) return;
    // The local frame is anchored on this fix, as EKF2 does.
    origin_ = last_gnss_.lla;
    const navcpp::Vec3 f_mean = f_sum_ / f_count_;
    core_.initialise(navcpp::Vec3::Zero(), last_gnss_.vel, navcpp::Vec3::Zero(), f_mean, have_mag_, last_mag_,
                     have_baro_, last_baro_);
    initialised_ = true;
    t_core_ = last_gnss_.t;
    // The filter starts at the instant of that fix: older samples and measurements are discarded.
    while (!imu_.empty() && imu_.front().t <= t_core_) imu_.pop();
    while (!gnss_.empty() && gnss_.front().t <= t_core_) gnss_.pop();
    while (!baro_.empty() && baro_.front().t <= t_core_) baro_.pop();
    while (!mag_.empty() && mag_.front().t <= t_core_) mag_.pop();
    while (!air_.empty() && air_.front().t <= t_core_) air_.pop();
}

void NavRunner::process(uint64_t horizon) {
    while (!imu_.empty() && imu_.front().t <= horizon) {
        const Imu s = imu_.front();
        imu_.pop();
        core_.predict(s.dth, s.dv, s.dt);
        t_core_ = s.t;
        fuseUpTo(t_core_);
    }
}

void NavRunner::fuseUpTo(uint64_t t) {
    while (!gnss_.empty() && gnss_.front().t <= t) {
        const Gnss g = gnss_.front();
        gnss_.pop();
        core_.update_gnss(gnssNed(g.lla), g.vel, navcpp::Vec3::Zero());
        ++stats_.gnss;
    }
    while (!baro_.empty() && baro_.front().t <= t) {
        core_.update_baro(baro_.front().value);
        baro_.pop();
        ++stats_.baro;
    }
    while (!mag_.empty() && mag_.front().t <= t) {
        core_.update_mag_heading(mag_.front().m);
        mag_.pop();
        ++stats_.mag;
    }
    while (!air_.empty() && air_.front().t <= t) {
        const double tas = air_.front().value;
        air_.pop();
        if (tas < cfg_.eskf.min_airspeed) continue;
        if (!wind_on_) {  // replay_main.cpp: the first valid airspeed initialises the wind
            core_.wind_from_airspeed(tas / (1.0 + core_.tas_scale()));
            wind_on_ = true;
            continue;
        }
        core_.update_airspeed(tas);
        core_.update_sideslip();
        ++stats_.airspeed;
    }
}

NavOutput NavRunner::output() const {
    NavOutput o;
    if (!initialised_) return o;
    navcpp::Eskf e = core_;  // output predictor: the delayed filter brought forward through the buffer
    uint64_t t = t_core_;
    for (std::size_t i = 0; i < imu_.size(); ++i) {
        const Imu& s = imu_.at(i);
        e.predict(s.dth, s.dv, s.dt);
        t = s.t;
    }
    o.valid = true;
    o.time_us = t;
    o.pos_ned = toSim(e.p());
    o.vel_ned = toSim(e.v());
    o.q_nb = e.q();
    o.pos_sigma = {std::sqrt(e.P()(navcpp::IP, navcpp::IP)), std::sqrt(e.P()(navcpp::IP + 1, navcpp::IP + 1)),
                   std::sqrt(e.P()(navcpp::IP + 2, navcpp::IP + 2))};
    o.gnss_bias = toSim(e.gnss_bias());
    o.origin = origin_;
    return o;
}

}  // namespace navest
