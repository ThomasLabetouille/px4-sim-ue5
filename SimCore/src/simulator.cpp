#include "simcore/simulator.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "simcore/atmosphere.hpp"
#include "simcore/fixed_wing.hpp"
#include "simcore/flight_analysis.hpp"
#include "simcore/ground_contact.hpp"

namespace simcore {

namespace {
const Vec3 kGravity{0.0, 0.0, kG0};
Vec3 gaussVec(Rng& r) {
    const double a = r.gaussian(), b = r.gaussian(), c = r.gaussian();
    return {a, b, c};
}
}  // namespace

Simulator::Simulator(SimulatorConfig cfg) : cfg_(std::move(cfg)) {
    vehicle_ = loadVehicleFromFile(cfg_.vehicle_file);
    reset(cfg_.seed);
}

Simulator::~Simulator() = default;

void Simulator::reset(uint64_t seed) {
    cfg_.seed = seed;
    t_us_ = 0;
    rng_imu_ = Rng::stream(seed, 1);
    rng_mag_ = Rng::stream(seed, 2);
    rng_baro_ = Rng::stream(seed, 3);
    rng_air_ = Rng::stream(seed, 4);
    rng_gnss_ = Rng::stream(seed, 5);
    rng_wind_ = Rng::stream(seed, 6);
    accel_bias_ = gyro_bias_ = gnss_gm_ = gust_ = Vec3{};
    // The GNSS Gauss-Markov error starts from its stationary distribution (SIM-SENS-006): a receiver
    // that has been on for a while does not start with zero error. Starting at zero would understate
    // the error during the first minutes, exactly when PX4 sets its origin and home.
    if (cfg_.sensors.correlated_errors) {
        const auto& g = cfg_.sensors.gnss;
        const Vec3 n = gaussVec(rng_gnss_);
        const double kc = cfg_.sensors.noise_scale;
        gnss_gm_ = {g.gm_sigma_h * kc * n.x, g.gm_sigma_h * kc * n.y, g.gm_sigma_v * kc * n.z};
    }
    baro_drift_ = 0.0;
    gnss_queue_.clear();
    gnss_enabled_ = true;
    gnss_offset_ = mag_offset_ = Vec3{};
    pitot_blocked_ = pitot_frozen_valid_ = false;
    pitot_frozen_pa_ = baro_offset_ = 0.0;
    failed_outputs_ = 0;
    last_frame_us_ = ~0ULL;
    vehicle_->resetActuators();
    initState();
}

void Simulator::initState() {
    state_ = RigidBodyState{};
    const Quat yaw = Quat::fromEuler(0.0, 0.0, cfg_.initial_yaw);
    auto* fw = dynamic_cast<FixedWing*>(vehicle_.get());
    if (cfg_.start_airspeed && fw) {
        Environment env = environment();
        const TrimResult t = trimStraight(*fw, *cfg_.start_airspeed, 0.0, env);
        if (!t.converged) throw std::runtime_error("Simulator: cannot trim at the requested airspeed");
        fw->setControls(t.controls);
        state_ = t.state;
        state_.q_nb = (yaw * state_.q_nb).normalized();
        state_.vel_ned = yaw.rotate(state_.vel_ned);
        state_.pos_ned = {0.0, 0.0, -cfg_.start_altitude};
    } else {
        // On the ground: the lowest contact point just touches the ground.
        double lowest = 0.0;
        for (const auto& c : vehicle_->contacts()) lowest = std::max(lowest, c.pos_b.z);
        state_.q_nb = yaw;
        state_.pos_ned = {0.0, 0.0, -lowest};
    }
    specific_force_ = totalWrench(state_, environment()).force_b / vehicle_->massProperties().mass;
}

Environment Simulator::environment() const {
    Environment env;
    const AtmosphereSample a = standardAtmosphere(cfg_.home.alt - state_.pos_ned.z);
    env.pressure = a.pressure_pa;
    env.temperature = a.temperature_k;
    env.density = a.density_kgm3;
    env.wind_ned = cfg_.wind.steady_ned + gust_;
    env.ground_down = 0.0;  // flat ground at the home altitude (terrain from Cesium is an IG concern)
    return env;
}

Wrench Simulator::totalWrench(const RigidBodyState& s, const Environment& env) const {
    Wrench w = vehicle_->wrench(s, env);
    w += groundContactWrench(s, env, vehicle_->contacts());
    return w;
}

void Simulator::updateWind(double dt) {
    const Vec3& sig = cfg_.wind.sigma;
    if (sig.squaredNorm() == 0.0) return;
    // First-order Gauss-Markov approximation of the Dryden spectra, correlation time L / V.
    const double V = std::max(1.0, (state_.vel_ned - cfg_.wind.steady_ned).norm());
    const Vec3 n = gaussVec(rng_wind_);
    for (int i = 0; i < 3; ++i) {
        const auto k = static_cast<size_t>(i);
        if (sig[k] <= 0.0) continue;
        const double tau = cfg_.wind.length[k] / V;
        const double a = std::exp(-dt / tau);
        gust_[k] = a * gust_[k] + sig[k] * std::sqrt(1.0 - a * a) * n[k];
    }
}

std::optional<SensorFrame> Simulator::pollSensors() {
    const auto& sc = cfg_.sensors;
    if (t_us_ % sc.imu_period_us != 0 || last_frame_us_ == t_us_) return std::nullopt;
    last_frame_us_ = t_us_;
    return makeFrame(t_us_ % sc.mag_period_us == 0, t_us_ % sc.baro_period_us == 0,
                     t_us_ % sc.airspeed_period_us == 0, t_us_ % sc.gnss_period_us == 0);
}

void Simulator::advance() {
    const double dt = kPhysicsStepUs * 1e-6;
    vehicle_->updateActuators(dt);
    updateWind(dt);
    const Environment env = environment();
    state_ = rk4Step(state_, dt, vehicle_->massProperties(), kGravity,
                     [&](const RigidBodyState& s) { return totalWrench(s, env); });
    specific_force_ = totalWrench(state_, env).force_b / vehicle_->massProperties().mass;
    t_us_ += kPhysicsStepUs;
}

SensorFrame Simulator::sampleSensors() { return makeFrame(true, true, true, false); }

SensorFrame Simulator::makeFrame(bool mag, bool baro, bool airspeed, bool gnss) {
    const auto& sc = cfg_.sensors;
    const double k = sc.noise_scale;
    const double dt = sc.imu_period_us * 1e-6;
    SensorFrame f;
    f.time_us = t_us_;

    // IMU: white noise (density * sqrt(rate)) + bias random walk.
    const double kc = sc.correlated_errors ? k : 0.0;
    accel_bias_ += gaussVec(rng_imu_) * (sc.imu.accel_bias_rw * std::sqrt(dt) * kc);
    gyro_bias_ += gaussVec(rng_imu_) * (sc.imu.gyro_bias_rw * std::sqrt(dt) * kc);
    f.accel = specific_force_ + accel_bias_ + gaussVec(rng_imu_) * (sc.imu.accel_noise_density / std::sqrt(dt) * k);
    f.gyro = state_.omega_b + gyro_bias_ + gaussVec(rng_imu_) * (sc.imu.gyro_noise_density / std::sqrt(dt) * k);

    const Environment env = environment();
    if (mag) f.mag = state_.q_nb.rotateInverse(sc.mag.field_ned) + gaussVec(rng_mag_) * (sc.mag.noise * k) + mag_offset_;
    if (baro) {
        if (sc.correlated_errors) baro_drift_ += sc.baro.drift_pa_per_s * sc.baro_period_us * 1e-6;
        const double p = env.pressure + baro_drift_ + baro_offset_ + rng_baro_.gaussian() * sc.baro.noise_pa * k;
        f.baro_pressure_pa = p;
        f.baro_altitude_m = pressureAltitude(p);
        f.temperature_c = env.temperature - 273.15;
    }
    if (airspeed) {
        const Vec3 v_air_b = state_.q_nb.rotateInverse(state_.vel_ned - env.wind_ned);
        const double u = std::max(0.0, v_air_b.x);
        const double dp = 0.5 * env.density * u * u * sc.airspeed.scale + rng_air_.gaussian() * sc.airspeed.noise_pa * k;
        if (pitot_blocked_ && !pitot_frozen_valid_) {
            pitot_frozen_pa_ = dp;
            pitot_frozen_valid_ = true;
        }
        f.diff_pressure_pa = pitot_blocked_ ? pitot_frozen_pa_ : dp;
    }
    if (gnss) {
        const auto& g = sc.gnss;
        const double T = sc.gnss_period_us * 1e-6;
        const double a = std::exp(-T / g.gm_tau);
        const Vec3 n = gaussVec(rng_gnss_);
        const double sh = std::sqrt(1.0 - a * a) * kc;
        gnss_gm_ = {a * gnss_gm_.x + g.gm_sigma_h * sh * n.x, a * gnss_gm_.y + g.gm_sigma_h * sh * n.y,
                    a * gnss_gm_.z + g.gm_sigma_v * sh * n.z};
        const Vec3 w = gaussVec(rng_gnss_);
        const Vec3 pos = state_.pos_ned + gnss_gm_ + gnss_offset_ + Vec3{w.x * g.white_noise_h, w.y * g.white_noise_h, w.z * g.white_noise_v} * k;
        const Vec3 vel = state_.vel_ned + gaussVec(rng_gnss_) * (g.vel_noise * k);
        if (gnss_enabled_) gnss_queue_.push_back({t_us_, frames::nedToLla(pos, cfg_.home), vel, g.eph, g.epv});
    }
    // Delivery after the configured latency.
    const auto latency_us = static_cast<uint64_t>(std::llround(sc.gnss.latency * 1e6));
    if (!gnss_queue_.empty() && gnss_queue_.front().time_us + latency_us <= t_us_) {
        f.gnss = gnss_queue_.front();
        gnss_queue_.pop_front();
    }
    return f;
}

}  // namespace simcore
