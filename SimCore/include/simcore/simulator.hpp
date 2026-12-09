// The simulation host: vehicle + rigid body + environment + sensors on a single integer clock.
#pragma once

#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <string>

#include "simcore/frames.hpp"
#include "simcore/rng.hpp"
#include "simcore/vehicle.hpp"

namespace simcore {

struct ImuConfig {
    double accel_noise_density = 0.004;     // m/s^2/sqrt(Hz)   (PX4 Gazebo defaults)
    double gyro_noise_density = 0.0003394;  // rad/s/sqrt(Hz)
    double accel_bias_rw = 0.006;           // m/s^3/sqrt(Hz)
    double gyro_bias_rw = 3.8785e-5;        // rad/s^2/sqrt(Hz)
};

struct MagConfig {
    Vec3 field_ned{0.2368, 0.0041, 0.3940};  // Gauss, Toulouse area (|B| ~ 46 uT, inclination ~59 deg)
    double noise = 0.005;                    // Gauss, per sample
};

struct BaroConfig { double noise_pa = 2.0; double drift_pa_per_s = 0.0; };
struct AirspeedConfig { double noise_pa = 0.5; double scale = 1.0; };

struct GnssConfig {
    double white_noise_h = 0.1, white_noise_v = 0.2;  // m, per sample
    double gm_sigma_h = 0.5, gm_sigma_v = 1.0;        // m, Gauss-Markov steady-state sigma
    double gm_tau = 60.0;                             // s, correlation time
    double vel_noise = 0.05;                          // m/s, per sample
    double latency = 0.12;                            // s
    double eph = 0.8, epv = 1.2;                      // reported accuracies [m]
};

struct SensorConfig {
    double noise_scale = 1.0;       // scales the white noise of every sensor
    bool correlated_errors = true;  // bias random walks, GNSS Gauss-Markov error, baro drift
    // Note: never use noise_scale = 0 with PX4. Bit-identical successive samples make PX4 flag the
    // sensor as stale ("MAG #0 failed: STALE!") and refuse to arm. "Ideal" means a little white
    // noise and no correlated error (see simcore_px4_headless --ideal).
    uint32_t imu_period_us = 4000;     // 250 Hz
    uint32_t mag_period_us = 20000;    // 50 Hz
    uint32_t baro_period_us = 20000;   // 50 Hz
    uint32_t airspeed_period_us = 20000;
    uint32_t gnss_period_us = 100000;  // 10 Hz
    ImuConfig imu;
    MagConfig mag;
    BaroConfig baro;
    AirspeedConfig airspeed;
    GnssConfig gnss;
};

struct WindConfig {
    Vec3 steady_ned;           // m/s (direction the air moves TO, NED)
    Vec3 sigma{0, 0, 0};       // turbulence intensity along x, y, z [m/s]; zero disables
    Vec3 length{200, 200, 50}; // turbulence scale lengths [m]
};

struct GnssSample {
    uint64_t time_us;          // time of validity (measurement instant)
    frames::Lla lla;
    Vec3 vel_ned;
    double eph, epv;
};

// Everything the IMU tick delivers. Optional fields are present only when that sensor updated.
struct SensorFrame {
    uint64_t time_us = 0;
    Vec3 accel;   // specific force, body FRD [m/s^2]
    Vec3 gyro;    // body rates [rad/s]
    std::optional<Vec3> mag;  // Gauss, body
    std::optional<double> baro_pressure_pa;
    std::optional<double> baro_altitude_m;
    std::optional<double> temperature_c;
    std::optional<double> diff_pressure_pa;
    std::optional<GnssSample> gnss;  // delivered now (measured gnss.time_us, i.e. latency earlier)
};

struct SimulatorConfig {
    std::string vehicle_file;
    frames::Lla home{deg2rad(43.5650), deg2rad(1.4800), 150.0};
    uint64_t seed = 1;
    double initial_yaw = 0.0;          // rad
    std::optional<double> start_airspeed;  // fixed wing: start in level flight at this airspeed
    double start_altitude = 0.0;       // m above home when starting in the air
    SensorConfig sensors;
    WindConfig wind;
};

class Simulator {
public:
    static constexpr uint32_t kPhysicsStepUs = 1000;  // 1 kHz (SIM-CORE-002)

    explicit Simulator(SimulatorConfig cfg);
    ~Simulator();

    void reset(uint64_t seed);
    // Outputs marked failed (setActuatorFailed) are forced to zero: a stopped motor, a servo at neutral.
    void setActuatorOutputs(const ActuatorOutputs& u) {
        ActuatorOutputs v = u;
        for (size_t i = 0; i < v.size(); ++i)
            if (failed_outputs_ & (1u << i)) v[i] = 0.0;
        vehicle_->setActuatorOutputs(v);
    }

    // Sensor frame for the current time if an IMU tick is due and has not been produced yet.
    std::optional<SensorFrame> pollSensors();
    // Advances the physics by one step (1 ms) with the current actuator commands.
    void advance();
    // pollSensors() then advance(). The lockstep bridge calls them separately, so that it can wait
    // for the autopilot's answer between the measurement and the physics step.
    std::optional<SensorFrame> step() { auto f = pollSensors(); advance(); return f; }
    // Sensor frame at the current time, without advancing (used to start the PX4 handshake).
    SensorFrame sampleSensors();

    uint64_t timeUs() const { return t_us_; }
    const RigidBodyState& truth() const { return state_; }
    Vehicle& vehicle() { return *vehicle_; }
    const Vehicle& vehicle() const { return *vehicle_; }
    const SimulatorConfig& config() const { return cfg_; }
    Environment environment() const;
    frames::Lla truthLla() const { return frames::nedToLla(state_.pos_ned, cfg_.home); }
    // Non-gravitational specific force at the last step, body frame (what an ideal accelerometer measures).
    const Vec3& specificForce() const { return specific_force_; }

    // Fault injection (Docs/notes/fault_scenarios.md). Every fault is reversible, and none changes a
    // random stream: a run with a fault and the same run without it share all the noise up to the fault.
    void setGnssEnabled(bool on) { gnss_enabled_ = on; }
    void setGnssOffset(const Vec3& ned) { gnss_offset_ = ned; }          // position jump of the receiver [m]
    void setMagOffset(const Vec3& body_gauss) { mag_offset_ = body_gauss; }  // magnetic disturbance [G]
    void setPitotBlocked(bool on) { pitot_blocked_ = on; pitot_frozen_valid_ = false; }  // reading frozen
    void setBaroOffset(double pa) { baro_offset_ = pa; }
    void setActuatorFailed(unsigned index, bool failed) {
        if (index < 32) failed_outputs_ = failed ? (failed_outputs_ | (1u << index)) : (failed_outputs_ & ~(1u << index));
    }
    void setTurbulence(const Vec3& sigma) { cfg_.wind.sigma = sigma; }
    unsigned failedOutputs() const { return failed_outputs_; }
    bool gnssEnabled() const { return gnss_enabled_; }
    // Current GNSS Gauss-Markov position error, NED [m]. Logged so that navigation errors can be
    // traced back to the error that was injected (Tools/analyze_navigation.py).
    const Vec3& gnssCorrelatedError() const { return gnss_gm_; }
    void setWindSteady(const Vec3& w) { cfg_.wind.steady_ned = w; }

private:
    void initState();
    Wrench totalWrench(const RigidBodyState& s, const Environment& env) const;
    void updateWind(double dt);
    SensorFrame makeFrame(bool mag, bool baro, bool airspeed, bool gnss);

    SimulatorConfig cfg_;
    std::unique_ptr<Vehicle> vehicle_;
    RigidBodyState state_;
    uint64_t t_us_ = 0;
    Vec3 specific_force_;
    bool gnss_enabled_ = true;
    Vec3 gnss_offset_, mag_offset_;
    bool pitot_blocked_ = false, pitot_frozen_valid_ = false;
    double pitot_frozen_pa_ = 0.0, baro_offset_ = 0.0;
    unsigned failed_outputs_ = 0;

    // Random streams: one per sensor and one for the wind, all derived from the seed.
    Rng rng_imu_, rng_mag_, rng_baro_, rng_air_, rng_gnss_, rng_wind_;
    Vec3 accel_bias_, gyro_bias_;
    Vec3 gnss_gm_;    // correlated GNSS position error [m, NED]
    Vec3 gust_;       // turbulence state [m/s, NED]
    double baro_drift_ = 0.0;
    std::deque<GnssSample> gnss_queue_;
    uint64_t last_frame_us_ = ~0ULL;
};

}  // namespace simcore
