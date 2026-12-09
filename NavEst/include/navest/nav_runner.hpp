// Runs the error-state EKF of drone-nav-estimation (navcpp::Eskf) on the sensor frames of SimCore,
// next to PX4's EKF2, as a flight computer would: fed only with what the sensors deliver, never with
// the truth.
//
// GNSS fixes arrive 120 ms after the instant they describe. Fusing them on arrival would make the
// estimate lag the vehicle (the defect of FA-SIM-004, on PX4's side). The runner therefore keeps the
// filter on a delayed horizon: IMU samples and measurements are buffered, and the filter processes
// them in the order of their time of validity, `delay` behind the newest IMU sample. The current
// estimate is obtained on demand by propagating a copy of the filter through the buffered IMU samples
// (output predictor, same scheme as EKF2).
//
// No heap allocation after construction: fixed-capacity ring buffers, fixed-size matrices
// (SIM-NAV-002, NavEst/tests/test_navest_alloc.cpp).
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "navcpp/eskf.hpp"
#include "simcore/frames.hpp"
#include "simcore/simulator.hpp"

namespace navest {

template <typename T, std::size_t Cap>
class Ring {
public:
    bool push(const T& v) {
        if (n_ == Cap) return false;
        buf_[(head_ + n_) % Cap] = v;
        ++n_;
        return true;
    }
    const T& front() const { return buf_[head_]; }
    const T& at(std::size_t i) const { return buf_[(head_ + i) % Cap]; }
    void pop() { head_ = (head_ + 1) % Cap; --n_; }
    std::size_t size() const { return n_; }
    bool empty() const { return n_ == 0; }
    void clear() { head_ = n_ = 0; }

private:
    std::array<T, Cap> buf_{};
    std::size_t head_ = 0, n_ = 0;
};

struct RunnerConfig {
    navcpp::Config eskf;
    double delay_s = 0.124;       // fusion horizon behind the newest IMU sample; >= GNSS latency
    double align_time_s = 2.0;    // stationary levelling before the first estimate
    bool fixed_wing = false;      // fuse airspeed and the zero-sideslip pseudo-measurement
};

// The SimCore sensor models with the filter tuned to them (densities, GNSS error model).
RunnerConfig configFor(const simcore::SensorConfig& sensors, const simcore::MagConfig& mag, bool fixed_wing,
                       bool model_gnss_bias);

struct NavOutput {
    bool valid = false;
    uint64_t time_us = 0;
    simcore::Vec3 pos_ned;     // relative to origin [m]
    simcore::Vec3 vel_ned;     // [m/s]
    navcpp::Quat q_nb{1, 0, 0, 0};
    simcore::Vec3 pos_sigma;   // standard deviation of the position error, per axis [m]
    simcore::Vec3 gnss_bias;   // estimated GNSS position bias [m]
    simcore::frames::Lla origin;  // first GNSS fix used: the filter's local frame
};

struct RunnerStats {
    uint64_t imu = 0, gnss = 0, baro = 0, mag = 0, airspeed = 0, dropped = 0;
};

class NavRunner {
public:
    explicit NavRunner(const RunnerConfig& cfg);

    // Every SensorFrame, in time order.
    void push(const simcore::SensorFrame& f);
    // Estimate at the time of the newest IMU sample.
    NavOutput output() const;
    const RunnerStats& stats() const { return stats_; }
    bool initialised() const { return initialised_; }

private:
    struct Imu { uint64_t t; navcpp::Vec3 dth, dv; double dt; };
    struct Gnss { uint64_t t; simcore::frames::Lla lla; navcpp::Vec3 vel; };
    struct Scalar { uint64_t t; double value; };
    struct Mag { uint64_t t; navcpp::Vec3 m; };

    void tryInitialise();
    void process(uint64_t horizon);
    void fuseUpTo(uint64_t t);
    navcpp::Vec3 gnssNed(const simcore::frames::Lla& lla) const;

    RunnerConfig cfg_;
    navcpp::Eskf core_;
    Ring<Imu, 512> imu_;
    Ring<Gnss, 32> gnss_;
    Ring<Scalar, 128> baro_;
    Ring<Mag, 128> mag_;
    Ring<Scalar, 128> air_;
    RunnerStats stats_;

    bool initialised_ = false;
    bool wind_on_ = false;
    uint64_t last_imu_us_ = 0;
    bool have_imu_ = false;
    uint64_t t_core_ = 0;
    simcore::frames::Lla origin_;
    // levelling
    navcpp::Vec3 f_sum_ = navcpp::Vec3::Zero();
    int f_count_ = 0;
    navcpp::Vec3 last_mag_ = navcpp::Vec3::Zero();
    bool have_mag_ = false;
    double last_baro_ = 0.0;
    bool have_baro_ = false;
    bool have_gnss_ = false;
    Gnss last_gnss_{};
};

}  // namespace navest
