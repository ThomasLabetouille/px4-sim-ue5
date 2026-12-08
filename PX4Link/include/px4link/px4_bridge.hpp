// PX4 SITL bridge over the Simulator MAVLink API (TCP 4560), in lockstep.
//
// Lockstep contract (checked against PX4 v1.17.0, SimulatorMavlink.cpp):
//   * PX4 connects to us; we send HIL_SENSOR, PX4 sets its clock to HIL_SENSOR.time_usec (imu id 0).
//   * PX4 runs its control loop on that sample and answers with HIL_ACTUATOR_CONTROLS.
//   * We advance the physics by one IMU period with those commands, then send the next sample.
#pragma once

#include <cstdint>
#include <string>

#include "px4link/net.hpp"
#include "simcore/simulator.hpp"

namespace px4link {

struct BridgeStats {
    uint64_t sensors_sent = 0;
    uint64_t gps_sent = 0;
    uint64_t actuators_received = 0;
    uint64_t lockstep_timeouts = 0;
};

class Px4Bridge {
public:
    // PX4 clock = simulation clock + this offset, so that the first sample is not at t = 0
    // (a zero timestamp means "never" in PX4).
    static constexpr uint64_t kTimeOffsetUs = 1000000;

    explicit Px4Bridge(simcore::Simulator& sim) : sim_(sim) {}

    bool listen(uint16_t port = 4560) { return server_.listen(port); }
    bool waitForPx4(int timeout_ms) { return server_.accept(timeout_ms); }
    bool connected() const { return server_.connected(); }

    void sendSensors(const simcore::SensorFrame& f);
    // Lockstep wait. Before the first HIL_ACTUATOR_CONTROLS the bridge does not block (PX4 is booting).
    bool waitActuators(int timeout_ms);

    const simcore::ActuatorOutputs& outputs() const { return outputs_; }
    bool armed() const { return armed_; }
    bool lockstepEngaged() const { return stats_.actuators_received > 0; }
    const BridgeStats& stats() const { return stats_; }

private:
    void send(const void* msg);
    bool pump(int timeout_ms);  // reads and parses; true if an actuator message arrived

    simcore::Simulator& sim_;
    TcpServer server_;
    simcore::ActuatorOutputs outputs_{};
    bool armed_ = false;
    BridgeStats stats_;
    uint64_t last_state_us_ = 0;
};

}  // namespace px4link
