// Quadrotor (or any multirotor): rotors with first-order spin dynamics, thrust and drag torque
// proportional to the square of the rotor speed, linear body drag.
#pragma once

#include "simcore/vehicle.hpp"

namespace simcore {

struct RotorParams {
    Vec3 pos_b;          // rotor hub, body frame [m]
    int direction = 1;   // +1: counter-clockwise seen from above (reaction torque yaws the body right)
    int output = 0;      // index in the PX4 actuator outputs
};

struct MultirotorParams {
    std::vector<RotorParams> rotors;
    double motor_constant = 5.84e-6;   // thrust = k * w^2 [N/(rad/s)^2]
    double moment_constant = 0.06;     // drag torque = moment_constant * thrust [m]
    double max_rot_velocity = 1100.0;  // rad/s at output = 1
    double tau_up = 0.0125;            // s
    double tau_down = 0.025;           // s
    Vec3 linear_drag{0.1, 0.1, 0.15};  // body-frame drag on air-relative velocity [N/(m/s)]
};

class Multirotor final : public Vehicle {
public:
    Multirotor(std::string name, const MassProperties& mp, MultirotorParams p, std::vector<ContactPoint> contacts);

    std::string type() const override { return "multirotor"; }
    void setActuatorOutputs(const ActuatorOutputs& u) override;
    void updateActuators(double dt) override;
    void resetActuators() override;
    Wrench wrench(const RigidBodyState& s, const Environment& env) const override;
    std::vector<double> actuatorStates() const override { return omega_; }

    const MultirotorParams& params() const { return p_; }
    // Directly set rotor speeds (tests and hover checks).
    void setRotorSpeeds(const std::vector<double>& w) { omega_ = w; }
    // Rotor speed that makes the total thrust equal to the weight.
    double hoverRotorSpeed() const;

private:
    MultirotorParams p_;
    std::vector<double> cmd_;    // commanded rotor speed [rad/s]
    std::vector<double> omega_;  // actual rotor speed [rad/s]
};

}  // namespace simcore
