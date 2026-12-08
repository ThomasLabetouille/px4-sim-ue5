// Vehicle models: everything that produces forces besides gravity and the ground.
#pragma once

#include <array>
#include <memory>
#include <string>
#include <vector>

#include "simcore/environment.hpp"
#include "simcore/ground_contact.hpp"
#include "simcore/rigid_body.hpp"

namespace simcore {

constexpr int kNumActuatorOutputs = 16;
// Raw PX4 outputs as received in HIL_ACTUATOR_CONTROLS: motors in [0, 1], servos in [-1, 1].
using ActuatorOutputs = std::array<double, kNumActuatorOutputs>;

class Vehicle {
public:
    virtual ~Vehicle() = default;

    virtual std::string type() const = 0;
    const std::string& name() const { return name_; }
    const MassProperties& massProperties() const { return mass_; }
    const std::vector<ContactPoint>& contacts() const { return contacts_; }

    // Latest command from the autopilot (zero-order hold until the next one).
    virtual void setActuatorOutputs(const ActuatorOutputs& u) = 0;
    // Advances actuator dynamics (motor spin-up, servo lag) by dt. Called once per physics step,
    // before the RK4 step: actuator states are held constant within the step.
    virtual void updateActuators(double dt) = 0;
    virtual void resetActuators() = 0;
    // Propulsion and aerodynamic wrench (body frame, about the CG). Must be a pure function of its inputs.
    virtual Wrench wrench(const RigidBodyState& s, const Environment& env) const = 0;
    // Actuator states for display and logging (rotor speeds in rad/s, deflections in rad, throttle).
    virtual std::vector<double> actuatorStates() const = 0;

protected:
    std::string name_;
    MassProperties mass_;
    std::vector<ContactPoint> contacts_;
};

// Creates a vehicle from a JSON description (see Config/vehicles/*.json).
std::unique_ptr<Vehicle> loadVehicleFromFile(const std::string& path);
std::unique_ptr<Vehicle> loadVehicleFromJson(const std::string& json_text);

}  // namespace simcore
