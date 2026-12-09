// Fixed-wing aircraft: aerodynamic model of Beard & McLain, "Small Unmanned Aircraft" (2012), chapter 4,
// with the propeller and motor model of the book's second-edition supplement.
// Coefficients for the Aerosonde come from the BYU MAGICC lab (mavsim_public, aerosonde_parameters.py).
#pragma once

#include "simcore/vehicle.hpp"

namespace simcore {

struct AeroCoefficients {
    double S_wing, b, c, e;
    double C_L_0, C_L_alpha, C_L_q, C_L_delta_e;
    double C_D_p, C_D_q, C_D_delta_e;
    double C_m_0, C_m_alpha, C_m_q, C_m_delta_e;
    double M, alpha0;
    double C_Y_0, C_Y_beta, C_Y_p, C_Y_r, C_Y_delta_a, C_Y_delta_r;
    double C_ell_0, C_ell_beta, C_ell_p, C_ell_r, C_ell_delta_a, C_ell_delta_r;
    double C_n_0, C_n_beta, C_n_p, C_n_r, C_n_delta_a, C_n_delta_r;
};

struct PropulsionParams {
    double D_prop;          // m
    double KV;              // back-EMF constant [V s/rad]
    double KQ;              // torque constant [N m/A]
    double R_motor;         // ohm
    double i0;              // no-load current [A]
    double V_max;           // battery voltage at full throttle [V]
    double C_Q2, C_Q1, C_Q0;
    double C_T2, C_T1, C_T0;
    // Alternative model for aircraft identified from flight logs, whose motor and propeller are unknown:
    // thrust = rho (t2 throttle^2 + t1 throttle Va), no torque ("model": "thrust_map" in the JSON).
    bool thrust_map = false;
    double t2 = 0.0, t1 = 0.0;
};

// Control surface deflections [rad] and throttle [0, 1], in the book's sign convention:
// +aileron rolls right, +elevator pitches nose DOWN, +rudder yaws nose LEFT.
struct FwControls {
    double aileron = 0.0, elevator = 0.0, rudder = 0.0, throttle = 0.0;
};

// Mapping from PX4 actuator outputs to physical controls. PX4 convention: a positive servo output
// produces a positive torque about the configured axis (roll right, pitch up, yaw right).
struct FwOutputMap {
    int throttle = 0;
    int aileron_left = 1, aileron_right = 2;   // PX4 CA_SV_CS0_TRQ_R=-0.5, CS1_TRQ_R=+0.5
    int elevator = 3;                          // CA_SV_CS2_TRQ_P=+1
    int rudder = 4;                            // CA_SV_CS3_TRQ_Y=+1
    double max_deflection = 0.35;              // rad at output = 1
    double servo_tau = 0.04;                   // s
};

struct AirData {
    double Va;      // airspeed [m/s]
    double alpha;   // angle of attack [rad]
    double beta;    // sideslip [rad]
    Vec3 v_air_b;   // air-relative velocity in body frame
};

AirData computeAirData(const RigidBodyState& s, const Environment& env);

class FixedWing final : public Vehicle {
public:
    FixedWing(std::string name, const MassProperties& mp, AeroCoefficients a, PropulsionParams p, FwOutputMap map,
              std::vector<ContactPoint> contacts);

    std::string type() const override { return "fixed_wing"; }
    void setActuatorOutputs(const ActuatorOutputs& u) override;
    void updateActuators(double dt) override;
    void resetActuators() override;
    Wrench wrench(const RigidBodyState& s, const Environment& env) const override;
    std::vector<double> actuatorStates() const override;

    // Bypasses the servo dynamics: used by trim and linearisation.
    void setControls(const FwControls& c) { u_ = c; cmd_ = c; }
    const FwControls& controls() const { return u_; }

    // Aerodynamic + propulsive wrench for explicit controls (no internal state involved).
    Wrench wrenchFor(const RigidBodyState& s, const Environment& env, const FwControls& u) const;
    // Propeller thrust [N] and torque [N m] for an airspeed and a throttle.
    void propeller(double Va, double throttle, double rho, double& thrust, double& torque) const;

    const AeroCoefficients& aero() const { return a_; }

private:
    AeroCoefficients a_;
    PropulsionParams p_;
    FwOutputMap map_;
    FwControls cmd_;  // commanded
    FwControls u_;    // actual (after servo lag)
};

}  // namespace simcore
