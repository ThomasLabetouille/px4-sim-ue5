#include <doctest/doctest.h>

#include "test_util.hpp"

#include <string>

#include "simcore/fixed_wing.hpp"
#include "simcore/flight_analysis.hpp"
#include "simcore/quadrotor.hpp"

using namespace simcore;

namespace {
const std::string kConfig = PX4SIM_CONFIG_DIR;
const Vec3 kGravity{0, 0, kG0};
}  // namespace

TEST_CASE("SIM-CORE-005 quadrotor at hover rotor speed holds position within 1 mm for 60 s") {
    auto v = loadVehicleFromFile(kConfig + "/vehicles/iris.json");
    auto* quad = dynamic_cast<Multirotor*>(v.get());
    REQUIRE(quad != nullptr);
    const double wh = quad->hoverRotorSpeed();
    MESSAGE("hover rotor speed " << wh << " rad/s, i.e. output " << wh / quad->params().max_rot_velocity);
    quad->setRotorSpeeds(std::vector<double>(4, wh));
    Environment env;
    env.ground_down = 1000.0;  // far below: no contact
    RigidBodyState s;
    s.pos_ned = {0, 0, -10};
    const RigidBodyState s0 = s;
    const WrenchFunction w = [&](const RigidBodyState& x) { return quad->wrench(x, env); };
    for (int i = 0; i < 60000; ++i) s = rk4Step(s, 0.001, quad->massProperties(), kGravity, w);
    MESSAGE("drift after 60 s: " << (s.pos_ned - s0.pos_ned).norm() << " m");
    CHECK((s.pos_ned - s0.pos_ned).norm() < 1e-3);
}

TEST_CASE("SIM-CORE-006 a positive yaw torque turns the quadrotor to the right") {
    auto v = loadVehicleFromFile(kConfig + "/vehicles/iris.json");
    auto* quad = dynamic_cast<Multirotor*>(v.get());
    const double wh = quad->hoverRotorSpeed();
    // Rotors 0 and 1 spin counter-clockwise (direction +1): speeding them up yaws the body right.
    quad->setRotorSpeeds({wh * 1.05, wh * 1.05, wh * 0.95, wh * 0.95});
    Environment env;
    env.ground_down = 1000.0;
    RigidBodyState s;
    s.pos_ned = {0, 0, -10};
    const Wrench w0 = quad->wrench(s, env);
    CHECK(w0.moment_b.z > 0.0);
    // The iris is not symmetric (arms 0.22 m front, 0.20 m rear), so this differential command also
    // creates a roll moment: -sum(y_i * T_i) = -0.02 * (1.05^2 - 0.95^2) * T_hover.
    const double Th = quad->params().motor_constant * wh * wh;
    CHECK(relClose(w0.moment_b.x, -0.02 * (1.05 * 1.05 - 0.95 * 0.95) * Th, 1e-9));
    CHECK(std::abs(w0.moment_b.y) < 1e-12);
    const WrenchFunction w = [&](const RigidBodyState& x) { return quad->wrench(x, env); };
    for (int i = 0; i < 1000; ++i) s = rk4Step(s, 0.001, quad->massProperties(), kGravity, w);
    CHECK(s.q_nb.toEuler().z > 0.05);       // heading increased (north towards east)
}

TEST_CASE("quadrotor at rest on the ground: contact carries the weight, no drift") {
    auto v = loadVehicleFromFile(kConfig + "/vehicles/iris.json");
    Environment env;
    RigidBodyState s;
    s.pos_ned = {0, 0, -0.10};  // legs just touching
    const WrenchFunction w = [&](const RigidBodyState& x) {
        Wrench r = v->wrench(x, env);
        r += groundContactWrench(x, env, v->contacts());
        return r;
    };
    for (int i = 0; i < 5000; ++i) s = rk4Step(s, 0.001, v->massProperties(), kGravity, w);
    CHECK(s.vel_ned.norm() < 1e-4);
    CHECK(std::abs(s.pos_ned.x) < 1e-6);
    CHECK(s.pos_ned.z > -0.10);  // slightly compressed
    CHECK(s.pos_ned.z < -0.09);
    const Wrench c = groundContactWrench(s, env, v->contacts());
    CHECK(relClose(-c.force_b.z, 1.5 * kG0, 1e-3));
}

TEST_CASE("fixed wing: PX4 outputs map to the book's sign convention") {
    auto v = loadVehicleFromFile(kConfig + "/vehicles/aerosonde.json");
    auto* fw = dynamic_cast<FixedWing*>(v.get());
    REQUIRE(fw != nullptr);
    Environment env;
    RigidBodyState s;
    s.vel_ned = {25.0, 0, 0};
    auto momentFor = [&](int out, double val) {
        ActuatorOutputs u{};
        u[static_cast<size_t>(out)] = val;
        fw->resetActuators();
        fw->setActuatorOutputs(u);
        for (int i = 0; i < 2000; ++i) fw->updateActuators(0.001);  // let the servos settle
        return fw->wrench(s, env).moment_b;
    };
    const Vec3 m0 = momentFor(0, 0.0);
    // PX4: positive output on a surface whose torque is +1 about an axis gives a positive moment.
    CHECK(momentFor(2, 0.5).x - m0.x > 0.0);   // right aileron up-command -> roll right
    CHECK(momentFor(1, 0.5).x - m0.x < 0.0);   // left aileron (TRQ_R = -0.5)
    CHECK(momentFor(3, 0.5).y - m0.y > 0.0);   // elevator -> pitch up
    CHECK(momentFor(4, 0.5).z - m0.z > 0.0);   // rudder -> yaw right
    ActuatorOutputs u{};
    u[0] = 1.0;
    fw->setActuatorOutputs(u);
    for (int i = 0; i < 2000; ++i) fw->updateActuators(0.001);
    double T = 0, Q = 0;
    fw->propeller(0.0, 1.0, 1.2682, T, Q);
    MESSAGE("static thrust at full throttle: " << T << " N (weight " << 11.0 * kG0 << " N)");
    CHECK(T > 20.0);
    CHECK(T < 2.0 * 11.0 * kG0);
}

TEST_CASE("fixed wing: thrust map of an identified aircraft (avion_a.json)") {
    auto v = loadVehicleFromFile(kConfig + "/vehicles/avion_a.json");
    auto* fw = dynamic_cast<FixedWing*>(v.get());
    REQUIRE(fw != nullptr);
    double T = 0, Q = 0;
    fw->propeller(16.0, 0.0, 1.2, T, Q);
    CHECK(T == 0.0);
    fw->propeller(16.0, 0.6, 1.1, T, Q);
    // thrust = rho (t2 dt^2 + t1 dt Va), read back from the file through the loader
    const double t2 = 4.613, t1 = 0.0;  // values of the identification report, to 4 digits
    CHECK(relClose(T, 1.1 * (t2 * 0.36 + t1 * 0.6 * 16.0), 1e-3));
    CHECK(Q == 0.0);
    // The identified aircraft trims at its logged cruise (16 m/s, ~0.55 throttle) with physical controls.
    Environment env;
    env.density = 1.106;
    const TrimResult tr = trimStraight(*fw, 16.0, 0.0, env);
    CHECK(tr.converged);
    CHECK(tr.controls.throttle > 0.4);
    CHECK(tr.controls.throttle < 0.7);
}
