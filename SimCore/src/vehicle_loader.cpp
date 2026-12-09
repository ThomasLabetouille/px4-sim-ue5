#include <fstream>
#include <sstream>
#include <stdexcept>

#include <nlohmann/json.hpp>

#include "simcore/fixed_wing.hpp"
#include "simcore/quadrotor.hpp"

namespace simcore {

namespace {

using nlohmann::json;

Vec3 vec3(const json& j) { return {j.at(0).get<double>(), j.at(1).get<double>(), j.at(2).get<double>()}; }

MassProperties massProps(const json& j) {
    const double m = j.at("mass").get<double>();
    const json& J = j.at("inertia");
    Mat3 I = Mat3::diag(J.at("Jx").get<double>(), J.at("Jy").get<double>(), J.at("Jz").get<double>());
    const double Jxz = J.value("Jxz", 0.0);
    I(0, 2) = -Jxz;  // product of inertia convention: J = [Jx 0 -Jxz; 0 Jy 0; -Jxz 0 Jz]
    I(2, 0) = -Jxz;
    return MassProperties::make(m, I);
}

std::vector<ContactPoint> contacts(const json& j) {
    std::vector<ContactPoint> out;
    for (const auto& c : j.value("contacts", json::array())) {
        out.push_back({vec3(c.at("pos")), c.at("stiffness").get<double>(), c.at("damping").get<double>(),
                       c.value("mu_long", 0.5), c.value("mu_lat", 0.5)});
    }
    return out;
}

std::unique_ptr<Vehicle> loadMultirotor(const json& j) {
    MultirotorParams p;
    const json& m = j.at("motors");
    p.motor_constant = m.at("motor_constant").get<double>();
    p.moment_constant = m.at("moment_constant").get<double>();
    p.max_rot_velocity = m.at("max_rot_velocity").get<double>();
    p.tau_up = m.at("tau_up").get<double>();
    p.tau_down = m.at("tau_down").get<double>();
    for (const auto& r : j.at("rotors")) p.rotors.push_back({vec3(r.at("pos")), r.at("direction").get<int>(), r.at("output").get<int>()});
    if (j.contains("linear_drag")) p.linear_drag = vec3(j.at("linear_drag"));
    return std::make_unique<Multirotor>(j.at("name").get<std::string>(), massProps(j), p, contacts(j));
}

std::unique_ptr<Vehicle> loadFixedWing(const json& j) {
    const json& a = j.at("aero");
    auto g = [&](const char* k) { return a.at(k).get<double>(); };
    AeroCoefficients c{g("S_wing"), g("b"), g("c"), g("e"),
                       g("C_L_0"), g("C_L_alpha"), g("C_L_q"), g("C_L_delta_e"),
                       g("C_D_p"), g("C_D_q"), g("C_D_delta_e"),
                       g("C_m_0"), g("C_m_alpha"), g("C_m_q"), g("C_m_delta_e"),
                       g("M"), g("alpha0"),
                       g("C_Y_0"), g("C_Y_beta"), g("C_Y_p"), g("C_Y_r"), g("C_Y_delta_a"), g("C_Y_delta_r"),
                       g("C_ell_0"), g("C_ell_beta"), g("C_ell_p"), g("C_ell_r"), g("C_ell_delta_a"), g("C_ell_delta_r"),
                       g("C_n_0"), g("C_n_beta"), g("C_n_p"), g("C_n_r"), g("C_n_delta_a"), g("C_n_delta_r")};
    const json& pr = j.at("propulsion");
    auto h = [&](const char* k) { return pr.at(k).get<double>(); };
    PropulsionParams p{};
    if (pr.value("model", std::string("motor_propeller")) == "thrust_map") {
        p.thrust_map = true;
        p.t2 = h("t2");
        p.t1 = pr.value("t1", 0.0);
    } else {
        p.D_prop = h("D_prop"); p.KV = h("KV"); p.KQ = h("KQ"); p.R_motor = h("R_motor"); p.i0 = h("i0");
        p.V_max = h("V_max"); p.C_Q2 = h("C_Q2"); p.C_Q1 = h("C_Q1"); p.C_Q0 = h("C_Q0");
        p.C_T2 = h("C_T2"); p.C_T1 = h("C_T1"); p.C_T0 = h("C_T0");
    }
    FwOutputMap map;
    if (j.contains("outputs")) {
        const json& o = j.at("outputs");
        map.throttle = o.value("throttle", map.throttle);
        map.aileron_left = o.value("aileron_left", map.aileron_left);
        map.aileron_right = o.value("aileron_right", map.aileron_right);
        map.elevator = o.value("elevator", map.elevator);
        map.rudder = o.value("rudder", map.rudder);
        map.max_deflection = o.value("max_deflection", map.max_deflection);
        map.servo_tau = o.value("servo_tau", map.servo_tau);
    }
    return std::make_unique<FixedWing>(j.at("name").get<std::string>(), massProps(j), c, p, map, contacts(j));
}

std::unique_ptr<Vehicle> fromJson(const json& j) {
    const std::string type = j.at("type").get<std::string>();
    if (type == "multirotor") return loadMultirotor(j);
    if (type == "fixed_wing") return loadFixedWing(j);
    throw std::runtime_error("unknown vehicle type: " + type);
}

}  // namespace

std::unique_ptr<Vehicle> loadVehicleFromJson(const std::string& text) { return fromJson(json::parse(text)); }

std::unique_ptr<Vehicle> loadVehicleFromFile(const std::string& path) {
    std::ifstream f(path);
    if (!f) throw std::runtime_error("cannot open vehicle file: " + path);
    std::stringstream ss;
    ss << f.rdbuf();
    return loadVehicleFromJson(ss.str());
}

}  // namespace simcore
