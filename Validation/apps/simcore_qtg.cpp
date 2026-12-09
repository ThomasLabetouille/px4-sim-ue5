// Mini-QTG runner: evaluates a SimCore fixed-wing model at the conditions extracted from a real flight.
//
//   simcore_qtg TASKS.json RESULTS.json
//
// TASKS.json: {"vehicle": "Config/vehicles/avion_a.json", "vehicle_override": {...optional JSON merged
// into the vehicle, used by the QTG mutants...}, "trim": [...], "climb": [...], "turn": [...],
// "replay": [...]} (see Tools/qtg/run_qtg.py). Every computation is open about what it uses: no
// tuning to the reference data happens here, the model is evaluated as it is.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "simcore/fixed_wing.hpp"
#include "simcore/flight_analysis.hpp"
#include "simcore/rigid_body.hpp"
#include "simcore/vehicle.hpp"

using namespace simcore;
using json = nlohmann::json;

namespace {

constexpr double kDt = 0.001;

void mergePatch(json& target, const json& patch) {
    for (auto it = patch.begin(); it != patch.end(); ++it) {
        if (it->is_object() && target.contains(it.key()) && target[it.key()].is_object())
            mergePatch(target[it.key()], *it);
        else
            target[it.key()] = *it;
    }
}

Environment envFor(double rho, const Vec3& wind = {}) {
    Environment e;
    e.density = rho;
    e.wind_ned = wind;
    e.ground_down = 1e9;  // no ground
    return e;
}

double deg(double r) { return r * 180.0 / kPi; }

RigidBodyState step(const FixedWing& fw, const RigidBodyState& s, const Environment& env, const FwControls& u) {
    const Vec3 g{0.0, 0.0, kG0};
    return rk4Step(s, kDt, fw.massProperties(), g, [&](const RigidBodyState& x) { return fw.wrenchFor(x, env, u); });
}

// QTG-01: steady, wings-level, straight flight.
json trim(const FixedWing& fw, const json& t) {
    const double V = t.at("V"), rho = t.at("rho"), gamma = t.value("gamma", 0.0);
    const TrimResult r = trimStraight(fw, V, gamma, envFor(rho));
    const Vec3 e = r.state.q_nb.toEuler();
    return {{"id", t.at("id")}, {"converged", r.converged}, {"throttle", r.controls.throttle},
            {"pitch_deg", deg(e.y)}, {"alpha_deg", deg(r.alpha)}, {"elevator", r.controls.elevator}};
}

// QTG-02: steady climb at a given throttle (full throttle in the QTG): the flight-path angle at which
// the trim needs exactly that throttle, by bisection. Its climb rate V sin(gamma) is the specific
// excess power of the model at that airspeed.
json climb(const FixedWing& fw, const json& t) {
    const double V = t.at("V"), rho = t.at("rho"), thr = t.value("throttle", 1.0);
    double lo = -0.3, hi = 0.6;
    for (int i = 0; i < 60; ++i) {
        const double mid = 0.5 * (lo + hi);
        const TrimResult r = trimStraight(fw, V, mid, envFor(rho));
        // A trim that does not converge is treated as "too steep": the bisection moves down.
        if (!r.converged) { hi = mid; continue; }
        (r.controls.throttle < thr ? lo : hi) = mid;
    }
    const double gamma = 0.5 * (lo + hi);
    const TrimResult fin = trimStraight(fw, V, gamma, envFor(rho));
    const bool ok = fin.converged && std::abs(fin.controls.throttle - thr) < 0.01;
    return {{"id", t.at("id")}, {"converged", ok}, {"gamma_deg", deg(gamma)}, {"climb_rate", V * std::sin(gamma)}};
}

// QTG-03: steady turn at a given bank, airspeed and altitude, flown by a test autopilot on the truth
// (bank, altitude and airspeed holds, the rudder holding the sideslip measured in that turn) for 60 s;
// averages over the
// last 15 s. The autopilot only holds the condition: the turn rate and the throttle are the model's.
json turn(const FixedWing& fw, const json& t) {
    const double V = t.at("V"), rho = t.at("rho"), bank = t.at("bank_deg").get<double>() * kPi / 180.0;
    const double beta_c = t.value("beta_deg", 0.0) * kPi / 180.0;  // sideslip flown in the reference turn
    const Environment env = envFor(rho);
    const TrimResult tr = trimStraight(fw, V, 0.0, env);
    RigidBodyState s = tr.state;
    FwControls u = tr.controls;
    const double theta0 = s.q_nb.toEuler().y;
    const double h0 = -s.pos_ned.z;
    double iV = 0.0, ih = 0.0, iphi = 0.0;
    double sum_thr = 0, sum_bank = 0, sum_V = 0, sum_beta = 0;
    int n = 0;
    double prev_yaw = s.q_nb.toEuler().z, yaw_unwrapped = 0.0, yaw_at_avg = 0.0;
    const int steps = 60000;
    for (int k = 0; k < steps; ++k) {
        if (k % 10 == 0) {
            const Vec3 e = s.q_nb.toEuler();
            const AirData ad = computeAirData(s, env);
            const double climb = -s.vel_ned.z;
            const double h_err = h0 - (-s.pos_ned.z);
            ih += h_err * 0.01;
            iV += (V - ad.Va) * 0.01;
            iphi += (bank - e.x) * 0.01;
            const double theta_c = theta0 + std::clamp(0.02 * h_err + 0.005 * ih - 0.05 * climb, -0.3, 0.3);
            u.aileron = std::clamp(tr.controls.aileron + 1.2 * (bank - e.x) + 0.5 * iphi - 0.15 * s.omega_b.x, -0.35, 0.35);
            u.elevator = std::clamp(tr.controls.elevator - 1.5 * (theta_c - e.y) + 0.3 * s.omega_b.y, -0.35, 0.35);
            // book convention: +rudder yaws the nose left, which reduces a negative sideslip
            u.rudder = std::clamp(tr.controls.rudder - 2.0 * (ad.beta - beta_c), -0.35, 0.35);
            u.throttle = std::clamp(tr.controls.throttle + 0.15 * (V - ad.Va) + 0.05 * iV, 0.0, 1.0);
        }
        s = step(fw, s, env, u);
        const double yaw = s.q_nb.toEuler().z;
        double dy = yaw - prev_yaw;
        if (dy > kPi) dy -= 2 * kPi;
        if (dy < -kPi) dy += 2 * kPi;
        yaw_unwrapped += dy;
        prev_yaw = yaw;
        if (k == steps - 15000) yaw_at_avg = yaw_unwrapped;
        if (k >= steps - 15000) {
            const AirData ad = computeAirData(s, env);
            sum_thr += u.throttle;
            sum_bank += s.q_nb.toEuler().x;
            sum_V += ad.Va;
            sum_beta += ad.beta;
            ++n;
        }
    }
    const double sum_r = (yaw_unwrapped - yaw_at_avg) / 15.0;
    return {{"id", t.at("id")}, {"turn_rate_deg_s", deg(sum_r)}, {"throttle", sum_thr / n},
            {"bank_deg", deg(sum_bank / n)}, {"V", sum_V / n}, {"beta_deg", deg(sum_beta / n)},
            {"altitude_change", -s.pos_ned.z - h0}};
}

// QTG-04: open-loop replay from a recorded state with the recorded commands (book convention, rad and
// throttle), held between samples. Returns the body rates and the bank angle at the command rate.
json replay(const FixedWing& fw, const json& t) {
    const double rho = t.at("rho");
    const auto w = t.at("wind").get<std::vector<double>>();
    const Environment env = envFor(rho, {w[0], w[1], w[2]});
    RigidBodyState s;
    const auto v = t.at("vel_ned").get<std::vector<double>>();
    const auto q = t.at("q_nb").get<std::vector<double>>();
    const auto om = t.at("omega_b").get<std::vector<double>>();
    s.pos_ned = {0.0, 0.0, -100.0};
    s.vel_ned = {v[0], v[1], v[2]};
    s.q_nb = Quat(q[0], q[1], q[2], q[3]).normalized();
    s.omega_b = {om[0], om[1], om[2]};
    const double dt_cmd = t.at("dt");
    const auto& cmds = t.at("controls");
    const int per = static_cast<int>(std::lround(dt_cmd / kDt));
    std::vector<double> p, qq, r, roll;
    for (const auto& c : cmds) {
        const FwControls u{c[0].get<double>(), c[1].get<double>(), c[2].get<double>(), c[3].get<double>()};
        p.push_back(s.omega_b.x);
        qq.push_back(s.omega_b.y);
        r.push_back(s.omega_b.z);
        roll.push_back(s.q_nb.toEuler().x);
        for (int k = 0; k < per; ++k) s = step(fw, s, env, u);
    }
    return {{"id", t.at("id")}, {"p", p}, {"q", qq}, {"r", r}, {"roll", roll}};
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 3) {
        std::cerr << "usage: simcore_qtg TASKS.json RESULTS.json\n";
        return 2;
    }
    std::ifstream f(argv[1]);
    const json tasks = json::parse(f);
    std::ifstream vf(tasks.at("vehicle").get<std::string>());
    json veh = json::parse(vf);
    if (tasks.contains("vehicle_override")) mergePatch(veh, tasks.at("vehicle_override"));
    auto vehicle = loadVehicleFromJson(veh.dump());
    const auto* fw = dynamic_cast<const FixedWing*>(vehicle.get());
    if (!fw) {
        std::cerr << "simcore_qtg: fixed-wing vehicle expected\n";
        return 2;
    }
    json out;
    for (const char* kind : {"trim", "climb", "turn", "replay"}) {
        out[kind] = json::array();
        if (!tasks.contains(kind)) continue;
        for (const auto& t : tasks.at(kind)) {
            const std::string k = kind;
            out[kind].push_back(k == "trim" ? trim(*fw, t) : k == "climb" ? climb(*fw, t) : k == "turn" ? turn(*fw, t) : replay(*fw, t));
        }
    }
    std::ofstream o(argv[2]);
    o << out.dump(1) << "\n";
    return 0;
}
