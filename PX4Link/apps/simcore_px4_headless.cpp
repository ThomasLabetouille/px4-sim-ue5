// simcore_px4_headless: the simulation host, without rendering.
//
//   SimCore physics + sensors  <-- lockstep MAVLink (TCP 4560) -->  PX4 SITL
//            |                                                          |
//            +-- UDP state stream (5600) --> Unreal IG     PX4 EKF2 <---+ (UDP 14540, for display)
//            +<-- UDP instructor commands (5601)
//
// Example:  simcore_px4_headless --vehicle Config/vehicles/iris.json --speed 1 --log logs/run.csv
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <common/mavlink.h>

#include "interop/dis.hpp"
#include "px4link/ig_protocol.hpp"
#include "px4link/net.hpp"
#include "px4link/px4_bridge.hpp"
#include "simcore/fixed_wing.hpp"
#include "simcore/simulator.hpp"
#if PX4SIM_WITH_NAVEST
#include "navest/nav_runner.hpp"
#endif

using namespace simcore;
using namespace px4link;

namespace {

std::atomic<bool> g_stop{false};
double sec(uint64_t us) { return static_cast<double>(us) * 1e-6; }
void onSignal(int) { g_stop = true; }

struct Options {
    std::string vehicle = "Config/vehicles/iris.json";
    uint64_t seed = 1;
    double speed = 1.0;      // real-time factor; 0 = as fast as possible
    double duration = 0.0;   // s of simulated time; 0 = until Ctrl-C or PX4 disconnects
    double noise = 1.0;
    bool ideal = false;
    bool nav = true;  // run the onboard estimator next to EKF2
    std::string log;
    uint16_t port = 4560;
    std::string ig_host = "127.0.0.1";
    uint16_t ig_port = ig::kDefaultStatePort;
    uint16_t cmd_port = ig::kDefaultCommandPort;
    uint16_t px4_telemetry_port = 14540;
    double yaw_deg = 0.0;
    std::vector<std::pair<double, std::string>> events;  // time -> "gnss_off" | "gnss_on"
    Vec3 wind;
    Vec3 turbulence;
    double home_lat = 43.5650, home_lon = 1.4800, home_alt = 150.0;
    std::string dis_host;  // empty: no DIS output (SRS section 9)
    uint16_t dis_port = 3000;
};

Vec3 parseVec(const std::string& s) {
    Vec3 v;
    std::stringstream ss(s);
    char c;
    ss >> v.x >> c >> v.y >> c >> v.z;
    return v;
}

Options parse(int argc, char** argv) {
    Options o;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= argc) { std::cerr << "missing value for " << a << "\n"; std::exit(2); }
            return argv[++i];
        };
        if (a == "--vehicle") o.vehicle = next();
        else if (a == "--seed") o.seed = std::stoull(next());
        else if (a == "--speed") o.speed = std::stod(next());
        else if (a == "--duration") o.duration = std::stod(next());
        else if (a == "--noise") o.noise = std::stod(next());
        else if (a == "--ideal") o.ideal = true;  // 10 % white noise, no correlated errors
        else if (a == "--no-nav") o.nav = false;
        else if (a == "--log") o.log = next();
        else if (a == "--port") o.port = static_cast<uint16_t>(std::stoi(next()));
        else if (a == "--ig") o.ig_host = next();
        else if (a == "--ig-port") o.ig_port = static_cast<uint16_t>(std::stoi(next()));
        else if (a == "--yaw") o.yaw_deg = std::stod(next());
        else if (a == "--wind") o.wind = parseVec(next());
        else if (a == "--turbulence") o.turbulence = parseVec(next());
        else if (a == "--home") { const Vec3 h = parseVec(next()); o.home_lat = h.x; o.home_lon = h.y; o.home_alt = h.z; }
        else if (a == "--dis") {
            const std::string v = next();
            const auto colon = v.rfind(':');
            o.dis_host = v.substr(0, colon);
            if (colon != std::string::npos) o.dis_port = static_cast<uint16_t>(std::stoi(v.substr(colon + 1)));
        }
        else if (a == "--gnss-off-at") o.events.emplace_back(std::stod(next()), "gnss_off");
        else if (a == "--gnss-on-at") o.events.emplace_back(std::stod(next()), "gnss_on");
        else if (a == "--help") {
            std::cout << "simcore_px4_headless --vehicle FILE [--seed N] [--speed X] [--duration S] [--noise K | --ideal]\n"
                         "  [--log FILE.csv] [--port 4560] [--ig HOST] [--ig-port 5600] [--yaw DEG]\n"
                         "  [--wind N,E,D] [--turbulence SX,SY,SZ] [--home LAT,LON,ALT]\n"
                         "  [--gnss-off-at T] [--gnss-on-at T] [--no-nav] [--dis HOST:PORT]\n";
            std::exit(0);
        } else { std::cerr << "unknown option " << a << "\n"; std::exit(2); }
    }
    return o;
}

// PX4's own estimate, read from its offboard MAVLink stream (display and scoring only).
struct Ekf2Listener {
    UdpReceiver rx;
    bool valid = false;
    Vec3 pos;
    Quat q;
    void poll() {
        uint8_t buf[2048];
        int n;
        while ((n = rx.receive(buf, sizeof(buf))) > 0) {
            for (int i = 0; i < n; ++i) {
                mavlink_message_t msg;
                mavlink_status_t st;
                if (!mavlink_parse_char(MAVLINK_COMM_1, buf[i], &msg, &st)) continue;
                if (msg.msgid == MAVLINK_MSG_ID_LOCAL_POSITION_NED) {
                    mavlink_local_position_ned_t l;
                    mavlink_msg_local_position_ned_decode(&msg, &l);
                    pos = {l.x, l.y, l.z};
                    valid = true;
                } else if (msg.msgid == MAVLINK_MSG_ID_ATTITUDE_QUATERNION) {
                    mavlink_attitude_quaternion_t a;
                    mavlink_msg_attitude_quaternion_decode(&msg, &a);
                    q = {a.q1, a.q2, a.q3, a.q4};
                }
            }
        }
    }
};

}  // namespace

int main(int argc, char** argv) {
    const Options opt = parse(argc, argv);
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    SimulatorConfig cfg;
    cfg.vehicle_file = opt.vehicle;
    cfg.seed = opt.seed;
    cfg.initial_yaw = deg2rad(opt.yaw_deg);
    cfg.sensors.noise_scale = opt.ideal ? 0.1 : opt.noise;
    cfg.sensors.correlated_errors = !opt.ideal;
    cfg.wind.steady_ned = opt.wind;
    cfg.wind.sigma = opt.turbulence;
    cfg.home = {deg2rad(opt.home_lat), deg2rad(opt.home_lon), opt.home_alt};
    Simulator sim(cfg);
    const bool fixed_wing = dynamic_cast<FixedWing*>(&sim.vehicle()) != nullptr;
#if PX4SIM_WITH_NAVEST
    // The drone-nav-estimation filter, fed with exactly the frames PX4 receives (SIM-NAV-005).
    navest::NavRunner nav(navest::configFor(cfg.sensors, cfg.sensors.mag, fixed_wing, true));
    double nav_cpu_s = 0.0;
#endif

    Px4Bridge bridge(sim);
    if (!bridge.listen(opt.port)) { std::cerr << "cannot listen on TCP " << opt.port << "\n"; return 1; }
    UdpSender ig;
    ig.open(opt.ig_host, opt.ig_port);
    UdpReceiver cmd;
    cmd.bind(opt.cmd_port);
    // DIS Entity State PDUs of the truth, every 50 ms of simulated time (SIM-DIS-002).
    UdpSender dis;
    const bool dis_on = !opt.dis_host.empty() && dis.open(opt.dis_host, opt.dis_port);
    if (!opt.dis_host.empty() && !dis_on) std::cerr << "[host] cannot open DIS output " << opt.dis_host << "\n";
    Ekf2Listener ekf2;
    ekf2.rx.bind(opt.px4_telemetry_port);

    std::cout << "[host] " << sim.vehicle().name() << " (" << sim.vehicle().type() << "), seed " << opt.seed
              << ", waiting for PX4 on TCP " << opt.port << std::endl;
    while (!g_stop && !bridge.waitForPx4(500)) {}
    if (g_stop) return 0;
    std::cout << "[host] PX4 connected" << std::endl;

    std::ofstream log;
    if (!opt.log.empty()) {
        log.open(opt.log);
        log << "t,pn,pe,pd,vn,ve,vd,roll,pitch,yaw,p,q,r,armed,u0,u1,u2,u3,u4,u5,u6,u7,ekf_pn,ekf_pe,ekf_pd,ekf_valid,gnss,gnss_err_n,gnss_err_e,gnss_err_d,nav_valid,nav_t,nav_pn,nav_pe,nav_pd,nav_sn,nav_se,nav_sd,nav_bn,nav_be,nav_bd,va\n";
        log.precision(9);
        // Run metadata next to the log, for the analysis scripts: they must know the true home and the
        // sensor mode to tell estimation errors from control errors.
        std::string meta_path = opt.log;
        const auto dot = meta_path.rfind(".csv");
        meta_path = (dot == std::string::npos ? meta_path : meta_path.substr(0, dot)) + "_meta.json";
        std::ofstream meta(meta_path);
        meta.precision(12);
        meta << "{\"vehicle\": \"" << sim.vehicle().name() << "\", \"seed\": " << opt.seed
             << ", \"noise_scale\": " << cfg.sensors.noise_scale
             << ", \"correlated_errors\": " << (cfg.sensors.correlated_errors ? "true" : "false")
             << ", \"home_lat_deg\": " << opt.home_lat << ", \"home_lon_deg\": " << opt.home_lon
             << ", \"home_alt_m\": " << opt.home_alt << ", \"speed\": " << opt.speed
             << ", \"gnss_latency_ms\": " << cfg.sensors.gnss.latency * 1e3
             << ", \"px4_time_offset_us\": " << px4link::Px4Bridge::kTimeOffsetUs << "}\n";
    }

    auto events = opt.events;
    bool frozen = false;
    const auto wall0 = std::chrono::steady_clock::now();
    uint64_t sim_offset_us = 0;  // time spent frozen does not count for pacing
    uint64_t last_ig_us = 0, last_log_us = 0;
    constexpr uint64_t kDisPeriodUs = 50000;
    uint64_t next_dis_us = kDisPeriodUs;  // on the 50 ms grid from the first PDU (t = 0 is never seen here)

    auto sendIg = [&](bool frozen_now) {
            ekf2.poll();
            const auto& s = sim.truth();
            ig::StatePacket p;
            p.vehicle_type = fixed_wing ? 1 : 0;
            p.time_us = sim.timeUs();
            for (int k = 0; k < 3; ++k) {
                p.pos_ned[k] = s.pos_ned[static_cast<size_t>(k)];
                p.vel_ned[k] = s.vel_ned[static_cast<size_t>(k)];
                p.omega_b[k] = s.omega_b[static_cast<size_t>(k)];
                p.ekf2_pos_ned[k] = ekf2.pos[static_cast<size_t>(k)];
            }
            p.q_nb[0] = s.q_nb.w; p.q_nb[1] = s.q_nb.x; p.q_nb[2] = s.q_nb.y; p.q_nb[3] = s.q_nb.z;
            p.ekf2_q[0] = ekf2.q.w; p.ekf2_q[1] = ekf2.q.x; p.ekf2_q[2] = ekf2.q.y; p.ekf2_q[3] = ekf2.q.z;
            p.home_lat_deg = opt.home_lat; p.home_lon_deg = opt.home_lon; p.home_alt_m = opt.home_alt;
            p.airspeed = (s.vel_ned - sim.environment().wind_ned).norm();
            const auto act = sim.vehicle().actuatorStates();
            for (size_t k = 0; k < act.size() && k < 8; ++k) p.actuators[k] = static_cast<float>(act[k]);
            p.flags = (bridge.armed() ? ig::kArmed : 0u) | ig::kPx4Connected | (ekf2.valid ? ig::kEkf2Valid : 0u) |
                      (frozen_now ? ig::kFrozen : 0u) | (sim.gnssEnabled() ? ig::kGnssEnabled : 0u);
            ig.send(&p, sizeof(p));
    };

    while (!g_stop && bridge.connected()) {
        // Instructor commands (IG -> host)
        uint8_t cbuf[256];
        while (int n = cmd.receive(cbuf, sizeof(cbuf))) {
            if (n != static_cast<int>(sizeof(ig::CommandPacket))) continue;
            ig::CommandPacket c;
            std::memcpy(&c, cbuf, sizeof(c));
            if (c.magic != ig::kCommandMagic) continue;
            switch (static_cast<ig::Command>(c.command)) {
                case ig::Command::Freeze: frozen = true; break;
                case ig::Command::Unfreeze: frozen = false; break;
                case ig::Command::GnssOff: sim.setGnssEnabled(false); break;
                case ig::Command::GnssOn: sim.setGnssEnabled(true); break;
                case ig::Command::SetWind: sim.setWindSteady({c.args[0], c.args[1], c.args[2]}); break;
                case ig::Command::GnssJump: sim.setGnssOffset({c.args[0], c.args[1], c.args[2]}); break;
                case ig::Command::ActuatorFail:
                    sim.setActuatorFailed(static_cast<unsigned>(c.args[0]), c.args[1] != 0.0);
                    sim.setActuatorOutputs(bridge.outputs());
                    break;
                case ig::Command::PitotBlock: sim.setPitotBlocked(c.args[0] != 0.0); break;
                case ig::Command::MagOffset: sim.setMagOffset({c.args[0], c.args[1], c.args[2]}); break;
                case ig::Command::Turbulence: sim.setTurbulence({c.args[0], c.args[1], c.args[2]}); break;
                case ig::Command::BaroOffset: sim.setBaroOffset(c.args[0]); break;
            }
            std::cout << "[host] instructor command " << c.command << " at t=" << sec(sim.timeUs()) << " s" << std::endl;
        }
        if (frozen) {
            // PX4 is in lockstep: it waits too. Keep the IG alive and tell it we are frozen.
            sendIg(true);
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            continue;
        }

        for (auto it = events.begin(); it != events.end();) {
            if (sec(sim.timeUs()) >= it->first) {
                sim.setGnssEnabled(it->second == "gnss_on");
                std::cout << "[host] " << it->second << " at t=" << sec(sim.timeUs()) << " s" << std::endl;
                it = events.erase(it);
            } else {
                ++it;
            }
        }

        if (auto f = sim.pollSensors()) {
            bridge.sendSensors(*f);
#if PX4SIM_WITH_NAVEST
            if (opt.nav) {
                const auto c0 = std::chrono::steady_clock::now();
                nav.push(*f);
                nav_cpu_s += std::chrono::duration<double>(std::chrono::steady_clock::now() - c0).count();
            }
#endif
            bridge.waitActuators(1000);
            sim.setActuatorOutputs(bridge.outputs());
        }
        sim.advance();
        const uint64_t t = sim.timeUs();

        if (dis_on && t >= next_dis_us) {
            next_dis_us = t - t % kDisPeriodUs + kDisPeriodUs;
            auto e = interop::dis::fromTruth(sim.truth(), cfg.home, sec(t));
            e.marking = fixed_wing ? "PX4SIM-FW" : "PX4SIM-QUAD";
            const auto pdu = interop::dis::encode(e);
            dis.send(pdu.data(), pdu.size());
        }

        if (t - last_ig_us >= 16000) {  // ~60 Hz
            last_ig_us = t;
            sendIg(false);
        }

        if (log.is_open() && t - last_log_us >= 20000) {  // 50 Hz
            last_log_us = t;
            const auto& s = sim.truth();
            const Vec3 e = s.q_nb.toEuler();
            const auto& u = bridge.outputs();
            log << sec(t) << ',' << s.pos_ned.x << ',' << s.pos_ned.y << ',' << s.pos_ned.z << ',' << s.vel_ned.x << ','
                << s.vel_ned.y << ',' << s.vel_ned.z << ',' << e.x << ',' << e.y << ',' << e.z << ',' << s.omega_b.x << ','
                << s.omega_b.y << ',' << s.omega_b.z << ',' << (bridge.armed() ? 1 : 0);
            for (int k = 0; k < 8; ++k) log << ',' << u[static_cast<size_t>(k)];
            log << ',' << ekf2.pos.x << ',' << ekf2.pos.y << ',' << ekf2.pos.z << ',' << (ekf2.valid ? 1 : 0) << ','
                << (sim.gnssEnabled() ? 1 : 0);
            const Vec3& ge = sim.gnssCorrelatedError();
            log << ',' << ge.x << ',' << ge.y << ',' << ge.z;
#if PX4SIM_WITH_NAVEST
            const auto o = opt.nav ? nav.output() : navest::NavOutput{};
            if (o.valid) {
                // Logged in the true NED frame of the run, for scoring only: the filter works in its own
                // frame, anchored on its first GNSS fix.
                const Vec3 pn = frames::llaToNed(frames::nedToLla(o.pos_ned, o.origin), cfg.home);
                log << ",1," << sec(o.time_us) << ',' << pn.x << ',' << pn.y << ',' << pn.z << ',' << o.pos_sigma.x << ',' << o.pos_sigma.y << ','
                    << o.pos_sigma.z << ',' << o.gnss_bias.x << ',' << o.gnss_bias.y << ',' << o.gnss_bias.z;
            } else {
                log << ",0,0,0,0,0,0,0,0,0,0,0";
            }
#else
            log << ",0,0,0,0,0,0,0,0,0,0,0";
#endif
            log << ',' << (s.vel_ned - sim.environment().wind_ned).norm() << '\n';  // true airspeed, scenario criteria
        }

        if (opt.duration > 0.0 && sec(t) >= opt.duration) break;
        if (opt.speed > 0.0 && t % 4000 == 0) {
            const auto target = wall0 + std::chrono::microseconds(static_cast<long long>(static_cast<double>(t - sim_offset_us) / opt.speed));
            std::this_thread::sleep_until(target);
        }
    }

#if PX4SIM_WITH_NAVEST
    if (opt.nav) {
        const auto& ns = nav.stats();
        std::cout << "[host] onboard estimator: " << ns.imu << " IMU, " << ns.gnss << " GNSS, " << ns.baro << " baro, "
                  << ns.mag << " mag, " << ns.airspeed << " airspeed, " << ns.dropped << " dropped, "
                  << (ns.imu ? nav_cpu_s / static_cast<double>(ns.imu) * 1e6 : 0.0) << " us per IMU sample" << std::endl;
    }
#endif
    const auto& st = bridge.stats();
    std::cout << "[host] stopped at t=" << sec(sim.timeUs()) << " s; sensors " << st.sensors_sent << ", gps "
              << st.gps_sent << ", actuators " << st.actuators_received << ", lockstep timeouts " << st.lockstep_timeouts
              << std::endl;
    return 0;
}
