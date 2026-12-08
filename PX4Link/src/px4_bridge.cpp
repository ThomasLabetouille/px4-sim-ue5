#include "px4link/px4_bridge.hpp"

#include <cmath>

#include <common/mavlink.h>

namespace px4link {

namespace {
constexpr uint8_t kSysId = 1, kCompId = 51;  // MAV_COMP_ID_SIM range is not used by PX4 itself
// HIL_SENSOR.fields_updated bits, from SimulatorMavlink.hpp (PX4 v1.17.0)
constexpr uint32_t kAccel = 0b111, kGyro = 0b111000, kMag = 0b111000000, kBaro = 0b1101000000000, kDiffPress = 0b10000000000;
}  // namespace

void Px4Bridge::send(const void* m) {
    const auto* msg = static_cast<const mavlink_message_t*>(m);
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    const uint16_t len = mavlink_msg_to_send_buffer(buf, msg);
    if (!server_.sendAll(buf, len)) server_.closeClient();
}

void Px4Bridge::sendSensors(const simcore::SensorFrame& f) {
    const uint64_t t = f.time_us + kTimeOffsetUs;
    mavlink_hil_sensor_t s{};
    s.time_usec = t;
    s.xacc = static_cast<float>(f.accel.x); s.yacc = static_cast<float>(f.accel.y); s.zacc = static_cast<float>(f.accel.z);
    s.xgyro = static_cast<float>(f.gyro.x); s.ygyro = static_cast<float>(f.gyro.y); s.zgyro = static_cast<float>(f.gyro.z);
    s.fields_updated = kAccel | kGyro;
    if (f.mag) {
        s.xmag = static_cast<float>(f.mag->x); s.ymag = static_cast<float>(f.mag->y); s.zmag = static_cast<float>(f.mag->z);
        s.fields_updated |= kMag;
    }
    if (f.baro_pressure_pa) {
        s.abs_pressure = static_cast<float>(*f.baro_pressure_pa * 0.01);  // Pa -> hPa
        s.pressure_alt = static_cast<float>(*f.baro_altitude_m);
        s.temperature = static_cast<float>(*f.temperature_c);
        s.fields_updated |= kBaro;
    }
    if (f.diff_pressure_pa) {
        s.diff_pressure = static_cast<float>(*f.diff_pressure_pa * 0.01);  // Pa -> hPa
        s.fields_updated |= kDiffPress;
    }
    s.id = 0;
    mavlink_message_t msg;
    mavlink_msg_hil_sensor_encode(kSysId, kCompId, &msg, &s);
    send(&msg);
    ++stats_.sensors_sent;

    if (f.gnss) {
        const auto& g = *f.gnss;
        mavlink_hil_gps_t h{};
        h.time_usec = g.time_us + kTimeOffsetUs;
        h.fix_type = 3;
        h.lat = static_cast<int32_t>(std::llround(simcore::rad2deg(g.lla.lat) * 1e7));
        h.lon = static_cast<int32_t>(std::llround(simcore::rad2deg(g.lla.lon) * 1e7));
        h.alt = static_cast<int32_t>(std::llround(g.lla.alt * 1000.0));
        h.eph = static_cast<uint16_t>(std::lround(g.eph * 100.0));
        h.epv = static_cast<uint16_t>(std::lround(g.epv * 100.0));
        const double gs = std::hypot(g.vel_ned.x, g.vel_ned.y);
        h.vel = static_cast<uint16_t>(std::lround(gs * 100.0));
        h.vn = static_cast<int16_t>(std::lround(g.vel_ned.x * 100.0));
        h.ve = static_cast<int16_t>(std::lround(g.vel_ned.y * 100.0));
        h.vd = static_cast<int16_t>(std::lround(g.vel_ned.z * 100.0));
        double cog = simcore::rad2deg(std::atan2(g.vel_ned.y, g.vel_ned.x));
        if (cog < 0) cog += 360.0;
        h.cog = gs > 0.5 ? static_cast<uint16_t>(std::lround(cog * 100.0)) % 36000 : 65535;
        h.satellites_visible = 12;
        h.id = 0;
        mavlink_msg_hil_gps_encode(kSysId, kCompId, &msg, &h);
        send(&msg);
        ++stats_.gps_sent;
    }

    // Ground truth at 50 Hz: PX4 logs it as vehicle_*_groundtruth, handy to score its estimator.
    if (f.time_us - last_state_us_ >= 20000 || last_state_us_ == 0) {
        last_state_us_ = f.time_us;
        const auto& st = sim_.truth();
        const auto lla = sim_.truthLla();
        mavlink_hil_state_quaternion_t q{};
        q.time_usec = t;
        q.attitude_quaternion[0] = static_cast<float>(st.q_nb.w);
        q.attitude_quaternion[1] = static_cast<float>(st.q_nb.x);
        q.attitude_quaternion[2] = static_cast<float>(st.q_nb.y);
        q.attitude_quaternion[3] = static_cast<float>(st.q_nb.z);
        q.rollspeed = static_cast<float>(st.omega_b.x);
        q.pitchspeed = static_cast<float>(st.omega_b.y);
        q.yawspeed = static_cast<float>(st.omega_b.z);
        q.lat = static_cast<int32_t>(std::llround(simcore::rad2deg(lla.lat) * 1e7));
        q.lon = static_cast<int32_t>(std::llround(simcore::rad2deg(lla.lon) * 1e7));
        q.alt = static_cast<int32_t>(std::llround(lla.alt * 1000.0));
        q.vx = static_cast<int16_t>(std::lround(st.vel_ned.x * 100.0));
        q.vy = static_cast<int16_t>(std::lround(st.vel_ned.y * 100.0));
        q.vz = static_cast<int16_t>(std::lround(st.vel_ned.z * 100.0));
        const double va = (st.vel_ned - sim_.environment().wind_ned).norm();
        q.ind_airspeed = static_cast<uint16_t>(std::lround(va * 100.0));
        q.true_airspeed = q.ind_airspeed;
        const simcore::Vec3 a = st.q_nb.rotate(sim_.specificForce()) + simcore::Vec3{0, 0, simcore::kG0};
        q.xacc = static_cast<int16_t>(std::lround(a.x / simcore::kG0 * 1000.0));
        q.yacc = static_cast<int16_t>(std::lround(a.y / simcore::kG0 * 1000.0));
        q.zacc = static_cast<int16_t>(std::lround(a.z / simcore::kG0 * 1000.0));
        mavlink_msg_hil_state_quaternion_encode(kSysId, kCompId, &msg, &q);
        send(&msg);
    }
}

bool Px4Bridge::pump(int timeout_ms) {
    uint8_t buf[2048];
    bool got = false;
    int wait = timeout_ms;
    while (true) {
        const int n = server_.receive(buf, sizeof(buf), wait);
        if (n < 0) { server_.closeClient(); return got; }
        if (n == 0) return got;
        for (int i = 0; i < n; ++i) {
            mavlink_message_t msg;
            mavlink_status_t status;
            if (mavlink_parse_char(MAVLINK_COMM_0, buf[i], &msg, &status) &&
                msg.msgid == MAVLINK_MSG_ID_HIL_ACTUATOR_CONTROLS) {
                mavlink_hil_actuator_controls_t c;
                mavlink_msg_hil_actuator_controls_decode(&msg, &c);
                for (size_t k = 0; k < outputs_.size(); ++k) outputs_[k] = static_cast<double>(c.controls[k]);
                armed_ = (c.mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
                ++stats_.actuators_received;
                got = true;
            }
        }
        if (got) wait = 0;  // drain what is already there, then return
    }
}

bool Px4Bridge::waitActuators(int timeout_ms) {
    if (!lockstepEngaged()) return pump(0);
    const bool ok = pump(timeout_ms);
    if (!ok && server_.connected()) ++stats_.lockstep_timeouts;
    return ok;
}

}  // namespace px4link
