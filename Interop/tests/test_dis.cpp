// SIM-DIS-001: Entity State PDU, read back octet by octet (big-endian), independently of the encoder.
#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest/doctest.h>

#include <bit>
#include <cmath>
#include <cstring>

#include "interop/dis.hpp"
#include "simcore/frames.hpp"
#include "simcore/math.hpp"
#include "simcore/rng.hpp"

using namespace interop::dis;
using simcore::Quat;
using simcore::Vec3;
namespace frames = simcore::frames;

namespace {

constexpr double kPi = 3.14159265358979323846;
double deg(double d) { return d * kPi / 180.0; }

struct Reader {
    const uint8_t* p;
    uint8_t u8(std::size_t o) const { return p[o]; }
    uint16_t u16(std::size_t o) const { return static_cast<uint16_t>((p[o] << 8) | p[o + 1]); }
    uint32_t u32(std::size_t o) const { return (uint32_t{u16(o)} << 16) | u16(o + 2); }
    uint64_t u64(std::size_t o) const { return (uint64_t{u32(o)} << 32) | u32(o + 4); }
    double f32(std::size_t o) const { return static_cast<double>(std::bit_cast<float>(u32(o))); }
    double f64(std::size_t o) const { return std::bit_cast<double>(u64(o)); }
    // Offsets from IEEE 1278.1-2012, 7.2.2: velocity at 36, location at 48, orientation at 72.
    Vec3 vel() const { return {f32(36), f32(40), f32(44)}; }
    Vec3 pos() const { return {f64(48), f64(56), f64(64)}; }
    Euler euler() const { return {f32(72), f32(76), f32(80)}; }
};

double uni(simcore::Rng& r, double a, double b) { return a + (b - a) * r.uniform(); }

double wrap(double a) { return std::remainder(a, 2.0 * kPi); }

// Largest angle between the body axes given by the decoded angles and the body axes of the truth,
// both expressed in ECEF.
double axisError(const Euler& e, const simcore::RigidBodyState& s, const frames::Lla& home) {
    const simcore::Mat3 c = matrixFromEuler(e);  // rows: body axes in ECEF
    const simcore::Mat3 r_en = frames::ecefToNedRotation(home).transpose();
    double worst = 0.0;
    const Vec3 units[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    for (int k = 0; k < 3; ++k) {
        const Vec3 truth = r_en * s.q_nb.rotate(units[k]);
        const Vec3 got{c(k, 0), c(k, 1), c(k, 2)};
        const double ang = std::atan2(truth.cross(got).norm(), truth.dot(got));
        worst = std::fmax(worst, ang);
    }
    return worst;
}

}  // namespace

TEST_CASE("SIM-DIS-001 header, identifiers, marking, length") {
    EntityState s;
    s.exercise = 3;
    s.id = {11, 22, 33};
    s.type.country = 71;
    s.marking = "PX4SIM-QUADROTOR";  // longer than 11 characters: truncated
    const auto b = encode(s);
    const Reader r{b.data()};
    CHECK(b.size() == 144);
    CHECK(r.u8(0) == 7);   // protocol version
    CHECK(r.u8(1) == 3);   // exercise
    CHECK(r.u8(2) == 1);   // entity state
    CHECK(r.u8(3) == 1);   // entity information family
    CHECK(r.u16(8) == 144);
    CHECK(r.u16(12) == 11);
    CHECK(r.u16(14) == 22);
    CHECK(r.u16(16) == 33);
    CHECK(r.u8(18) == 1);   // force
    CHECK(r.u8(20) == 1);   // kind: platform
    CHECK(r.u8(21) == 2);   // domain: air
    CHECK(r.u16(22) == 71);
    CHECK(r.u8(88) == 2);   // dead reckoning: constant velocity, world coordinates
    CHECK(r.u8(128) == 1);  // marking character set: ASCII
    CHECK(std::memcmp(b.data() + 129, "PX4SIM-QUAD", 11) == 0);
}

TEST_CASE("SIM-DIS-001 relative timestamp") {
    CHECK(relativeTimestamp(0.0) == 0u);
    CHECK(relativeTimestamp(1800.0) == (1u << 31));          // half an hour: 2^30 units, shifted
    CHECK(relativeTimestamp(3600.0 + 1800.0) == (1u << 31));  // wraps every hour
    const double unit = 3600.0 / 2147483648.0;               // 1.676 us
    const double t = 123.456789;
    const double back = static_cast<double>(relativeTimestamp(t) >> 1) * unit;
    CHECK(std::fabs(back - t) <= 0.5 * unit + 1e-12);
    CHECK((relativeTimestamp(t) & 1u) == 0u);
}

TEST_CASE("SIM-DIS-001 hand cases: equator heading east, 45 deg N heading north") {
    {
        const frames::Lla home{0.0, 0.0, 0.0};
        simcore::RigidBodyState s;
        s.q_nb = Quat::fromEuler(0.0, 0.0, deg(90.0));
        s.vel_ned = {0.0, 10.0, 0.0};
        const auto b = encode(fromTruth(s, home, 0.0));
        const Reader r{b.data()};
        const Euler e = r.euler();
        CHECK(std::fabs(wrap(e.psi - deg(90.0))) < 1e-6);
        CHECK(std::fabs(wrap(e.theta)) < 1e-6);
        CHECK(std::fabs(wrap(e.phi + deg(90.0))) < 1e-6);
        // East at (0, 0) is ECEF +Y; the location is (a, 0, 0).
        CHECK((r.vel() - Vec3{0.0, 10.0, 0.0}).norm() < 1e-6);
        CHECK((r.pos() - Vec3{frames::kWgs84A, 0.0, 0.0}).norm() < 1e-6);
    }
    {
        const frames::Lla home{deg(45.0), 0.0, 0.0};
        simcore::RigidBodyState s;  // level, heading north
        const Euler e = Reader{encode(fromTruth(s, home, 0.0)).data()}.euler();
        CHECK(std::fabs(wrap(e.psi - kPi)) < 1e-6);
        CHECK(std::fabs(wrap(e.theta + deg(45.0))) < 1e-6);
        CHECK(std::fabs(wrap(e.phi - kPi)) < 1e-6);
    }
}

TEST_CASE("SIM-DIS-001 random states: position, velocity and body axes from the octets") {
    simcore::Rng rng(20261210);
    double worst_pos = 0.0, worst_vel = 0.0, worst_axis = 0.0;
    for (int k = 0; k < 2000; ++k) {
        const frames::Lla home{deg(uni(rng, -80.0, 80.0)), deg(uni(rng, -180.0, 180.0)), uni(rng, -50.0, 3000.0)};
        simcore::RigidBodyState s;
        s.pos_ned = {uni(rng, -2000.0, 2000.0), uni(rng, -2000.0, 2000.0), uni(rng, -500.0, 10.0)};
        s.vel_ned = {uni(rng, -30.0, 30.0), uni(rng, -30.0, 30.0), uni(rng, -10.0, 10.0)};
        s.q_nb = Quat::fromEuler(uni(rng, -kPi, kPi), uni(rng, -1.5, 1.5), uni(rng, -kPi, kPi));
        const auto b = encode(fromTruth(s, home, 0.0));
        const Reader r{b.data()};
        // Position against the path the GNSS model takes (NED -> LLA -> ECEF).
        const Vec3 pos_ref = frames::llaToEcef(frames::nedToLla(s.pos_ned, home));
        const Vec3 vel_ref = frames::ecefToNedRotation(home).transpose() * s.vel_ned;
        worst_pos = std::fmax(worst_pos, (r.pos() - pos_ref).norm());
        worst_vel = std::fmax(worst_vel, (r.vel() - vel_ref).norm());
        worst_axis = std::fmax(worst_axis, axisError(r.euler(), s, home));
    }
    MESSAGE("worst position error " << worst_pos << " m, velocity " << worst_vel << " m/s, axes " << worst_axis << " rad");
    CHECK(worst_pos < 1e-3);
    CHECK(worst_vel < 1e-3);
    CHECK(worst_axis < 1e-6);
}
