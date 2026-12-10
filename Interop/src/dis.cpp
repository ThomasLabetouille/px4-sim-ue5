#include "interop/dis.hpp"

#include <bit>
#include <cmath>

namespace interop::dis {

using simcore::Mat3;
using simcore::Vec3;

Euler eulerFromMatrix(const Mat3& c) {
    // C = Rx(phi) Ry(theta) Rz(psi): first row (cos t cos p, cos t sin p, -sin t),
    // third column (-sin t, sin f cos t, cos f cos t).
    Euler e;
    e.theta = -std::asin(std::fmax(-1.0, std::fmin(1.0, c(0, 2))));
    e.psi = std::atan2(c(0, 1), c(0, 0));
    e.phi = std::atan2(c(1, 2), c(2, 2));
    return e;
}

Mat3 matrixFromEuler(const Euler& e) {
    const double cp = std::cos(e.psi), sp = std::sin(e.psi);
    const double ct = std::cos(e.theta), st = std::sin(e.theta);
    const double cf = std::cos(e.phi), sf = std::sin(e.phi);
    Mat3 c;
    c.m = {ct * cp, ct * sp, -st,
           sf * st * cp - cf * sp, sf * st * sp + cf * cp, sf * ct,
           cf * st * cp + sf * sp, cf * st * sp - sf * cp, cf * ct};
    return c;
}

EntityState fromTruth(const simcore::RigidBodyState& s, const simcore::frames::Lla& home, double time_s) {
    const Mat3 r_ne = simcore::frames::ecefToNedRotation(home);  // ECEF -> NED at home
    const Mat3 r_en = r_ne.transpose();
    EntityState e;
    e.time_s = time_s;
    e.pos_ecef = simcore::frames::llaToEcef(home) + r_en * s.pos_ned;
    e.vel_ecef = r_en * s.vel_ned;
    // body -> NED is q_nb; ECEF -> body is (R_nb)^T * R_ne.
    e.orientation = eulerFromMatrix(s.q_nb.toMatrix().transpose() * r_ne);
    e.omega_b = s.omega_b;
    return e;
}

uint32_t relativeTimestamp(double time_s) {
    double past_hour = std::fmod(time_s, 3600.0);
    if (past_hour < 0.0) past_hour += 3600.0;
    const double units = past_hour * (2147483648.0 / 3600.0);  // 2^31 units per hour
    auto u = static_cast<uint64_t>(std::llround(units));
    if (u >= (1ull << 31)) u = (1ull << 31) - 1;
    return static_cast<uint32_t>(u << 1);  // low bit 0: relative timestamp
}

namespace {

class Writer {
public:
    explicit Writer(std::array<uint8_t, kEntityStatePduSize>& b) : b_(b) {}
    void u8(uint8_t v) { b_[i_++] = v; }
    void u16(uint16_t v) { u8(static_cast<uint8_t>(v >> 8)); u8(static_cast<uint8_t>(v)); }
    void u32(uint32_t v) { u16(static_cast<uint16_t>(v >> 16)); u16(static_cast<uint16_t>(v)); }
    void u64(uint64_t v) { u32(static_cast<uint32_t>(v >> 32)); u32(static_cast<uint32_t>(v)); }
    void f32(double v) { u32(std::bit_cast<uint32_t>(static_cast<float>(v))); }
    void f64(double v) { u64(std::bit_cast<uint64_t>(v)); }
    void zeros(std::size_t n) { for (std::size_t k = 0; k < n; ++k) u8(0); }
    std::size_t size() const { return i_; }

private:
    std::array<uint8_t, kEntityStatePduSize>& b_;
    std::size_t i_ = 0;
};

void writeType(Writer& w, const EntityType& t) {
    w.u8(t.kind); w.u8(t.domain); w.u16(t.country);
    w.u8(t.category); w.u8(t.subcategory); w.u8(t.specific); w.u8(t.extra);
}

}  // namespace

std::array<uint8_t, kEntityStatePduSize> encode(const EntityState& s) {
    std::array<uint8_t, kEntityStatePduSize> b{};
    Writer w(b);
    // PDU header (12)
    w.u8(kProtocolVersion); w.u8(s.exercise); w.u8(kPduTypeEntityState); w.u8(kFamilyEntityInformation);
    w.u32(relativeTimestamp(s.time_s));
    w.u16(static_cast<uint16_t>(kEntityStatePduSize));
    w.u8(0); w.u8(0);  // PDU status, padding
    // Entity ID (6), force, number of variable parameters (2)
    w.u16(s.id.site); w.u16(s.id.application); w.u16(s.id.entity);
    w.u8(s.force); w.u8(0);
    // Entity type and alternative entity type (8 + 8)
    writeType(w, s.type);
    writeType(w, s.type);
    // Linear velocity (12), location (24), orientation (12)
    w.f32(s.vel_ecef.x); w.f32(s.vel_ecef.y); w.f32(s.vel_ecef.z);
    w.f64(s.pos_ecef.x); w.f64(s.pos_ecef.y); w.f64(s.pos_ecef.z);
    w.f32(s.orientation.psi); w.f32(s.orientation.theta); w.f32(s.orientation.phi);
    // Appearance (4)
    w.u32(0);
    // Dead reckoning parameters (40): algorithm, 15 octets of other parameters, linear acceleration,
    // angular velocity (body axes)
    w.u8(kDeadReckoningFpw); w.zeros(15);
    w.f32(0.0); w.f32(0.0); w.f32(0.0);
    w.f32(s.omega_b.x); w.f32(s.omega_b.y); w.f32(s.omega_b.z);
    // Marking (12): character set 1 (ASCII), 11 characters padded with zeros
    w.u8(1);
    for (std::size_t k = 0; k < 11; ++k) w.u8(k < s.marking.size() ? static_cast<uint8_t>(s.marking[k]) : 0);
    // Capabilities (4)
    w.u32(0);
    return b;
}

}  // namespace interop::dis
