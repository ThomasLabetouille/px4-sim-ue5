// DIS Entity State PDU (IEEE 1278.1-2012, protocol version 7), encoder only.
//
// SimCore flies in a flat NED frame tangent to the WGS84 ellipsoid at home. That frame is embedded
// rigidly in ECEF: position = ECEF(home) + R_en(home) * p_ned, and velocity and attitude are rotated by
// the same R_en(home). This is how frames::nedToLla already places the vehicle, so the PDU and the
// GNSS fed to PX4 agree on where the vehicle is.
//
// Orientation in DIS: Euler angles psi, theta, phi of the body (x forward, y right, z down) relative to
// ECEF, applied in the order z, y, x. With C the matrix that maps ECEF vectors to body vectors,
// C = Rx(phi) * Ry(theta) * Rz(psi).
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

#include "simcore/frames.hpp"
#include "simcore/math.hpp"
#include "simcore/rigid_body.hpp"

namespace interop::dis {

constexpr std::size_t kEntityStatePduSize = 144;
constexpr uint8_t kProtocolVersion = 7;
constexpr uint8_t kPduTypeEntityState = 1;
constexpr uint8_t kFamilyEntityInformation = 1;
constexpr uint8_t kDeadReckoningFpw = 2;  // constant velocity, world coordinates

struct EntityId { uint16_t site = 1, application = 1, entity = 1; };

// SISO-REF-010 enumeration. Defaults: platform (1), air (2), other country and category (0).
struct EntityType {
    uint8_t kind = 1, domain = 2;
    uint16_t country = 0;
    uint8_t category = 0, subcategory = 0, specific = 0, extra = 0;
};

struct Euler { double psi = 0.0, theta = 0.0, phi = 0.0; };

struct EntityState {
    uint8_t exercise = 1;
    EntityId id;
    uint8_t force = 1;  // friendly
    EntityType type;
    double time_s = 0.0;        // simulation time; encoded as a relative DIS timestamp
    simcore::Vec3 pos_ecef;     // m
    simcore::Vec3 vel_ecef;     // m/s
    Euler orientation;          // rad, body relative to ECEF
    simcore::Vec3 omega_b;      // body rates, rad/s (dead-reckoning parameters)
    std::string marking;        // ASCII, at most 11 characters (truncated)
};

// Euler angles from C (ECEF -> body), and back.
Euler eulerFromMatrix(const simcore::Mat3& c_be);
simcore::Mat3 matrixFromEuler(const Euler& e);

// Truth of the simulator, placed in ECEF as described above.
EntityState fromTruth(const simcore::RigidBodyState& s, const simcore::frames::Lla& home, double time_s);

// Relative DIS timestamp: time past the hour in units of 3600 s / 2^31, shifted left by one, low bit 0.
uint32_t relativeTimestamp(double time_s);

std::array<uint8_t, kEntityStatePduSize> encode(const EntityState& s);

}  // namespace interop::dis
