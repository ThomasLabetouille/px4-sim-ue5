// Frame conventions, in one place (ADR-0003).
//
//   NED      local navigation frame of PX4: x North, y East, z Down, metres, right-handed.
//   FRD      PX4 body frame: x Forward, y Right, z Down, right-handed.
//   Unreal   world/actor frame: X forward/North, Y right/East, Z Up, centimetres, LEFT-handed.
//   ECEF     WGS84 Earth-centred Earth-fixed, metres.
//   LLA      WGS84 geodetic latitude/longitude [rad], height above ellipsoid [m].
//
// NED -> Unreal is (n, e, d) -> (100 n, 100 e, -100 d). This mirror flips handedness, which is exactly
// the difference between the two conventions, so rotations keep the same Euler angles:
// yaw (north to east) and pitch (nose up) map directly; roll keeps its sign (right wing down).
#pragma once

#include "simcore/math.hpp"

namespace simcore::frames {

struct UnrealVector { double x, y, z; };          // centimetres
struct UnrealRotator { double pitch, yaw, roll; }; // degrees, FRotator order

inline UnrealVector nedToUnreal(const Vec3& ned_m) { return {100.0 * ned_m.x, 100.0 * ned_m.y, -100.0 * ned_m.z}; }
inline Vec3 unrealToNed(const UnrealVector& ue_cm) { return {0.01 * ue_cm.x, 0.01 * ue_cm.y, -0.01 * ue_cm.z}; }

inline UnrealRotator attitudeToUnreal(const Quat& q_nb) {
    const Vec3 e = q_nb.toEuler();  // roll, pitch, yaw
    return {rad2deg(e.y), rad2deg(e.z), rad2deg(e.x)};
}

// ---- WGS84 ----
struct Lla { double lat = 0.0, lon = 0.0, alt = 0.0; };

constexpr double kWgs84A = 6378137.0;
constexpr double kWgs84F = 1.0 / 298.257223563;
constexpr double kWgs84E2 = kWgs84F * (2.0 - kWgs84F);

Vec3 llaToEcef(const Lla& lla);
Lla ecefToLla(const Vec3& ecef);  // iterative, converges to < 1e-9 m in a few iterations

// Rotation from ECEF to the local NED frame at a reference point.
Mat3 ecefToNedRotation(const Lla& ref);

// Exact conversions between a local NED offset (from a reference point) and geodetic coordinates.
Vec3 llaToNed(const Lla& lla, const Lla& ref);
Lla nedToLla(const Vec3& ned, const Lla& ref);

}  // namespace simcore::frames
