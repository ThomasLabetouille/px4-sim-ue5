#include "simcore/frames.hpp"

#include <cmath>

namespace simcore::frames {

Vec3 llaToEcef(const Lla& lla) {
    const double sl = std::sin(lla.lat), cl = std::cos(lla.lat);
    const double N = kWgs84A / std::sqrt(1.0 - kWgs84E2 * sl * sl);
    return {(N + lla.alt) * cl * std::cos(lla.lon), (N + lla.alt) * cl * std::sin(lla.lon),
            (N * (1.0 - kWgs84E2) + lla.alt) * sl};
}

Lla ecefToLla(const Vec3& e) {
    const double p = std::sqrt(e.x * e.x + e.y * e.y);
    Lla r;
    r.lon = std::atan2(e.y, e.x);
    double lat = std::atan2(e.z, p * (1.0 - kWgs84E2));
    double h = 0.0;
    for (int i = 0; i < 8; ++i) {
        const double sl = std::sin(lat);
        const double N = kWgs84A / std::sqrt(1.0 - kWgs84E2 * sl * sl);
        h = p / std::cos(lat) - N;
        lat = std::atan2(e.z, p * (1.0 - kWgs84E2 * N / (N + h)));
    }
    r.lat = lat;
    r.alt = h;
    return r;
}

Mat3 ecefToNedRotation(const Lla& ref) {
    const double sl = std::sin(ref.lat), cl = std::cos(ref.lat);
    const double so = std::sin(ref.lon), co = std::cos(ref.lon);
    Mat3 R;
    R.m = {-sl * co, -sl * so, cl,
           -so, co, 0.0,
           -cl * co, -cl * so, -sl};
    return R;
}

Vec3 llaToNed(const Lla& lla, const Lla& ref) {
    return ecefToNedRotation(ref) * (llaToEcef(lla) - llaToEcef(ref));
}

Lla nedToLla(const Vec3& ned, const Lla& ref) {
    return ecefToLla(llaToEcef(ref) + ecefToNedRotation(ref).transpose() * ned);
}

}  // namespace simcore::frames
