#include <doctest/doctest.h>

#include "test_util.hpp"

#include "simcore/atmosphere.hpp"
#include "simcore/frames.hpp"
#include "simcore/linalg.hpp"
#include "simcore/math.hpp"
#include "simcore/rng.hpp"

using namespace simcore;

TEST_CASE("quaternion: Euler round trip and rotation matches matrix") {
    for (double r : {-2.5, -0.3, 0.0, 0.7, 3.0})
        for (double p : {-1.2, 0.0, 0.4, 1.3})
            for (double y : {-3.0, 0.0, 1.0, 2.9}) {
                const Quat q = Quat::fromEuler(r, p, y);
                const Vec3 e = q.toEuler();
                CHECK(absClose(e.x, r, 1e-12));
                CHECK(absClose(e.y, p, 1e-12));
                CHECK(absClose(e.z, y, 1e-12));
                const Vec3 v{0.3, -1.2, 2.0};
                const Vec3 a = q.rotate(v), b = q.toMatrix() * v;
                CHECK((a - b).norm() < 1e-12);
                CHECK((q.rotateInverse(a) - v).norm() < 1e-12);
            }
}

TEST_CASE("quaternion: yaw +90 deg turns body x (forward) to East in NED") {
    const Vec3 fwd = Quat::fromEuler(0, 0, kPi / 2).rotate({1, 0, 0});
    CHECK(std::abs(fwd.x) < 1e-12);
    CHECK(relClose(fwd.y, 1.0, 1e-9));
    // Pitch +30 deg puts the nose up, i.e. a negative Down component.
    CHECK(Quat::fromEuler(0, deg2rad(30), 0).rotate({1, 0, 0}).z < 0.0);
    // Roll +30 deg puts the right wing down, i.e. body y gets a positive Down component.
    CHECK(Quat::fromEuler(deg2rad(30), 0, 0).rotate({0, 1, 0}).z > 0.0);
}

TEST_CASE("frames: NED <-> Unreal, both directions, axis by axis") {
    const Vec3 n{1.0, 2.0, 3.0};
    const auto ue = frames::nedToUnreal(n);
    CHECK(ue.x == 100.0);
    CHECK(ue.y == 200.0);
    CHECK(ue.z == -300.0);  // 3 m down is 300 cm below in Unreal (Z up)
    const Vec3 back = frames::unrealToNed(ue);
    CHECK((back - n).norm() < 1e-12);
    const auto rot = frames::attitudeToUnreal(Quat::fromEuler(deg2rad(10), deg2rad(20), deg2rad(30)));
    CHECK(relClose(rot.roll, 10.0, 1e-9));
    CHECK(relClose(rot.pitch, 20.0, 1e-9));
    CHECK(relClose(rot.yaw, 30.0, 1e-9));
}

TEST_CASE("frames: WGS84 geodetic <-> ECEF <-> NED round trips") {
    const frames::Lla ref{deg2rad(43.5650), deg2rad(1.4800), 150.0};  // Toulouse area
    const Vec3 e = frames::llaToEcef(ref);
    const frames::Lla back = frames::ecefToLla(e);
    CHECK(relClose(back.lat, ref.lat, 1e-14));
    CHECK(relClose(back.lon, ref.lon, 1e-14));
    CHECK(relClose(back.alt, ref.alt, 1e-9));
    // Known value: the equator/prime meridian point is (a, 0, 0).
    const Vec3 e0 = frames::llaToEcef({0, 0, 0});
    CHECK(relClose(e0.x, frames::kWgs84A, 1e-9));
    const Vec3 ned{1234.5, -876.0, -95.0};
    const frames::Lla p = frames::nedToLla(ned, ref);
    CHECK((frames::llaToNed(p, ref) - ned).norm() < 1e-6);
    // 1 km north is about 1/111.1 deg of latitude at mid-latitudes.
    const frames::Lla north = frames::nedToLla({1000, 0, 0}, ref);
    CHECK(relClose(rad2deg(north.lat - ref.lat), 1000.0 / 111130.0, 0.01));
}

TEST_CASE("atmosphere: ISA reference values") {
    CHECK(relClose(standardAtmosphere(0).pressure_pa, 101325.0, 1e-9));
    CHECK(relClose(standardAtmosphere(0).density_kgm3, 1.225, 1e-3));
    CHECK(relClose(standardAtmosphere(11000).pressure_pa, 22632.0, 1e-3));
    CHECK(relClose(standardAtmosphere(11000).temperature_k, 216.65, 1e-9));
    CHECK(relClose(pressureAltitude(standardAtmosphere(1234.0).pressure_pa), 1234.0, 1e-9));
}

TEST_CASE("linalg: eigenvalues of matrices with known spectrum") {
    // Companion matrix of (x-1)(x-2)(x-3)(x^2+2x+5): roots 1, 2, 3, -1 +- 2i.
    // Polynomial: x^5 - 4x^4 + 4x^3 + 2x^2 - 43x + 30 ... computed below from the roots instead.
    std::vector<std::complex<double>> roots{{1, 0}, {2, 0}, {3, 0}, {-1, 2}, {-1, -2}};
    std::vector<std::complex<double>> c{1.0};
    for (auto r : roots) {
        std::vector<std::complex<double>> n(c.size() + 1, 0.0);
        for (size_t i = 0; i < c.size(); ++i) { n[i] += c[i]; n[i + 1] -= r * c[i]; }
        c = n;
    }
    const int deg = 5;
    MatX C(deg, deg);
    for (int j = 0; j < deg; ++j) C(0, j) = -c[static_cast<size_t>(j + 1)].real();
    for (int i = 1; i < deg; ++i) C(i, i - 1) = 1.0;
    const auto ev = eigenvalues(C);
    REQUIRE(ev.size() == 5);
    CHECK(relClose(ev[0].real(), -1.0, 1e-9));
    CHECK(relClose(std::abs(ev[0].imag()), 2.0, 1e-9));
    CHECK(relClose(ev[2].real(), 1.0, 1e-9));
    CHECK(relClose(ev[3].real(), 2.0, 1e-9));
    CHECK(relClose(ev[4].real(), 3.0, 1e-9));
}

TEST_CASE("linalg: solveLinear") {
    MatX A(3, 3);
    A(0, 0) = 2; A(0, 1) = 1; A(0, 2) = -1;
    A(1, 0) = -3; A(1, 1) = -1; A(1, 2) = 2;
    A(2, 0) = -2; A(2, 1) = 1; A(2, 2) = 2;
    std::vector<double> x;
    REQUIRE(solveLinear(A, {8, -11, -3}, x));
    CHECK(relClose(x[0], 2.0, 1e-9));
    CHECK(relClose(x[1], 3.0, 1e-9));
    CHECK(relClose(x[2], -1.0, 1e-9));
}

TEST_CASE("rng: reproducible, independent streams, correct moments") {
    Rng a(42), b(42), c = Rng::stream(42, 1);
    for (int i = 0; i < 100; ++i) CHECK(a.next() == b.next());
    CHECK(Rng(42).next() != c.next());
    // Golden value: guards against an accidental change of the generator (it would break replays).
    CHECK(Rng(42).next() == 0x15780B2E0C2EC716ULL);
    Rng g(7);
    double s = 0, s2 = 0;
    const int n = 200000;
    for (int i = 0; i < n; ++i) { const double v = g.gaussian(); s += v; s2 += v * v; }
    CHECK(std::abs(s / n) < 0.01);
    CHECK(relClose(s2 / n, 1.0, 0.01));
}

// Round trips use the same rotation both ways, so they cannot see a wrong axis: this test checks the
// physical meaning of each NED axis (found by Tools/mutation_check.py, mutant "ECEF to NED rotation").
TEST_CASE("frames: each NED axis has its physical meaning") {
    const frames::Lla ref{deg2rad(43.5650), deg2rad(1.4800), 150.0};
    const frames::Lla down = frames::nedToLla({0, 0, 100.0}, ref);
    CHECK(absClose(down.alt, ref.alt - 100.0, 1e-3));
    CHECK(absClose(down.lat, ref.lat, 1e-9));
    const frames::Lla east = frames::nedToLla({0, 100.0, 0}, ref);
    CHECK(east.lon > ref.lon);
    CHECK(absClose(east.alt, ref.alt, 1e-2));  // 100 m along the tangent plane rises ~0.8 mm
    const frames::Lla north = frames::nedToLla({100.0, 0, 0}, ref);
    CHECK(north.lat > ref.lat);
}
