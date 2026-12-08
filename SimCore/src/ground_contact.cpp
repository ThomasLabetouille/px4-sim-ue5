#include "simcore/ground_contact.hpp"

#include <algorithm>
#include <cmath>

namespace simcore {

Wrench groundContactWrench(const RigidBodyState& s, const Environment& env, const std::vector<ContactPoint>& points) {
    Wrench w{};
    for (const auto& c : points) {
        const Vec3 r_n = s.q_nb.rotate(c.pos_b);
        const Vec3 p_n = s.pos_ned + r_n;
        const double penetration = p_n.z - env.ground_down;
        if (penetration <= 0.0) continue;

        const Vec3 v_n = s.vel_ned + s.q_nb.rotate(s.omega_b.cross(c.pos_b));
        double normal = c.stiffness * penetration + c.damping * v_n.z;  // positive pushes up (towards -z)
        normal = std::max(0.0, normal);

        // Friction in the ground plane, split along the body heading so wheels can roll.
        const Vec3 fwd_b = s.q_nb.rotate(Vec3{1, 0, 0});
        Vec3 fwd{fwd_b.x, fwd_b.y, 0.0};
        fwd = fwd.squaredNorm() > 1e-12 ? fwd.normalized() : Vec3{1, 0, 0};
        const Vec3 lat{-fwd.y, fwd.x, 0.0};
        const double v_long = v_n.x * fwd.x + v_n.y * fwd.y;
        const double v_lat = v_n.x * lat.x + v_n.y * lat.y;
        constexpr double kSlip = 0.1;  // m/s, regularisation width
        const double f_long = -c.mu_long * normal * std::clamp(v_long / kSlip, -1.0, 1.0);
        const double f_lat = -c.mu_lat * normal * std::clamp(v_lat / kSlip, -1.0, 1.0);

        const Vec3 f_n = fwd * f_long + lat * f_lat + Vec3{0.0, 0.0, -normal};
        const Vec3 f_b = s.q_nb.rotateInverse(f_n);
        w.force_b += f_b;
        w.moment_b += c.pos_b.cross(f_b);
    }
    return w;
}

bool onGround(const RigidBodyState& s, const Environment& env, const std::vector<ContactPoint>& points) {
    for (const auto& c : points)
        if ((s.pos_ned + s.q_nb.rotate(c.pos_b)).z > env.ground_down - 0.005) return true;
    return false;
}

}  // namespace simcore
