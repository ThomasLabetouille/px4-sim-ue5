// Penalty-method ground contact: a spring-damper per contact point, with friction.
#pragma once

#include <vector>

#include "simcore/environment.hpp"
#include "simcore/rigid_body.hpp"

namespace simcore {

struct ContactPoint {
    Vec3 pos_b;            // position in body frame, relative to the CG [m]
    double stiffness;      // N/m
    double damping;        // N s/m
    double mu_long;        // friction coefficient along body x (rolling wheel: small)
    double mu_lat;         // friction coefficient across body x
};

// Contact wrench for all points touching the ground. Friction is a regularised Coulomb law
// (saturates at mu*N above 0.1 m/s of slip) so that the vehicle can rest without chattering.
Wrench groundContactWrench(const RigidBodyState& s, const Environment& env, const std::vector<ContactPoint>& points);

// True when at least one contact point is in contact with the ground.
bool onGround(const RigidBodyState& s, const Environment& env, const std::vector<ContactPoint>& points);

}  // namespace simcore
