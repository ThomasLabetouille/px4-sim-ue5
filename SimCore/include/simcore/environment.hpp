// What the vehicle models see of the outside world at one instant.
#pragma once

#include "simcore/math.hpp"

namespace simcore {

struct Environment {
    Vec3 wind_ned;               // total wind (steady + gusts) at the vehicle [m/s]
    double density = 1.225;      // air density [kg/m^3]
    double pressure = 101325.0;  // static pressure [Pa]
    double temperature = 288.15; // [K]
    double ground_down = 0.0;    // NED down coordinate of the ground under the vehicle [m]
};

}  // namespace simcore
