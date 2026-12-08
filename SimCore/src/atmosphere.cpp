#include "simcore/atmosphere.hpp"

#include <algorithm>
#include <cmath>

namespace simcore {

AtmosphereSample standardAtmosphere(double altitude_m) {
    using namespace isa;
    const double h = std::clamp(altitude_m, -500.0, 11000.0);
    const double T = kT0 - kLapse * h;
    const double p = kP0 * std::pow(T / kT0, kG0 / (kR * kLapse));
    return {p, T, p / (kR * T)};
}

double pressureAltitude(double pressure_pa) {
    using namespace isa;
    return (kT0 / kLapse) * (1.0 - std::pow(pressure_pa / kP0, kR * kLapse / kG0));
}

}  // namespace simcore
