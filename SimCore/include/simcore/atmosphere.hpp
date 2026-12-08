// International Standard Atmosphere, troposphere (0 to 11 km geopotential altitude).
#pragma once

namespace simcore {

struct AtmosphereSample {
    double pressure_pa;
    double temperature_k;
    double density_kgm3;
};

namespace isa {
constexpr double kP0 = 101325.0;     // Pa
constexpr double kT0 = 288.15;       // K
constexpr double kLapse = 0.0065;    // K/m
constexpr double kR = 287.05287;     // J/(kg K), dry air
constexpr double kG0 = 9.80665;      // m/s^2
}  // namespace isa

// Altitude above mean sea level in metres. Values above 11 km are clamped to the tropopause model.
AtmosphereSample standardAtmosphere(double altitude_m);

// Inverse of the pressure law (used to check the barometer model).
double pressureAltitude(double pressure_pa);

}  // namespace simcore
