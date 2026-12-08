// Test helpers. doctest::Approx adds a default scale of 1 to its relative tolerance, so
// Approx(0.004).epsilon(0.1) accepts anything within 0.1 in absolute terms: useless for small
// quantities. Every tolerance in these tests is therefore written explicitly as relative or absolute.
#pragma once

#include <cmath>

inline bool relClose(double value, double reference, double rel_tol) {
    return std::abs(value - reference) <= rel_tol * std::abs(reference);
}
inline bool absClose(double value, double reference, double abs_tol) { return std::abs(value - reference) <= abs_tol; }
