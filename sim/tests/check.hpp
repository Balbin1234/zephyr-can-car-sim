#pragma once

// A tiny test harness shared by the test executables: each check prints one
// PASS/FAIL line with the measured value, and main() returns report().

#include <cmath>
#include <iostream>
#include <string>

namespace test {

inline int failures = 0;

inline void check(bool ok, const std::string& name, const std::string& detail)
{
    std::cout << (ok ? "[PASS] " : "[FAIL] ") << name << ": " << detail << '\n';
    if (!ok) {
        ++failures;
    }
}

inline bool near(double actual, double expected, double tolerance)
{
    return std::abs(actual - expected) <= tolerance;
}

// Prints the summary; returns the process exit code (0 = all passed).
inline int report()
{
    if (failures == 0) {
        std::cout << "\nAll checks passed\n";
        return 0;
    }
    std::cout << '\n' << failures << " check(s) failed\n";
    return 1;
}

} // namespace test
