// Checks for the C++ PID port. The first three mirror tests/test_pid.py.
// The fourth runs a fixed measurement sequence through the controller with
// the simulation's tuned gains and prints every output, so the sequence can
// be diffed against the Python implementation (see README.md).
#include <cassert>
#include <cmath>
#include <cstdio>
#include <stdexcept>

#include "pid_controller.hpp"

namespace {

void test_moves_toward_setpoint() {
    PidController pid(2.0, 0.0, 0.0);
    const double out = pid.step(1.0, 0.0, 0.01);
    assert(out > 0.0);
}

void test_output_is_clamped() {
    PidController pid(100.0, 0.0, 0.0, 10.0);
    assert(pid.step(10.0, 0.0, 0.01) == 10.0);
}

void test_rejects_nonpositive_dt() {
    PidController pid(1.0, 0.0, 0.0);
    bool threw = false;
    try {
        (void)pid.step(1.0, 0.0, 0.0);
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    assert(threw);
}

void print_reference_sequence() {
    // Same gains as the tuned Python simulation, 200 Hz sample period.
    PidController pid(12.0, 1.0, 4.5);
    const double measurements[] = {0.000, 0.004, 0.015, 0.031, 0.052,
                                   0.078, 0.109, 0.143, 0.180, 0.219};
    for (double m : measurements) {
        std::printf("%.12f\n", pid.step(1.0, m, 0.005));
    }
}

}  // namespace

int main() {
    test_moves_toward_setpoint();
    test_output_is_clamped();
    test_rejects_nonpositive_dt();
    std::puts("all checks passed");
    print_reference_sequence();
    return 0;
}
