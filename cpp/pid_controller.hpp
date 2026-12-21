// PID controller with clamping anti-windup and a filtered derivative.
//
// C++ port of src/robot_core/pid.py - same algorithm, same defaults, same
// numbers. Two details that matter on a real joint:
// - Anti-windup by conditional integration: while the output is saturated,
//   the integral is not allowed to grow further in the direction of the
//   saturation. Without this, the integral charges up during a long move and
//   the joint creeps back from an overshoot for seconds afterwards.
// - The derivative is taken on the measurement (not the error) to avoid
//   setpoint kick, and low-pass filtered, because encoder noise amplified by
//   an unfiltered derivative makes a joint jitter around its target.
//
// step() performs no allocation and no I/O, so it is safe to call from a
// fixed-rate control loop.
#pragma once

#include <optional>

class PidController {
public:
    PidController(double kp, double ki, double kd,
                  double output_limit = 10.0,
                  double integral_limit = 2.0,
                  double derivative_filter_alpha = 0.2);

    void reset();

    // One control step. dt is the sample period in seconds and must be
    // positive. Returns the (clamped) control output.
    double step(double setpoint, double measurement, double dt);

private:
    double kp_;
    double ki_;
    double kd_;
    double output_limit_;
    double integral_limit_;
    double alpha_;

    double integral_ = 0.0;
    std::optional<double> prev_measurement_;  // empty until the first step
    double filtered_derivative_ = 0.0;
};
