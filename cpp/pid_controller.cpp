#include "pid_controller.hpp"

#include <algorithm>
#include <stdexcept>

PidController::PidController(double kp, double ki, double kd,
                             double output_limit, double integral_limit,
                             double derivative_filter_alpha)
    : kp_(kp), ki_(ki), kd_(kd),
      output_limit_(output_limit),
      integral_limit_(integral_limit),
      alpha_(derivative_filter_alpha) {}

void PidController::reset() {
    integral_ = 0.0;
    prev_measurement_.reset();
    filtered_derivative_ = 0.0;
}

double PidController::step(double setpoint, double measurement, double dt) {
    if (dt <= 0.0) {
        throw std::invalid_argument("dt must be positive");
    }
    const double error = setpoint - measurement;

    double derivative = 0.0;
    if (prev_measurement_.has_value()) {
        const double raw = -(measurement - *prev_measurement_) / dt;
        filtered_derivative_ += alpha_ * (raw - filtered_derivative_);
        derivative = filtered_derivative_;
    }
    prev_measurement_ = measurement;

    const double candidate_integral =
        std::clamp(integral_ + error * dt, -integral_limit_, integral_limit_);
    const double out = kp_ * error + ki_ * candidate_integral + kd_ * derivative;
    const double clamped = std::clamp(out, -output_limit_, output_limit_);

    // Conditional integration: accept the new integral only if the output
    // is not saturated, or the error would pull it out of saturation.
    if (clamped == out || error * out < 0.0) {
        integral_ = candidate_integral;
    }
    return clamped;
}
