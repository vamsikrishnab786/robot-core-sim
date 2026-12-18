"""PID controller with clamping anti-windup and a filtered derivative.

Two details that matter on a real joint:
- Anti-windup by conditional integration: while the output is saturated,
  the integral is not allowed to grow further in the direction of the
  saturation. Without this, the integral charges up during a long move and
  the joint creeps back from an overshoot for seconds afterwards.
- The derivative is taken on the measurement (not the error) to avoid
  setpoint kick, and low-pass filtered, because encoder noise amplified by
  an unfiltered derivative makes a joint jitter around its target.
"""
from __future__ import annotations


class PIDController:
    def __init__(self, kp: float, ki: float, kd: float,
                 output_limit: float = 10.0, integral_limit: float = 2.0,
                 derivative_filter_alpha: float = 0.2) -> None:
        self.kp, self.ki, self.kd = kp, ki, kd
        self.output_limit = output_limit
        self.integral_limit = integral_limit
        self.alpha = derivative_filter_alpha
        self._integral = 0.0
        self._prev_measurement: float | None = None
        self._filtered_derivative = 0.0

    def reset(self) -> None:
        self._integral = 0.0
        self._prev_measurement = None
        self._filtered_derivative = 0.0

    def step(self, setpoint: float, measurement: float, dt: float) -> float:
        if dt <= 0:
            raise ValueError("dt must be positive")
        error = setpoint - measurement
        if self._prev_measurement is None:
            derivative = 0.0
        else:
            raw = -(measurement - self._prev_measurement) / dt
            self._filtered_derivative += self.alpha * (raw - self._filtered_derivative)
            derivative = self._filtered_derivative
        self._prev_measurement = measurement

        candidate_integral = self._integral + error * dt
        candidate_integral = max(-self.integral_limit,
                                 min(self.integral_limit, candidate_integral))
        out = self.kp * error + self.ki * candidate_integral + self.kd * derivative
        clamped = max(-self.output_limit, min(self.output_limit, out))
        # Conditional integration: accept the new integral only if the output
        # is not saturated, or the error would pull it out of saturation.
        if clamped == out or error * out < 0:
            self._integral = candidate_integral
        return clamped
