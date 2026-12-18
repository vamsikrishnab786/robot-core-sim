"""Simulated cobot joint: first-order actuator + encoder with noise."""
from __future__ import annotations

import random
from dataclasses import dataclass


@dataclass
class JointState:
    timestamp_s: float
    position_rad: float
    velocity_rad_s: float


class JointSimulator:
    """One revolute joint. Command is a torque-like input in [-10, 10]."""

    def __init__(self, noise_std: float = 0.002, seed: int = 42) -> None:
        self.position = 0.0
        self.velocity = 0.0
        self._noise = noise_std
        self._rng = random.Random(seed)

    def apply(self, command: float, dt: float) -> None:
        # Simple dynamics: acceleration from command, viscous damping.
        accel = command * 2.0 - 0.8 * self.velocity
        self.velocity += accel * dt
        self.position += self.velocity * dt

    def read_encoder(self, timestamp_s: float) -> JointState:
        noisy = self.position + self._rng.gauss(0.0, self._noise)
        return JointState(timestamp_s=timestamp_s, position_rad=noisy,
                          velocity_rad_s=self.velocity)
