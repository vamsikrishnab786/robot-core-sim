"""Fixed-timestep control loop with deadline monitoring.

Real-time compliant structure: the loop runs on an absolute schedule
(next_deadline += period), never "sleep(period) after work", so jitter does
not accumulate. Every cycle records its execution time; a cycle that
overruns its period is counted as a deadline miss - the metric a real-time
review asks for first.
"""
from __future__ import annotations

import time
from dataclasses import dataclass, field

from .pid import PIDController
from .ring_buffer import RingBuffer
from .sim import JointSimulator, JointState


@dataclass
class LoopStats:
    cycles: int = 0
    deadline_misses: int = 0
    max_cycle_time_s: float = 0.0
    final_error_rad: float = 0.0
    history: list[tuple[float, float, float]] = field(default_factory=list)


class ControlLoop:
    def __init__(self, period_s: float = 0.005) -> None:  # 200 Hz
        self.period_s = period_s
        self.joint = JointSimulator()
        self.pid = PIDController(kp=12.0, ki=1.0, kd=4.5)
        self.buffer: RingBuffer[JointState] = RingBuffer(capacity=1024)

    def run(self, setpoint_rad: float, duration_s: float) -> LoopStats:
        stats = LoopStats()
        steps = int(duration_s / self.period_s)
        start = time.perf_counter()
        next_deadline = start
        for i in range(steps):
            cycle_start = time.perf_counter()
            state = self.joint.read_encoder(cycle_start - start)
            self.buffer.push(state)
            command = self.pid.step(setpoint_rad, state.position_rad, self.period_s)
            self.joint.apply(command, self.period_s)
            stats.history.append((state.timestamp_s, state.position_rad, setpoint_rad))
            cycle_time = time.perf_counter() - cycle_start
            stats.max_cycle_time_s = max(stats.max_cycle_time_s, cycle_time)
            stats.cycles += 1
            next_deadline += self.period_s
            remaining = next_deadline - time.perf_counter()
            if remaining < 0:
                stats.deadline_misses += 1
                next_deadline = time.perf_counter()  # resync, do not spiral
            else:
                time.sleep(remaining)
        last = self.buffer.latest()
        if last is not None:
            stats.final_error_rad = abs(setpoint_rad - last.position_rad)
        return stats
