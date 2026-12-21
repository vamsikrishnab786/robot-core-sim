# PID controller in C++

A line-for-line port of the Python PID controller in
`../src/robot_core/pid.py` - same algorithm, same gains, same behaviour.
It exists to show the Python design expressed in C++: the controller I
can explain in depth, in the language robot core teams write in.

## Build and run

```bash
g++ -std=c++17 -O2 -Wall -Wextra -o test_pid pid_controller.cpp test_pid.cpp
./test_pid
```

The checks mirror `../tests/test_pid.py` (moves toward the setpoint,
output clamping, rejection of a non-positive dt) and then print the
output for a fixed measurement sequence with the tuned gains
(kp 12.0, ki 1.0, kd 4.5 at 200 Hz). Running the same sequence through
the Python controller produces identical output - the port changes the
language, not the behaviour.

## Python to C++, construct by construct

| Python | C++ here | Why |
| --- | --- | --- |
| `class PIDController` | `class PidController` | Same single-responsibility class; declaration in the header, implementation in the .cpp file |
| `self._prev_measurement: float \| None` | `std::optional<double> prev_measurement_` | "No previous measurement yet" is a state, not a magic number; `std::optional` makes it explicit and type-safe |
| `max(-limit, min(limit, x))` | `std::clamp(x, -limit, limit)` | The standard library says in one call what the Python spells out in two |
| `raise ValueError` | `throw std::invalid_argument` | Same idea: a non-positive dt is a programming error at the call site, reported immediately |
| Instance attributes set in `__init__` | Member initializer list in the constructor | Members are initialized before the constructor body runs - no half-built object |
| Plain attributes | `private:` members with trailing underscore | The gains and state cannot be mutated from outside between steps; the loop sees a stable controller |

## Deliberate properties

- `step()` performs no heap allocation and no I/O. In a fixed-rate
  control loop, allocation in the hot path is a latency risk; this
  controller's cost per step is constant.
- The object has value semantics: copying it copies its state, and it
  owns no external resources, so no destructor, copy or move code needs
  to be written by hand (rule of zero).
- Gains are set at construction and not changed mid-run, matching how
  the Python controller is used in the simulation.

## Scope, stated plainly

This is one module ported as a learning exercise alongside the Python
project - not a C++ framework. The full simulation (control loop,
topics, ring buffer) remains Python; this is the first module I would
port next, in this order, if the project moved to C++.
