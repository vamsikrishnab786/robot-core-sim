# robot-core-sim

A small real-time robot control-loop simulation in Python: a simulated cobot
joint is driven to a target position by a PID controller running on a fixed
timestep, with deadline monitoring, a bounded ring buffer for sensor data,
and publish-subscribe topics with DDS-inspired QoS settings.

Built as a focused preparation project for a Robot Core Software role:
structured development, unit tests, UML design diagrams, and honest
real-time structure (absolute-deadline scheduling, no jitter accumulation).

## Run it

```bash
PYTHONPATH=src python3 main.py     # demo: move the joint to 1.2 rad, hold 3 s
python3 run_tests.py               # 8 unit/integration tests, no dependencies
```

Demo output (200 Hz loop, 5 ms period):

```
Cycles executed : 600
Deadline misses : 0
Max cycle time  : 0.707 ms (period 5.000 ms)
Final error     : 0.0307 rad
Dropped samples : 0 (ring buffer, capacity 1024)
```

## How it maps to the job requirements

| Requirement | Where it shows in this project |
| --- | --- |
| Expert Python, structured software development | Typed, documented modules with single responsibilities; tests for every component |
| Real-time compliant software development | Fixed-timestep loop on an absolute schedule; per-cycle execution-time measurement; deadline-miss counter |
| UML diagrams | Class and sequence diagrams below |
| Methodical problem solving | The PID tuning notes under "Design decisions" - two real bugs found and fixed by measurement |

## Architecture

```mermaid
classDiagram
    class ControlLoop {
        -period_s: float
        -joint: JointSimulator
        -pid: PIDController
        -buffer: RingBuffer
        +run(setpoint_rad, duration_s) LoopStats
    }
    class PIDController {
        -kp, ki, kd: float
        +step(setpoint, measurement, dt) float
        +reset()
    }
    class RingBuffer {
        -capacity: int
        -dropped: int
        +push(item)
        +pop() item
        +latest() item
    }
    class JointSimulator {
        -position, velocity: float
        +apply(command, dt)
        +read_encoder(t) JointState
    }
    class Topic {
        -qos: QoS
        +publish(sample)
        +subscribe(callback)
    }
    ControlLoop --> PIDController
    ControlLoop --> RingBuffer
    ControlLoop --> JointSimulator
    JointSimulator ..> Topic : publishes JointState
```

```mermaid
sequenceDiagram
    participant Loop as ControlLoop (200 Hz)
    participant Enc as JointSimulator (encoder)
    participant Buf as RingBuffer
    participant PID as PIDController
    participant Act as JointSimulator (actuator)
    loop every 5 ms, absolute deadline
        Loop->>Enc: read_encoder(t)
        Enc-->>Loop: JointState (position + noise)
        Loop->>Buf: push(state)
        Loop->>PID: step(setpoint, position, dt)
        PID-->>Loop: command (clamped)
        Loop->>Act: apply(command, dt)
        Loop->>Loop: measure cycle time, count deadline miss
    end
```

## Design decisions (the interesting part)

1. **Absolute-deadline scheduling.** The loop adds the period to the previous
   deadline instead of sleeping "period minus work" from now. Work jitter
   therefore does not accumulate into drift - the standard real-time pattern.
2. **Anti-windup by conditional integration.** First tuning runs overshot the
   target and crept back for seconds: the integral charged up during the move.
   The fix is to stop integrating while the output is saturated in the same
   direction, plus a tight integral clamp. Final error went from 0.23 rad to
   0.03 rad.
3. **Filtered derivative on the measurement.** An unfiltered derivative
   amplified encoder noise into command jitter. Derivative-on-measurement
   with a first-order low-pass filter is the standard industrial remedy.
4. **Overwrite-oldest ring buffer.** The control loop always needs the
   freshest sample; a slow consumer must drop stale data, never block the
   producer. Drops are counted, not silent.
5. **QoS as a design language.** Topics carry reliability and deadline
   expectations (best-effort for sensor streams, reliable for commands) -
   the same reasoning as DDS QoS policies (reliability, deadline,
   liveliness, durability, history).

## Layout

```
main.py                  demo entry point
run_tests.py             dependency-free test runner
src/robot_core/
    control_loop.py      fixed-timestep loop + deadline statistics
    pid.py               PID with anti-windup and filtered derivative
    ring_buffer.py       bounded SPSC buffer, overwrite-oldest
    sim.py               joint dynamics + noisy encoder
    topics.py            pub/sub topics with QoS settings
tests/                   unit and integration tests
cpp/                     C++17 port of the PID controller
```

## C++ module

The PID controller is also ported to C++17 in [`cpp/`](cpp/) - same
algorithm and defaults as `src/robot_core/pid.py`, verified to produce
identical output on a fixed test sequence. The rest of the simulation
remains Python; `cpp/README.md` maps each Python construct to its C++
equivalent.

## Possible extensions

- Second joint with a coupled trajectory (linear interpolation between
  waypoints) to discuss multi-joint coordination
- Port the remaining modules to C++ (control loop next), following the
  PID port in `cpp/` - same design, RAII + CMake + GoogleTest
