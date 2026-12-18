import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from robot_core.pid import PIDController


def test_pid_moves_toward_setpoint():
    pid = PIDController(kp=2.0, ki=0.0, kd=0.0)
    out = pid.step(setpoint=1.0, measurement=0.0, dt=0.01)
    assert out > 0


def test_pid_output_is_clamped():
    pid = PIDController(kp=100.0, ki=0.0, kd=0.0, output_limit=10.0)
    assert pid.step(10.0, 0.0, 0.01) == 10.0


def test_pid_rejects_nonpositive_dt():
    pid = PIDController(kp=1.0, ki=0.0, kd=0.0)
    try:
        pid.step(1.0, 0.0, 0.0)
    except ValueError:
        return
    raise AssertionError("expected ValueError for dt=0")
