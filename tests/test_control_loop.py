import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from robot_core.control_loop import ControlLoop


def test_loop_converges_to_setpoint():
    loop = ControlLoop(period_s=0.002)
    stats = loop.run(setpoint_rad=1.0, duration_s=1.5)
    assert stats.cycles > 100
    assert stats.final_error_rad < 0.05


def test_loop_respects_period_budget():
    loop = ControlLoop(period_s=0.002)
    stats = loop.run(setpoint_rad=0.5, duration_s=0.5)
    # Cycle computation must stay well under the 2 ms period on this machine.
    assert stats.max_cycle_time_s < 0.002
