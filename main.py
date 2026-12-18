"""Demo: move the simulated joint to 1.2 rad and hold it for 3 seconds.

Run:  PYTHONPATH=src python3 main.py
"""
from robot_core.control_loop import ControlLoop


def main() -> None:
    loop = ControlLoop(period_s=0.005)  # 200 Hz control loop
    stats = loop.run(setpoint_rad=1.2, duration_s=3.0)
    print(f"Cycles executed : {stats.cycles}")
    print(f"Deadline misses : {stats.deadline_misses}")
    print(f"Max cycle time  : {stats.max_cycle_time_s * 1000:.3f} ms (period 5.000 ms)")
    print(f"Final error     : {stats.final_error_rad:.4f} rad")
    print(f"Dropped samples : {loop.buffer.dropped} (ring buffer, capacity 1024)")


if __name__ == "__main__":
    main()
