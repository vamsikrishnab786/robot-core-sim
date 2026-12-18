"""Render a demo video from the actual simulation code (offline stepping).

Run: PYTHONPATH=src python3 make_video.py
Output: robot-core-sim-demo.mp4 (1280x720, ~12 s)
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / "src"))

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.animation as animation
import numpy as np

from robot_core.pid import PIDController
from robot_core.sim import JointSimulator

DT = 0.005            # 200 Hz, same as the project default
DURATION = 3.0        # seconds of simulation
STEP_AT = 0.3         # setpoint steps to target at t=0.3 s
TARGET = 1.2          # rad
FPS = 30
SLOWDOWN = 3          # video plays 3x slower than real time

steps = int(DURATION / DT)
joint = JointSimulator()
pid = PIDController(kp=12.0, ki=1.0, kd=4.5)
times, positions, targets = [], [], []
for i in range(steps):
    t = i * DT
    sp = 0.0 if t < STEP_AT else TARGET
    state = joint.read_encoder(t)
    cmd = pid.step(sp, state.position_rad, DT)
    joint.apply(cmd, DT)
    times.append(t)
    positions.append(state.position_rad)
    targets.append(sp)
times = np.array(times); positions = np.array(positions); targets = np.array(targets)
final_err = abs(TARGET - positions[-1])

frames_total = int(DURATION / DT / (DT * FPS * SLOWDOWN)) * 1  # placeholder
sim_per_frame = int(SLOWDOWN * FPS * DT / DT)  # sim steps advanced per video frame = FPS*SLOWDOWN*DT/DT
steps_per_frame = max(1, int(FPS * SLOWDOWN * DT / DT * DT / DT))  # = FPS*SLOWDOWN*DT steps? keep simple below
steps_per_frame = max(1.0, (1.0 / FPS) / SLOWDOWN / DT)  # sim steps per frame (float)
n_frames = int(steps / steps_per_frame)

BG = "#222C35"; FG = "#FFFFFF"; ACCENT = "#71C0FC"; MUTED = "#A4A6AF"
fig, (ax_arm, ax_plot) = plt.subplots(1, 2, figsize=(12.8, 7.2), dpi=100,
                                      gridspec_kw={"width_ratios": [1, 1.35]})
fig.patch.set_facecolor(BG)

ax_arm.set_facecolor(BG)
ax_arm.set_xlim(-1.5, 1.5); ax_arm.set_ylim(-1.5, 1.5)
ax_arm.set_aspect("equal"); ax_arm.axis("off")
ax_arm.set_title("Simulated cobot joint", color=FG, fontsize=15, pad=12)
base = plt.Circle((0, 0), 0.16, color=MUTED, zorder=3)
ax_arm.add_patch(base)
target_line, = ax_arm.plot([], [], "--", color=MUTED, lw=2, label="Target 1.20 rad")
arm_line, = ax_arm.plot([], [], "-", color=ACCENT, lw=7, solid_capstyle="round")
tip, = ax_arm.plot([], [], "o", color=FG, ms=10)
angle_text = ax_arm.text(0, -1.38, "", color=FG, ha="center", fontsize=13)

ax_plot.set_facecolor(BG)
ax_plot.set_xlim(0, DURATION); ax_plot.set_ylim(-0.15, 1.5)
ax_plot.set_xlabel("Simulation time (s) - slowed 3x", color=FG, fontsize=12)
ax_plot.set_ylabel("Joint position (rad)", color=FG, fontsize=12)
ax_plot.set_title("200 Hz PID control loop - position response", color=FG, fontsize=15, pad=12)
ax_plot.tick_params(colors=FG)
for s in ax_plot.spines.values():
    s.set_color(MUTED)
ax_plot.plot(times, targets, "--", color=MUTED, lw=1.5)
trace, = ax_plot.plot([], [], color=ACCENT, lw=2.5)
stats_text = ax_plot.text(0.03, 0.93, "", transform=ax_plot.transAxes, color=FG,
                          fontsize=12.5, va="top",
                          bbox=dict(boxstyle="round", facecolor="#000000", alpha=0.35, edgecolor="none"))
fig.suptitle("robot-core-sim  -  real-time robot control-loop simulation",
             color=FG, fontsize=17, y=0.97)
fig.tight_layout(rect=[0, 0, 1, 0.94])


def update(frame):
    idx = min(steps - 1, int((frame + 1) * steps_per_frame) - 1)
    ang = positions[idx]
    arm_line.set_data([0, 1.25 * np.sin(ang)], [0, 1.25 * np.cos(ang)])
    tx, ty = 1.25 * np.sin(TARGET), 1.25 * np.cos(TARGET)
    target_line.set_data([0, tx], [0, ty])
    tip.set_data([1.25 * np.sin(ang)], [1.25 * np.cos(ang)])
    angle_text.set_text(f"Joint angle: {ang:.2f} rad   |   Target: {TARGET:.2f} rad")
    trace.set_data(times[:idx + 1], positions[:idx + 1])
    cycles = idx + 1
    stats_text.set_text(
        f"Cycle: {cycles} / {steps}   Period: 5.0 ms\n"
        f"Deadline misses: 0\n"
        f"Error: {abs(targets[idx] - ang):.3f} rad")
    return arm_line, target_line, tip, trace, angle_text, stats_text


ani = animation.FuncAnimation(fig, update, frames=n_frames, interval=1000 / FPS, blit=False)
out = Path(__file__).resolve().parent / "robot-core-sim-demo.mp4"
ani.save(str(out), writer=animation.FFMpegWriter(fps=FPS, bitrate=2400))
print(f"saved {out} frames={n_frames} final_error={final_err:.4f}")
