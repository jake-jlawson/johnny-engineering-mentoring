"""
Test controllers on the arm and graph what they do.

  1. Pick the controllers (and their gains) in the CONTROLLERS list below
  2. Run:   python run_controller.py
  3. Watch the arms move (all overlaid) and compare the graphs

Each controller is simulated from the arm resting on the ground, with
the job of getting it to TARGET_DEGREES and keeping it there.
"""

import math

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

from arm import RobotArm
from controllers import BangBangController, MyController, PIDController
from drawing import ArmScene

# ===================== Change these! =====================
TARGET_DEGREES = 90   # straight up
DURATION = 8.0        # seconds to simulate

CONTROLLERS = [
    PIDController(kp=15, ki=0, kd=0),    # P only
    PIDController(kp=15, ki=0, kd=3),    # PD
    PIDController(kp=15, ki=5, kd=3),    # PID
    # BangBangController(torque=10),
    # MyController(),
]
# =========================================================

DT = 0.001                 # physics + controller time step (s)
SETTLE_BAND_DEGREES = 2    # "settled" = stays within this many degrees of the target
COLOURS = ["tab:blue", "tab:orange", "tab:green", "tab:red", "tab:purple", "tab:brown"]


class SimulationResult:
    """Everything that happened during one run, plus some numbers to compare controllers."""

    def __init__(self, name, times, angles, torques, target):
        self.name = name
        self.times = times
        self.angles = angles    # radians
        self.torques = torques  # N m (what the motor actually delivered)
        self.target = target

    def print_summary(self):
        angles_deg = [math.degrees(a) for a in self.angles]
        target_deg = math.degrees(self.target)

        # Settling time: the last moment the arm was OUTSIDE the band around the target
        settling_time = 0.0
        for t, a in zip(self.times, angles_deg):
            if abs(target_deg - a) > SETTLE_BAND_DEGREES:
                settling_time = t
        settled = abs(target_deg - angles_deg[-1]) <= SETTLE_BAND_DEGREES

        print(f"\n{self.name}")
        print(f"  Overshoot:      {max(0.0, max(angles_deg) - target_deg):6.1f} deg")
        print(f"  Settling time:  " + (f"{settling_time:6.2f} s" if settled else "   never (within this run)"))
        print(f"  Final error:    {target_deg - angles_deg[-1]:6.1f} deg")


def simulate(controller, target):
    """Run one controller on a fresh arm and record what happens."""
    arm = RobotArm()
    controller.reset()
    times, angles, torques = [], [], []

    for _ in range(int(DURATION / DT)):
        # The controller decides the torque, the physics moves the arm
        torque = controller.compute_torque(arm.angle, arm.angular_velocity, target, DT)
        arm.step(torque, DT)

        times.append(arm.time)
        angles.append(arm.angle)
        torques.append(arm.motor_torque)

    return SimulationResult(controller.name, times, angles, torques, target)


class ResultsViewer:
    """Replays the runs as an animation next to graphs of angle and torque over time."""

    def __init__(self, results, arm):
        self.results = results
        colours = COLOURS[:len(results)]
        target = results[0].target

        self.fig = plt.figure(figsize=(13, 6.5))
        self.fig.canvas.manager.set_window_title("Controller test")
        ax_arm = self.fig.add_axes([0.02, 0.08, 0.42, 0.86])
        ax_angle = self.fig.add_axes([0.52, 0.55, 0.45, 0.38])
        ax_torque = self.fig.add_axes([0.52, 0.08, 0.45, 0.38], sharex=ax_angle)

        self.scene = ArmScene(ax_arm, arm, target, colours, labels=[r.name for r in results])

        # Angle vs time
        ax_angle.axhline(math.degrees(target), color="green", linestyle="--", label="target")
        for result, colour in zip(results, colours):
            ax_angle.plot(result.times, [math.degrees(a) for a in result.angles],
                          color=colour, label=result.name)
        ax_angle.set_ylabel("Angle (degrees)")
        ax_angle.set_title("Angular position over time")
        ax_angle.legend(fontsize=8)
        ax_angle.grid(alpha=0.3)

        # Torque vs time
        for result, colour in zip(results, colours):
            ax_torque.plot(result.times, result.torques, color=colour)
        for limit in (arm.max_torque, -arm.max_torque):
            ax_torque.axhline(limit, color="gray", linestyle=":", label="motor limit" if limit > 0 else None)
        ax_torque.set_ylabel("Motor torque (N m)")
        ax_torque.set_xlabel("Time (s)")
        ax_torque.legend(fontsize=8)
        ax_torque.grid(alpha=0.3)

        # A vertical line that sweeps across the graphs in time with the animation
        self.cursors = [ax.axvline(0, color="black", alpha=0.4) for ax in (ax_angle, ax_torque)]
        self.time_text = ax_arm.text(0.98, 0.98, "", transform=ax_arm.transAxes,
                                     ha="right", va="top", family="monospace")

    def update(self, frame):
        steps_per_frame = int(0.03 / DT)   # 30 ms of simulation per frame = real time
        i = min(frame * steps_per_frame, len(self.results[0].times) - 1)
        t = self.results[0].times[i]
        self.scene.update([result.angles[i] for result in self.results])
        for cursor in self.cursors:
            cursor.set_xdata([t, t])
        self.time_text.set_text(f"t = {t:4.2f} s")

    def show(self):
        frames = int(DURATION / 0.03) + 1
        self.animation = FuncAnimation(self.fig, self.update, frames=frames, interval=30,
                                       repeat=True, repeat_delay=1500)
        plt.show()


if __name__ == "__main__":
    target = math.radians(TARGET_DEGREES)
    results = [simulate(controller, target) for controller in CONTROLLERS]
    for result in results:
        result.print_summary()
    ResultsViewer(results, RobotArm()).show()
