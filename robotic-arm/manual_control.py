"""
YOU are the controller!

Use the slider (mouse) or the keyboard to choose the motor torque and try to
lift the arm from the ground to pointing straight up, then hold it there.

    Up / Right arrow   : more torque  (+0.5 N m)
    Down / Left arrow  : less torque  (-0.5 N m)
    Space              : torque = 0
    R                  : reset the arm to the ground

Challenge: get within +/-3 degrees of the target and stay there for 3 seconds.

Things to notice:
  - When the arm is far from the target, what do you do with the torque?
  - What do you have to do as it gets close? What happens if you don't?
  - Once you're there, how much torque do you need to hold it still? Why?

Run with:   python manual_control.py
"""

import math
import time

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.widgets import Slider

from arm import RobotArm
from drawing import ArmScene

TARGET_DEGREES = 90     # straight up
TORQUE_STEP = 0.5       # N m per key press
TOLERANCE_DEGREES = 3   # how close counts as "at the target"
HOLD_SECONDS = 3        # how long you need to stay there
PLOT_WINDOW = 20        # seconds of history shown on the graphs
DT = 0.001              # physics time step (s)

# Stop matplotlib using the arrow keys and R for its own shortcuts
for keymap in ("keymap.back", "keymap.forward", "keymap.home"):
    plt.rcParams[keymap] = []


class ManualControlApp:
    def __init__(self):
        self.arm = RobotArm()
        self.target = math.radians(TARGET_DEGREES)
        self.torque = 0.0

        # --- Window layout: arm on the left, graphs on the right, slider underneath ---
        self.fig = plt.figure(figsize=(13, 6.5))
        self.fig.canvas.manager.set_window_title("Manual control - you are the controller!")
        ax_arm = self.fig.add_axes([0.02, 0.22, 0.45, 0.72])
        self.ax_angle = self.fig.add_axes([0.55, 0.60, 0.42, 0.34])
        self.ax_torque = self.fig.add_axes([0.55, 0.22, 0.42, 0.30], sharex=self.ax_angle)
        ax_slider = self.fig.add_axes([0.15, 0.08, 0.70, 0.04])

        self.scene = ArmScene(ax_arm, self.arm, self.target, labels=["arm"])
        self.info = ax_arm.text(0.98, 0.98, "", transform=ax_arm.transAxes, ha="right", va="top",
                                family="monospace", fontsize=9, multialignment="left",
                                bbox=dict(facecolor="white", alpha=0.85))

        # Angle graph
        self.ax_angle.axhline(TARGET_DEGREES, color="green", linestyle="--", label="target")
        (self.angle_line,) = self.ax_angle.plot([], [], color="tab:blue", label="arm angle")
        self.ax_angle.set_ylabel("Angle (degrees)")
        self.ax_angle.set_ylim(math.degrees(self.arm.lowest_angle) - 5,
                               math.degrees(self.arm.highest_angle) + 5)
        self.ax_angle.legend(loc="lower right", fontsize=8)
        self.ax_angle.grid(alpha=0.3)

        # Torque graph
        (self.torque_line,) = self.ax_torque.plot([], [], color="darkorange", label="motor torque")
        (self.gravity_line,) = self.ax_torque.plot([], [], color="purple", alpha=0.6,
                                                   label="gravity torque")
        self.ax_torque.axhline(0, color="black", linewidth=0.8)
        self.ax_torque.set_ylim(-self.arm.max_torque * 1.1, self.arm.max_torque * 1.1)
        self.ax_torque.set_ylabel("Torque (N m)")
        self.ax_torque.set_xlabel("Time (s)")
        self.ax_torque.legend(loc="lower right", fontsize=8)
        self.ax_torque.grid(alpha=0.3)

        # Torque slider
        self.slider = Slider(ax_slider, "Motor torque (N m)", -self.arm.max_torque,
                             self.arm.max_torque, valinit=0.0, valstep=0.1)
        self.slider.on_changed(self.on_slider)
        self.fig.canvas.mpl_connect("key_press_event", self.on_key)

        self.reset()

    def reset(self):
        self.arm.reset()
        self.slider.set_val(0.0)
        self.times, self.angles, self.torques, self.gravity_torques = [], [], [], []
        self.time_at_target = 0.0
        self.finish_time = None
        self.last_frame = time.perf_counter()

    # ---------- Inputs ----------
    def on_slider(self, value):
        self.torque = value

    def on_key(self, event):
        if event.key in ("up", "right"):
            self.slider.set_val(min(self.arm.max_torque, self.torque + TORQUE_STEP))
        elif event.key in ("down", "left"):
            self.slider.set_val(max(-self.arm.max_torque, self.torque - TORQUE_STEP))
        elif event.key == " ":
            self.slider.set_val(0.0)
        elif event.key == "r":
            self.reset()

    # ---------- Main loop (called ~30 times a second) ----------
    def update(self, frame):
        # Run the physics for however much real time has passed since the last frame
        now = time.perf_counter()
        elapsed = min(now - self.last_frame, 0.1)
        self.last_frame = now
        for _ in range(int(elapsed / DT)):
            self.arm.step(self.torque, DT)

        angle_deg = math.degrees(self.arm.angle)
        error_deg = TARGET_DEGREES - angle_deg

        # Challenge: stay within tolerance for HOLD_SECONDS
        if abs(error_deg) < TOLERANCE_DEGREES:
            self.time_at_target += elapsed
        else:
            self.time_at_target = 0.0
        if self.finish_time is None and self.time_at_target >= HOLD_SECONDS:
            self.finish_time = self.arm.time

        # Record history
        self.times.append(self.arm.time)
        self.angles.append(angle_deg)
        self.torques.append(self.arm.motor_torque)
        self.gravity_torques.append(self.arm.gravity_torque())

        # Draw
        self.scene.update([self.arm.angle])
        self.angle_line.set_data(self.times, self.angles)
        self.torque_line.set_data(self.times, self.torques)
        self.gravity_line.set_data(self.times, self.gravity_torques)
        t = self.arm.time
        self.ax_angle.set_xlim(max(0, t - PLOT_WINDOW), max(PLOT_WINDOW, t))

        if self.finish_time is not None:
            status = f"DONE in {self.finish_time:.1f} s!  (R to retry)"
        elif self.time_at_target > 0:
            status = f"Holding... {self.time_at_target:.1f} / {HOLD_SECONDS} s"
        else:
            status = f"Get within ±{TOLERANCE_DEGREES}° and hold {HOLD_SECONDS} s"

        self.info.set_text(
            f"Time            {t:6.1f} s\n"
            f"Angle           {angle_deg:6.1f} °\n"
            f"Target          {TARGET_DEGREES:6.1f} °\n"
            f"Error           {error_deg:6.1f} °\n"
            f"Motor torque    {self.arm.motor_torque:6.1f} N m\n"
            f"Gravity torque  {self.arm.gravity_torque():6.1f} N m\n"
            f"{status}"
        )

    def run(self):
        self.animation = FuncAnimation(self.fig, self.update, interval=30, cache_frame_data=False)
        plt.show()


if __name__ == "__main__":
    ManualControlApp().run()
