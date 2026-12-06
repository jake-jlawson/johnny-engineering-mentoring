"""
Controllers for the robotic arm.

Every controller follows the SAME interface (the `Controller` class below):

    torque = controller.compute_torque(angle, angular_velocity, target, dt)

The simulation calls `compute_torque` every time step. It tells you where the
arm is and where we want it to be, and you decide what torque the motor
should apply. That's all a controller is!

All angles are in RADIANS, torques in N m, times in seconds.
To write a new controller, fill in `MyController` at the bottom of this file.
"""

import math


class Controller:
    """The standard interface every controller must follow."""

    name = "Controller"

    def reset(self):
        """Called once before each run. Clear anything you remember (e.g. a running total)."""
        pass

    def compute_torque(self, angle, angular_velocity, target, dt):
        """Return the motor torque (N m) to apply right now."""
        raise NotImplementedError("Every controller must write its own compute_torque()")


class PIDController(Controller):
    """
    torque = Kp * error  +  Ki * (integral of error)  +  Kd * (rate of change of error)

      P: push harder the further away we are from the target
      I: if we've been stuck short of the target for a while, push harder and harder
      D: if we're closing in fast, ease off (acts like a brake / shock absorber)
    """

    def __init__(self, kp, ki=0.0, kd=0.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.name = f"PID (Kp={kp}, Ki={ki}, Kd={kd})"
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.previous_error = None

    def compute_torque(self, angle, angular_velocity, target, dt):
        error = target - angle

        # I: keep a running total of the error over time
        self.integral += error * dt

        # D: how fast is the error changing? (0 on the very first step)
        if self.previous_error is None:
            derivative = 0.0
        else:
            derivative = (error - self.previous_error) / dt
        self.previous_error = error

        p_term = self.kp * error
        i_term = self.ki * self.integral
        d_term = self.kd * derivative
        return p_term + i_term + d_term


class BangBangController(Controller):
    """
    The simplest possible controller: full power towards the target, nothing in between.
    (Like a thermostat that is either fully ON or fully OFF.)
    Try it to see why we want something smarter!
    """

    def __init__(self, torque=10.0):
        self.torque = torque
        self.name = f"Bang-bang (+/-{torque} N m)"

    def compute_torque(self, angle, angular_velocity, target, dt):
        if angle < target:
            return self.torque
        else:
            return -self.torque


class MyController(Controller):
    """
    TEMPLATE: copy this class (or just fill it in) to try out your own idea.

    Ideas to try:
      - PD + gravity compensation: add the torque needed to hold the arm up,
        0.5 * m * g * L * cos(angle), on top of a PD controller
      - Limit how big the integral can get (anti-windup)
      - Use -angular_velocity instead of the derivative of the error for the D term
      - Something completely different!
    """

    def __init__(self):
        self.name = "My controller"
        self.reset()

    def reset(self):
        # Set up anything your controller needs to remember between time steps
        pass

    def compute_torque(self, angle, angular_velocity, target, dt):
        error = target - angle

        # ---- Write your control law here ----
        torque = 0.0
        # --------------------------------------

        return torque
