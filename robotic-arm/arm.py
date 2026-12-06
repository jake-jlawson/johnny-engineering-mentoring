"""
The physics of our simplified robotic arm (straight from the whiteboard).

    The arm is a uniform rod of mass m and length L, pinned at one end
    by a motor sitting on top of a post.

    theta = angle of the arm measured UP from the horizontal (radians)

    Newton's 2nd law for rotation:      sum of torques = I * alpha

        I * d2theta/dt2 = T_motor  -  (1/2) * m * g * L * cos(theta)
                          ^^^^^^^     ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
                          what we      gravity acts at the centre of
                          control      the rod (L/2 from the pivot)

        I = (1/3) * m * L^2            (rod rotated about its end)
"""

import math


class RobotArm:
    def __init__(self, mass=1.0, length=1.0, post_height=0.2, max_torque=10.0, friction=0.0):
        self.mass = mass                # kg
        self.length = length            # m
        self.post_height = post_height  # m  (height of the motor above the ground)
        self.max_torque = max_torque    # N m  (a real motor can only push so hard)
        self.friction = friction        # N m per (rad/s). 0 = exactly the whiteboard model
        self.gravity = 9.81             # m/s^2

        # Moment of inertia of a rod about its end: I = (1/3) m L^2
        self.inertia = (1 / 3) * mass * length ** 2

        # The arm can't go through the floor. Lying flat on the ground the
        # tip touches the floor, so sin(angle) = -post_height / length.
        self.lowest_angle = -math.asin(post_height / length)
        self.highest_angle = math.pi - self.lowest_angle  # lying on the floor on the other side

        self.reset()

    def reset(self):
        """Put the arm back resting on the ground, not moving."""
        self.angle = self.lowest_angle  # theta (rad)
        self.angular_velocity = 0.0     # omega = d(theta)/dt (rad/s)
        self.motor_torque = 0.0         # the torque actually applied last step (N m)
        self.time = 0.0                 # s

    def gravity_torque(self):
        """Torque from gravity about the pivot: (1/2) m g L cos(theta)."""
        return 0.5 * self.mass * self.gravity * self.length * math.cos(self.angle)

    def step(self, requested_torque, dt):
        """Move the simulation forward by a small time step dt (seconds)."""
        # 1) The motor can't produce more than its maximum torque
        self.motor_torque = max(-self.max_torque, min(self.max_torque, requested_torque))

        # 2) Sum of torques = I * alpha   ->   alpha = (sum of torques) / I
        total_torque = self.motor_torque - self.gravity_torque() - self.friction * self.angular_velocity
        angular_acceleration = total_torque / self.inertia

        # 3) Update velocity, then angle (semi-implicit Euler integration)
        self.angular_velocity += angular_acceleration * dt
        self.angle += self.angular_velocity * dt
        self.time += dt

        # 4) The floor stops the arm
        if self.angle < self.lowest_angle:
            self.angle = self.lowest_angle
            self.angular_velocity = max(0.0, self.angular_velocity)
        if self.angle > self.highest_angle:
            self.angle = self.highest_angle
            self.angular_velocity = min(0.0, self.angular_velocity)

    def tip_position(self):
        """(x, y) of the end of the arm, with the pivot at (0, 0)."""
        return self.length * math.cos(self.angle), self.length * math.sin(self.angle)
