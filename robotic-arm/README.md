# Robotic Arm Control

A simple simulation of a one-joint robotic arm: a motor on a post turns a 1 m rod.
The goal is to lift the arm from **lying on the ground** to **pointing straight up (90°)**
and keep it there.

## The model (from the whiteboard)

```
I * d²θ/dt² = T_motor − ½ m g L cos(θ)        with   I = ⅓ m L²
```

- `θ`: angle of the arm above the horizontal
- `T_motor`: the torque from the motor. This is the only thing we control (limited to ±10 N m)
- `½ m g L cos(θ)`: gravity acting at the middle of the rod

Default values: m = 1 kg, L = 1 m, motor 0.2 m above the ground. Resting on the ground means θ ≈ −11.5°.

## Files

| File | What it does |
|---|---|
| `arm.py` | `RobotArm`: the physics (the equation above) |
| `controllers.py` | `Controller` interface, `PIDController`, `BangBangController`, and a blank `MyController` template |
| `manual_control.py` | **You** are the controller: set the torque with a slider or the arrow keys |
| `run_controller.py` | Runs controllers on the arm, animates them and plots angle and torque over time |
| `drawing.py` | Draws the arm (no need to touch this) |

## Setup

```
pip install -r requirements.txt
```

## 1. Manual control

```
python manual_control.py
```

Arrow keys / slider: change torque · Space: zero torque · R: reset

Challenge: get within ±3° of 90° and hold it for 3 seconds. Things to think about:
- What do you do when the arm is far away? What about when it gets close?
- Why do you have to *reverse* the torque before you reach the top?
- Once it's up, how much torque does it need to stay there? (Look at the gravity torque line.)

## 2. Automatic control

Edit the `CONTROLLERS` list at the top of `run_controller.py` to choose the controllers and their gains, then:

```
python run_controller.py
```

All the controllers run from the same starting position. Their arms are drawn on top of each other,
and the overshoot, settling time and final error of each one are printed in the terminal.

Experiments to try:
1. **P only**: why does it swing back and forth forever? (There is no friction in this model.)
2. **PD**: what does Kd do? Find a Kd that gets there fast with no overshoot.
3. **Change `TARGET_DEGREES` to 45**: PD now stops short of the target. Why? (Hint: gravity torque at 90° vs 45°.)
4. **PID**: the I term fixes problem 3. But at 90°, why does adding Ki make things *worse*? (Look up *integral windup*.)
5. **Bang-bang**: uncomment it. Why is "full power or nothing" a bad idea?
6. **Your own controller**: fill in `MyController` in `controllers.py` and add it to the list.

## Writing a new controller

Every controller has the same interface: it is given the current state and returns a torque.

```python
class MyController(Controller):
    def __init__(self):
        self.name = "My controller"

    def reset(self):
        pass  # clear any memory before each run

    def compute_torque(self, angle, angular_velocity, target, dt):
        error = target - angle
        torque = ...  # your idea here
        return torque
```

Angles are in radians and torque is in N m. The simulation calls `compute_torque` every 1 ms.
