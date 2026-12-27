# Unit Conventions

How pib3 counts the angle of a joint.

| Unit | How to ask for it | Good for |
|------|-------------------|----------|
| percent | the default | most programs: 0 and 100 are the ends of the joint's range |
| degrees | `unit="deg"` | exact angles, `speed` (always degrees per second) |
| radians | `unit="rad"` | formulas, trajectories |

```python
from pib3 import Robot, Joint

with Robot() as robot:
    robot.set_joint(Joint.ELBOW_LEFT, 50)                 # percent
    robot.set_joint(Joint.ELBOW_LEFT, 22.5, unit="deg")   # the same place
    print(robot.get_joint(Joint.ELBOW_LEFT, unit="rad"))  # 0.39
```

## Percent

- **0**: one end of the joint's range (fingers closed, head far left, elbow
  stretched as far as it goes)
- **50**: the middle
- **100**: the other end (fingers open, head far right, elbow bent)

| Joint | 0 % | 50 % | 100 % |
|-------|-----|------|-------|
| Head, shoulders, upper arm, forearm, wrist | -90° | 0° | 90° |
| Head up and down | -45° | 0° | 45° |
| Elbow | -45° | 22.5° | 90° |
| Fingers on the real robot | -90° | 0° | 90° |
| Fingers in Webots | 90° | 45° | 0° |

```python
def percent_to_angle(percent, at_0, at_100):
    return at_0 + percent / 100 * (at_100 - at_0)
```

!!! note "What 0 and 100 mean on your robot"
    pib3 ships the ranges that the robot's own software uses. A robot whose
    joints reach less far can be [calibrated](../getting-started/calibration.md).
    `load_joint_limits("joint_limits_robot.yaml")` from `pib3.backends.base`
    returns the ranges in use, in radians.

## The direction of the joints

Webots and the real robot agree on head, elbows, forearms and, in percent, on
the fingers. They do **not** agree on these joints:

| Joint | In Webots | Real robot |
|-------|-----------|------------|
| `SHOULDER_VERTICAL`, `SHOULDER_HORIZONTAL`, `UPPER_ARM_ROTATION`, `WRIST` | turns one way | turns the other way for the same number |

The Webots model and the arm model of pib's developers simply chose different
directions, and "invert" in Cerebra's motor settings can turn round each joint
once more. pib3 does not hide that: `set_joint()` passes your number to the motor,
on both.

So a gesture with the arms that looks right in Webots can go backwards or
downwards on the real robot. There are two ways around that:

- Say *where the hand* shall be:
  [`robot.move_hand()`](../api/kinematics.md#move-the-hand) does the same on both,
  and so do [drawings](../tutorials/image-to-trajectory.md).
- Find the angles at the robot that will perform the gesture. Start slowly
  (`speed=20`).

A [trajectory](../api/trajectory.md#whose-angles-are-they) says in its
`coordinate_frame` whose angles it holds.

## What the motors get

You see these numbers only if you read ROS messages or the robot's database:

| | Unit | 90° is |
|---|------|--------|
| Webots motors | radians | 1.571 |
| Real robot (ROS, servo bricklets) | centidegrees, 1/100 degree | 9000 |

```python
import math

centidegrees = round(math.degrees(1.25) * 100)      # 7162
```
