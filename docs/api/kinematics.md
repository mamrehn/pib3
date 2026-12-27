# Kinematics

Which angles bring the hand to a place, and where is the hand now?

| You want to | Use |
|-------------|-----|
| move the hand to a place | [`robot.move_hand()`](backends/base.md#pib3.backends.base.RobotBackend.move_hand) |
| know where the hand is | [`robot.get_hand_position()`](backends/base.md#pib3.backends.base.RobotBackend.get_hand_position) |
| ask whether a place is within reach, without a robot | [`solve_ik()`](#is-a-place-within-reach) |
| turn angles into a place, without a robot | [`forward_kinematics()`](#from-angles-to-a-place) |

Places are `[x, y, z]` in **millimetres** from the middle of pib's torso.
**x counts backwards**: a place in front of pib has a negative x. y counts to
pib's right, z up. A picture of that is on the page
[Coordinate Systems](../architecture/coordinates.md#around-the-robot-the-torso-frame).

## Move the hand

```python
from pib3 import Robot, Joint

with Robot(host="172.26.34.149") as robot:            # the same with pib3.Webots()
    robot.set_joint(Joint.INDEX_LEFT, 100)            # stretch the index finger
    robot.move_hand("left", [-350, -200, 400], speed=30)
    print(robot.get_hand_position("left"))
```

This does the same in Webots and on the real robot, although their motors count
[in different directions](#the-direction-of-the-motors).

!!! warning "The arm takes the direct way"
    pib3 keeps the arm out of pib's own torso and head. It does not know the
    other arm, the table or people. Begin with `speed=20`, and keep clear.

If the hand cannot get there, the arm stays where it is and you get a
`ValueError` with the reason.

[`examples/hand_positions.py`](https://github.com/mamrehn/pib3/blob/main/examples/hand_positions.py)
is a small program for trying places out.

## Is a place within reach?

`solve_ik()` answers without moving anything. No robot is needed:

```python
from pib3 import solve_ik

solution = solve_ik("left", [-350, -200, 400])
if solution:
    for joint, degrees in solution.angles.items():
        print(f"{joint:28} {degrees:6.1f}")
else:
    print(solution.reason)
```

```text
shoulder_vertical_left        -90.0
shoulder_horizontal_left       17.8
upper_arm_left_rotation         1.1
elbow_left                     71.0
lower_arm_left_rotation         8.6
wrist_left                    -30.0
```

These are angles of the [arm model](#the-direction-of-the-motors), not yet those
of the motors.

`reason` is a sentence such as `out of the left arm's reach: 296 mm are missing`
or `the arm would have to go through pib's body`.

This prints a map of the places that the left fingertip reaches at the height of
40 cm:

```python
from pib3 import solve_ik

for x in range(-600, 51, 50):                   # from far away up to pib
    row = [solve_ik("left", [x, y, 400]) for y in range(-650, 251, 50)]
    print(f"{x:5}", *("#" if place else "." for place in row))
```

```text
 -600 . . . . . # # # # # # # # . . . . . .
 -550 . . . # # # # # # # # # # # # . . . .
 -500 . # # # # # # # # # # # # # # # . . .
 -450 # # # # # # # # # # # # # # # # # . .
 -400 # # # # # # # # # # # # # # # # # . .
 -350 # # # # # # # # # # # # # # # # # # .
 -300 # # # # # # # # # # # # # # # # # # .
 -250 # # # # # # # # . . # # # # # # # # .
 -200 # # # # # # . . . . . . # # # # # # .
 -150 # # # # # . . . . . . . . # # # # # .
 -100 # # # # . . . . . . . . . . . . . . .
  -50 # # # # . . . . . . . . . . . . . . .
    0 # # # . . . . . . . . . . . . . . . .
   50 # # # # . . . . . . . . . . . . . . .
```

The gap in the middle is close to the shoulder, where the arm would have to fold
up more than its joints allow.

## Where the finger points

Many arm poses bring the fingertip to the same place. By default pib3 takes the
most comfortable one. With `pointing` you say where the finger should point:

```python
robot.move_hand("left", [-350, -200, 600], pointing="forward")
```

Use `"forward"`, `"backward"`, `"left"`, `"right"`, `"up"`, `"down"` or a vector
such as `[-1, 0, 0.5]`. The place comes first: the finger turns as far as the arm
can there. `solution.direction` tells what that is.

## Other points of the hand

| `point` | What gets to the place |
|---------|------------------------|
| `"index_finger"` (default) | the tip of the stretched index finger |
| `"palm"` | the middle of the palm, where a held object is |
| `"pencil_grip"` | the tip of a pencil in the fist, below the little finger |

`pen_length` is how far a pen stands out, in mm: beyond the fingertip if it is
fixed to the index finger, or out of the fist (50 without a value).

```python
from pib3 import solve_ik

solve_ik("right", [-350, 200, 400], point="palm")
solve_ik("right", [-350, 200, 400], point="pencil_grip", pen_length=80)
```

## From angles to a place

```python
from pib3 import forward_kinematics

# shoulder up/down, shoulder sideways, upper arm, elbow, forearm, wrist: in degrees
print(forward_kinematics("left", [-60, 60, 0, 45, 0, 0]).round())
```

It takes six numbers, or a dictionary with the names of the joints such as
`solution.angles`.

A [trajectory](trajectory.md) does the same for a whole movement:
`trajectory.hand_path()`.

## The direction of the motors

`solve_ik` and `forward_kinematics` compute with the arm model of pib's
developers. The motors of a robot can count the other way round:

| | Shoulders, upper arm, wrist | Elbow, forearm |
|---|---|---|
| Webots | the other way than the model | like the model |
| Real robot | like the model; one shoulder joint of a robot may differ | like the model |

`robot.move_hand()`, `robot.get_hand_position()` and `robot.run_trajectory()`
convert that by themselves. For the real robot, pib3 looks at its stored rest
pose: the arms hang in it, and that shows which way each shoulder counts.
`robot.diagnose()` prints the result.

If you want to pass the angles of a solution to `set_joints()` in Webots, turn
them round yourself:

```python
from pib3 import Webots, solve_ik
from pib3.kinematics import WEBOTS_MIRRORED_JOINTS

solution = solve_ik("left", [-350, -200, 400])
with Webots() as sim:
    sim.set_joints({joint: -angle if joint in WEBOTS_MIRRORED_JOINTS else angle
                    for joint, angle in solution.angles.items()}, unit="deg")
```

## Validating inverse kinematics

`verify_ik()` is the short form of `solve_ik()` and has been in pib3 for longer.
It returns three values:

```python
from pib3 import verify_ik

angles, error_mm, reached = verify_ik("left", [-350, -200, 400])
print(reached)      # True
print(error_mm)     # how far the hand would be from the place, in mm
print(angles)       # six angles in degrees, None if the place is out of reach
```

To ask for the same point of the hand as `pib_sdk.kinematics.ik` does, add
`tool_offset=(0, 0, 0)`.

## From the camera to the torso

`camera_to_base()` turns a place that the camera sees into one for `move_hand()`,
**as long as the head looks straight ahead**:

```python
from pib3.kinematics import camera_to_base

# 10 cm to pib's left of the camera's axis, 5 cm below it, 40 cm away
place = camera_to_base([100, -50, 400])
print(place)                                  # [-491.  -100.   593.6]
```

The camera frame is that of the pib SDK: x to pib's **left**, y **up**, z forward,
in mm. In an image x grows to the right and y downwards, so change both signs if
you start from pixels. `base_to_camera()` is the way back.

## How it is computed

- The arm is a [Denavit-Hartenberg model](https://en.wikipedia.org/wiki/Denavit%E2%80%93Hartenberg_parameters)
  with six joints; its numbers come from the pib SDK. Where the fingertip, the
  palm and the pencil are was measured at pib's 3D model, and checked in Webots:
  the hand arrives within 1 mm.
- The solver starts from the best of 20 000 arm poses and improves them step by
  step (Newton's method). Joints stay within their limits, forearm and hand stay
  out of the body.
- Of all solutions it takes the one closest to a comfortable pose, or to where
  the arm is now. The same question always gets the same answer.
- One place takes about 10 ms, and 40 ms if it is out of reach.

## The arms in the Robotics Toolbox

`pib3.dh_model` has the arms as models for Peter Corke's
[Robotics Toolbox for Python](https://github.com/petercorke/robotics-toolbox-python),
for plots, Jacobians or solvers of your own. pib3 does not need it. It is an
extra of about 340 MB:

```bash
pip install "pib3[toolbox] @ git+https://github.com/mamrehn/pib3.git"
```

```python
from pib3.dh_model import PibLeft
from spatialmath import SE3

arm = PibLeft()                         # PibRight() is the other one
print(arm)                              # its Denavit-Hartenberg parameters

hand = arm.fkine([0, 0, 0, 0, 0, 0])    # six angles in radians
print(hand.t)                           # mm in the torso frame

solution = arm.ikine_LM(SE3(-350, -200, 400), mask=[1, 1, 1, 0, 0, 0])
```

| Pose | |
|------|---|
| `arm.qz` | all angles 0 |
| `arm.q_observe` | the hand in front of the chest |
| `arm.q_rest` | the arm hangs beside the body |

These models end in the middle of the hand, not at the fingertip, and their
solver knows neither pib's body nor the motors of Webots.
`get_dh_robot(arm, tool_offset)` returns a model with another tool (in meters).

---

## Reference

::: pib3.kinematics.solve_ik

::: pib3.kinematics.IKSolution

::: pib3.kinematics.forward_kinematics

::: pib3.trajectory.verify_ik

::: pib3.kinematics.camera_to_base

::: pib3.kinematics.base_to_camera

::: pib3.kinematics.hand_tool

::: pib3.kinematics.Tool

## See also

- [Trajectory Generation](trajectory.md): the hand along a whole drawing
- [Coordinate Systems](../architecture/coordinates.md): how places are counted
