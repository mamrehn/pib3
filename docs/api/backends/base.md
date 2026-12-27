# Base Backend

`Robot` (the real robot) and `Webots` (the simulation) share the methods on this
page. A program written for one runs on the other:

```python
import pib3
from pib3 import Joint

# in the simulation: with pib3.Webots() as robot:
with pib3.Robot(host="172.26.34.149") as robot:
    robot.set_joint(Joint.TURN_HEAD, 80.0)
    print(robot.get_joint(Joint.TURN_HEAD))
    robot.go_home()
```

What only one of them has is on its own page: [Real Robot](robot.md),
[Webots Simulation](webots.md).

---

## Connecting

::: pib3.backends.base.RobotBackend.connect
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.disconnect
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.is_connected
    options:
      heading_level: 3
      show_source: false

!!! note "Without a connection"
    Moving or reading joints before `connect()` raises a `ConnectionError` that
    says so. If the connection to a real robot is lost while the program runs,
    pib3 logs it once and tries to reconnect; until then commands return
    `False` and readings `None`.

!!! tip "Something does not work?"
    `robot.diagnose()` checks what usually goes wrong, on the
    [robot](robot.md#pib3.backends.robot.RealRobotBackend.diagnose) and in
    [Webots](webots.md#pib3.backends.webots.WebotsBackend.diagnose), and prints
    what to do about it.

---

## Moving joints

A joint is named by the [`Joint` enum](../types.md#joint-enum), which editors
complete, or by its motor name (`"elbow_left"`). A misspelt name raises a
`ValueError` with a suggestion.

| `unit=` | Meaning |
|---------|---------|
| `"percent"` (default) | 0 to 100 of the joint's calibrated range |
| `"deg"` | degrees |
| `"rad"` | radians |

More on units: [Unit Conventions](../../architecture/units.md).

- **Waiting:** a command returns when the joint has arrived. With
  `async_=True` it returns at once, for loops and for several movements at the
  same time.
- **Speed:** degrees per second; without `speed=` it is `robot.default_speed`
  (150 deg/s).
- **Limits:** a target outside a joint's range is clamped to the limit, with a
  hint the first time. A waiting command then returns `False`.

::: pib3.backends.base.RobotBackend.set_joint
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.set_joints
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.set_joints_pose
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.set_joints_sequence
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.default_speed
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.go_home
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.home_percent
    options:
      heading_level: 3
      show_source: false

??? info "Where the rest pose comes from"
    The rest pose is not 0 degrees: in pib's arm model the arms then point
    sideways, with the forearms raised. Cerebra calls that pose `Calibration`.

    - **Real robot:** the pose `Startup/Resting` in Cerebra. pib also moves
      there by itself when its motor current is switched on. Edit that pose if
      your robot needs another one. A robot without it moves to 0 degrees, and
      pib3 says so.
    - **Webots:** `WebotsBackend.HOME_POSE_RAD`, arms straight down.

    | Joint in Webots | left | right |
    |---|---|---|
    | `shoulder_vertical_*` | +90° | −90° |
    | `shoulder_horizontal_*` | −90° | +90° |
    | `elbow_*` | −45° | −45° |
    | all others | 0° | 0° |

---

## Moving the hand to a place

Instead of angles you can say where the hand shall be, in millimetres. The same
call does the same in Webots and on the real robot, although some of their arm
joints count in opposite directions. What the numbers mean, and how far the arms
reach, is on the page [Kinematics](../kinematics.md).

::: pib3.backends.base.RobotBackend.move_hand
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.get_hand_position
    options:
      heading_level: 3
      show_source: false

---

## Reading joints

::: pib3.backends.base.RobotBackend.get_joint
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.get_joints
    options:
      heading_level: 3
      show_source: false

The real robot's servos do not report their position. pib3 reads the position
the servo is being *told* to be in right now; a blocked joint therefore still
reads as "arrived". In Webots the reading is the simulated joint's sensor.

---

## Waiting and loops

::: pib3.backends.base.RobotBackend.sleep
    options:
      heading_level: 3
      show_source: false

`robot.sleep()` is also the simplest loop for a program that reacts to
something. It works on the robot and in Webots, and ends by itself on an
emergency stop:

```python
robot.ai.set_model(AIModel.YOLO26S)
while robot.sleep(0.05):
    for person in robot.ai.get_detections(latest_only=True):
        print(person.label, person.bbox.center)
```

---

## Trajectories

::: pib3.backends.base.RobotBackend.run_trajectory
    options:
      heading_level: 3
      show_source: false

---

## Emergency Stop

See the [Safety page](../../getting-started/safety.md) for the classroom view.
In short: the stop **latches**, freezes the motors where they are, and every
later motion command raises `EmergencyStopError` until `resume()`. It arms
itself with a program's **first motion command**; a program that only reads the
camera never arms it. On the real robot one stop latches **every** pib3 program
connected to that robot.

A program that has moved the robot and ends with an exception or Ctrl+C inside
`with Robot(...)` freezes the motors as well; a normal end lets the last moves
finish.

::: pib3.backends.base.RobotBackend.stop
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.resume
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.stopped
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.stop_reason
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.estop_armed
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.enable_estop_key
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.disable_estop_key
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.estop_keys
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.show_stop_button
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.hide_stop_button
    options:
      heading_level: 3
      show_source: false

### Ctrl+C

While a program drives the real robot, Ctrl+C first freezes the motors and then
raises the usual `KeyboardInterrupt`. That works on every system without any
permission.

---

## Sound

The [Audio System](../audio.md) page explains outputs, voices and recording.

::: pib3.backends.base.RobotBackend.speak
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.play_audio
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.play_file
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.stop_audio
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.set_volume
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.record_audio
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.record_to_file
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.set_audio_output
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.set_audio_input
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.default_audio_output
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.default_audio_input
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.get_audio_output_devices
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.get_audio_input_devices
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.set_audio_output_device
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.set_audio_input_device
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.get_current_audio_output_device
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.base.RobotBackend.get_current_audio_input_device
    options:
      heading_level: 3
      show_source: false

---

## Groups of joints

Where pib3 accepts several joints (`set_joints()`, `get_joints()`, on the robot
also `set_motor_settings()` and others), it also takes the name of a group:

| Group | Joints |
|-------|--------|
| `"head"` | 2 |
| `"left_arm"`, `"right_arm"` | 6 each |
| `"left_hand"`, `"right_hand"` | 6 each |

```python
pose = robot.get_joints("left_arm", unit="deg")

robot.set_joints({"left_hand": 0, Joint.INDEX_LEFT: 100})   # a hand that points
```

What you say about a single joint counts more than what you say about its group.

All 26 joints: [Available Joints](../types.md#available-joints).

## See Also

- [Real Robot](robot.md) - camera, AI, IMU, motor settings
- [Webots Simulation](webots.md) - the same program in the simulator
- [Safety and Emergency Stop](../../getting-started/safety.md)
