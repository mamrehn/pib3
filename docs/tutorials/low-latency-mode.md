# Direct Motor Control (Low-Latency Mode)

pib3 can send motor commands straight to the robot's servo bricklets instead of
through ROS:

```
ROS:     Python -> roslibpy -> rosbridge -> motor node -> servo bricklet    about 100-200 ms
Direct:  Python ------------------------------------------> servo bricklet    about   5-20 ms
```

**Direct control is the default.** Nothing has to be configured. Camera, AI,
sound and the emergency stop between programs use ROS in both modes.

## Quick Start

```python
from pib3 import Robot, Joint

with Robot(host="172.26.34.149") as robot:
    robot.set_joint(Joint.ELBOW_LEFT, 50.0)        # direct
    print(robot.low_latency_available)             # True if the servos were reached

with Robot(host="172.26.34.149", motor_mode="ros") as robot:
    robot.set_joint(Joint.ELBOW_LEFT, 50.0)        # through ROS
```

## Which one?

| | Direct (default) | ROS |
|---|---|---|
| Delay | short enough for control loops | too long for quick reactions |
| Speed | `speed=`, else `robot.default_speed` | the speed set in Cerebra |
| Emergency stop | freezes a running movement | a running movement goes on to its end |
| Network | port 4223 (brick daemon) and 9090 | only port 9090 |

Use ROS mode where port 4223 is not reachable, for example through a tunnel that
only carries rosbridge.

If the servo bricklets cannot be reached in direct mode, pib3 says so when it
connects and moves the motors through ROS.

---

## A control loop

```python
import math
import time

from pib3 import Robot, Joint

with Robot(host="172.26.34.149") as robot:
    start = time.monotonic()
    while robot.sleep(0.05) and time.monotonic() - start < 5:   # 20 times a second
        t = time.monotonic() - start
        elbow = 50 + 20 * math.sin(math.pi * t)
        robot.set_joint(Joint.ELBOW_LEFT, elbow, async_=True)
```

- `async_=True` matters: without it every command waits until the joint has
  arrived, and the loop runs in jerks.
- `robot.sleep()` returns `False` after an emergency stop, which ends the loop.
- Reading in a loop is quick, too: `robot.get_joint(Joint.ELBOW_LEFT)` asks the
  bricklet directly.

!!! note "What a reading means"
    pib's servos do not report where they are. `get_joint()` returns where the
    bricklet is telling the servo to be **right now**: during a movement that is
    a point on the way, not the target. A joint that is blocked or without power
    therefore still reads as "arrived".

---

## Speed and ramp

A joint speeds up, moves with its speed, and brakes in time to stop at the
target. In direct mode each command sets the speed:

```python
robot.set_joint(Joint.TURN_HEAD, 80.0, speed=30)     # this movement: 30 deg/s
robot.default_speed = 60                             # all without speed=
```

How quickly it speeds up and brakes (150 °/s² by default) applies to all joints:

```python
# 80 deg/s²
robot.configure_all_servo_channels(acceleration=8000, deceleration=8000)
```

pib3 changes these values only for the joints a program moves, and gives them
their values from Cerebra back when it disconnects. A second program that moves
other joints is not affected.

Pulse widths and the angle range of a servo can be changed with
[`configure_servo_channel()`](../api/backends/robot.md#default-motion-config).
A pulse width a servo is not made for can drive it against its stop.

---

## How pib3 finds the servos

When it connects, pib3 asks the robot for its motor table
(`http://<robot>:5000/motor`, the one Cerebra edits): the bricklet and pin of
every motor, whether it turns the other way round, and its range. If the robot
does not answer that, pib3 looks for its three servo bricklets and assumes pib's
standard wiring.

For a robot with a wiring of its own, name the pins yourself. Motors you do not
name keep the pin pib3 has found:

```python
with Robot(host="172.26.34.149") as robot:
    print(robot.discover_servo_bricklets())   # e.g. ['2cPm', '2cPQ', '2cPP']
    robot.configure_motor_mapping({"elbow_left": ("2cPQ", 8)})
```

`build_motor_mapping(right_arm, shoulders_and_head, left_arm)` makes the table
for a robot with the standard wiring and other bricklets. `PIB_SERVO_CHANNELS`
shows that wiring: `PIB_SERVO_CHANNELS["elbow_left"]` is `(3, 8)`, pin 8 of the
third bricklet.

### All settings

```python
from pib3 import LowLatencyConfig, Robot

robot = Robot(
    host="172.26.34.149",
    low_latency=LowLatencyConfig(tinkerforge_port=4223, command_timeout=1.0),
)
```

See [`LowLatencyConfig`](../api/config.md#lowlatencyconfig).

### Switching while the program runs

```python
robot.low_latency_enabled = False      # from now on through ROS
robot.low_latency_enabled = True       # RuntimeError if the servos are out of reach
```

---

## Troubleshooting

`robot.diagnose()` checks all of this and says what to do.

| What happens | Why | What helps |
|---|---|---|
| `low_latency_available` is `False` | port 4223 is not reachable, or bricklets are missing | the warning from `connect()` names the reason |
| Joints do not move | the servos have no power | switch on "Motor current" in Cerebra |
| The wrong joint moves | the wiring differs from the robot's motor table | correct it in Cerebra, or `configure_motor_mapping()` |
| Movements in a loop are jerky | every command waits | `async_=True` |
| `speed=` has no effect | ROS mode | `motor_mode="direct"` |
