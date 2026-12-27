# Controlling the Robot

Move pib's head, arms and hands from a Python program.

## Objectives

By the end of this tutorial, you will:

- Connect to a real pib and know how to stop it
- Move joints in percent, degrees or radians, fast and slowly
- Wait for a movement, or go on while the joint moves
- Save a pose and return to it
- Open and close the hands, and play a saved trajectory

## Prerequisites

- pib3 installed: `pip install "pib3 @ git+https://github.com/mamrehn/pib3.git"`
- A pib in the same network, with "Motor current" switched on in Cerebra (the bar at the right)
- [Safety](../getting-started/safety.md) read: the **space bar** stops the robot

No robot at hand? Everything here also works in [Webots](../api/backends/webots.md), with `pib3.Webots()` instead of `Robot(...)`.

---

## Connecting

```python
from pib3 import Robot

with Robot(host="172.26.34.149") as robot:
    print(f"Connected: {robot.is_connected}")
```

Put in the address of your robot. The `with` block disconnects at its end, even if the program fails.

If you set the environment variable `PIB3_HOST` to the address, `Robot()` without an argument is enough, and the same program runs with every robot.

If something does not work, `robot.diagnose()` checks the connection, the motor current, the emergency stop, the camera and the AI models, and prints what to do.

---

## Moving a Joint

```python
from pib3 import Joint, Robot

with Robot(host="172.26.34.149") as robot:
    robot.set_joint(Joint.TURN_HEAD, 70)               # percent of its range
    robot.set_joint(Joint.TURN_HEAD, -30, unit="deg")  # degrees
    robot.set_joint(Joint.TURN_HEAD, 0.0, unit="rad")  # radians
```

Type `Joint.` and your editor lists all 26 joints; see [the table](../api/types.md#joint-enum).

Percent is the default unit: 0 is one end of the joint's range, 100 the other, 50 the middle. For the head, 0 is far left and 100 far right. For the fingers, 0 is closed and 100 open. A value outside the range is limited to it.

### Slowly, Please

`speed` is given in degrees per second. Without it a joint moves at 150, which looks fast on a real arm. For a first try, slow down the whole program:

```python
robot.default_speed = 45                          # for every movement from here on
robot.set_joint(Joint.ELBOW_LEFT, 70, speed=20)   # only for this one
```

### Waiting or Not

`set_joint` waits until the joint has arrived and returns `True`. It returns `False` if the joint does not get there in time.

```python
if not robot.set_joint(Joint.ELBOW_LEFT, 70):
    print("The elbow did not arrive.")

robot.set_joint(Joint.ELBOW_LEFT, 50, async_=True)     # only send, then go on
robot.sleep(0.5)                                       # wait a moment
```

pib3 computes how long the movement takes at its speed, so you need no `timeout`. Use `async_=True` where the program has to go on meanwhile, for example in a loop that watches the camera. `robot.sleep()` waits like `time.sleep()`, but an emergency stop ends it.

!!! note "What `True` means"
    pib's servos do not report where they are. `True` says that the servo
    controller has finished the movement. A blocked joint looks the same.

### Several Joints Together

```python
robot.set_joints({
    Joint.SHOULDER_VERTICAL_LEFT: 40,
    Joint.ELBOW_LEFT: 60,
    Joint.WRIST_LEFT: 50,
})
```

### Back to the Rest Pose

```python
robot.go_home()   # slowly: 10 degrees per second
```

The arms hang down and the head looks straight ahead afterwards.

---

## Reading Positions

```python
percent = robot.get_joint(Joint.ELBOW_LEFT)
degrees = robot.get_joint(Joint.ELBOW_LEFT, unit="deg")

arm = robot.get_joints("left_arm")   # a group: {"elbow_left": 50.0, ...}
some = robot.get_joints([Joint.ELBOW_LEFT, Joint.WRIST_LEFT])
everything = robot.get_joints()
```

The groups are `head`, `left_arm`, `left_hand`, `right_arm` and `right_hand`. `set_joints()` knows them, too.

---

## Saving and Restoring a Pose

```python
import json
from pib3 import Robot

with Robot(host="172.26.34.149") as robot:
    with open("pose.json", "w", encoding="utf-8") as file:
        json.dump(robot.get_joints(), file)
```

Later, in another program:

```python
import json
from pib3 import Robot

with Robot(host="172.26.34.149") as robot:
    with open("pose.json", encoding="utf-8") as file:
        robot.set_joints(json.load(file), speed=30)
```

---

## Hands

```python
from pib3 import HandPose, Joint, Robot

with Robot(host="172.26.34.149") as robot:
    robot.set_joints_pose(HandPose.LEFT_CLOSED)
    robot.set_joints_pose(HandPose.LEFT_OPEN)
    robot.set_joints({"left_hand": 50})                          # half closed
    robot.set_joints({"left_hand": 0, Joint.INDEX_LEFT: 100})    # point at something
```

---

## Playing a Trajectory

A trajectory is a list of poses that the arm runs through, for example a drawing (see [Image to Trajectory](image-to-trajectory.md)).

```python
from pib3 import Robot, Trajectory

trajectory = Trajectory.from_json("my_drawing.json")

def show(done, total):
    print(f"\r{done} of {total}", end="")

with Robot(host="172.26.34.149") as robot:
    finished = robot.run_trajectory(trajectory, rate_hz=20, progress_callback=show)
    print("\nfinished" if finished else "\nstopped")
```

The arm first moves slowly to the first pose and then plays 20 poses per second. Watch a new trajectory in Webots before the real arm plays it.

---

## Complete Example: Greeting

```python
import pib3
from pib3 import Joint, Robot


def greet(robot):
    robot.set_joint(Joint.TURN_HEAD, 60, async_=True)
    robot.speak("Hallo, ich bin pib!", block=False)
    for percent in (70, 40, 70, 50):                    # wave with the forearm
        robot.set_joint(Joint.ELBOW_LEFT, percent, speed=90)
    robot.set_joint(Joint.TURN_HEAD, 50)


with Robot(host="172.26.34.149") as robot:
    robot.default_speed = 60
    try:
        greet(robot)
    except pib3.EmergencyStopError:
        print("Stopped. Check the robot, then start the program again.")
```

[`examples/basic_joint_control.py`](https://github.com/mamrehn/pib3/blob/main/examples/basic_joint_control.py) shows more movements.

---

## Troubleshooting

Start with `robot.diagnose()`.

| Problem | What to do |
|---------|----------|
| "Cannot reach the robot" | The message says whether the address, the network or the robot is the reason. A robot that was just switched on needs a few minutes |
| No joint moves | Switch on "Motor current" in Cerebra. Keep clear: pib moves into its start pose then |
| One joint does not move | Is it switched on in Cerebra's motor settings? |
| A joint moves the wrong way or stops too early | Check "invert" and the range of this motor in Cerebra; pib3 uses the same settings |
| 0 and 100 percent are not where you expect them | [Calibrate](../getting-started/calibration.md) this joint |
| `EmergencyStopError` | The emergency stop was triggered. Check the robot and start the program again, or call `robot.resume()` |

---

## Next Steps

- [Camera, AI & IMU](camera-ai-imu.md) - React to what pib sees
- [Low-Latency Motor Control](low-latency-mode.md) - How commands reach the motors
- [Real Robot](../api/backends/robot.md) - All functions
