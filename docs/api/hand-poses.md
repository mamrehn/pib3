# Hand Poses

Control individual finger joints for hand gestures and poses.

## Overview

The PIB robot has 12 finger joints (6 per hand). All values are in percent where **0% = bent/closed** and **100% = stretched/open**.

## HandPose Enum

The `HandPose` enum provides preset poses for quick hand control. Use `set_joints_pose()` to apply one:

```python
from pib3 import HandPose, Joint, Robot

with Robot(host="172.26.34.149") as robot:
    # Preset poses
    robot.set_joints_pose(HandPose.LEFT_OPEN)      # Open left hand
    robot.set_joints_pose(HandPose.LEFT_CLOSED)    # Close left hand
    robot.set_joints_pose(HandPose.RIGHT_OPEN)     # Open right hand
    robot.set_joints_pose(HandPose.RIGHT_CLOSED)   # Close right hand

    # Anything in between: name the hand
    robot.set_joints({"left_hand": 50, "right_hand": 75})           # half and a quarter closed
    robot.set_joints({"left_hand": 0, Joint.INDEX_LEFT: 100})       # point at something
```

!!! note "`set_joints` vs `set_joints_pose`"
    `set_joints()` takes a plain `dict` and raises `TypeError` if a
    `HandPose` is passed. Use `set_joints_pose()` for enum presets and
    `set_joints()` for custom dicts. This split keeps call sites
    self-documenting and prevents accidental type confusion.

!!! tip "`HandPose` values are immutable"
    Each enum value is wrapped in `types.MappingProxyType`, so attempts
    to mutate the shared pose dict (e.g. `HandPose.LEFT_OPEN.value["index_left_stretch"] = 0.0`)
    raise `TypeError`. This prevents a single caller from corrupting
    every later `set_joints_pose(HandPose.X)` call in the process.

## Available Poses

| Pose | Description |
|------|-------------|
| `HandPose.LEFT_OPEN` | Left hand fully open (all joints at 100%) |
| `HandPose.LEFT_CLOSED` | Left hand fully closed (all joints at 0%) |
| `HandPose.RIGHT_OPEN` | Right hand fully open (all joints at 100%) |
| `HandPose.RIGHT_CLOSED` | Right hand fully closed (all joints at 0%) |

## Joint Lists

`"left_hand"` and `"right_hand"` stand for these joints. The lists are there for
programs that go through them one by one:

| List | Contents |
|------|----------|
| `LEFT_HAND_JOINTS` | All 6 left hand joints as `Joint` enums |
| `RIGHT_HAND_JOINTS` | All 6 right hand joints as `Joint` enums |

## Available Finger Joints

### Left Hand

| Joint Enum | String Value | Description |
|------------|--------------|-------------|
| `Joint.THUMB_LEFT_OPPOSITION` | `thumb_left_opposition` | Thumb rotation |
| `Joint.THUMB_LEFT_STRETCH` | `thumb_left_stretch` | Thumb bend |
| `Joint.INDEX_LEFT` | `index_left_stretch` | Index finger bend |
| `Joint.MIDDLE_LEFT` | `middle_left_stretch` | Middle finger bend |
| `Joint.RING_LEFT` | `ring_left_stretch` | Ring finger bend |
| `Joint.PINKY_LEFT` | `pinky_left_stretch` | Pinky finger bend |

### Right Hand

| Joint Enum | String Value | Description |
|------------|--------------|-------------|
| `Joint.THUMB_RIGHT_OPPOSITION` | `thumb_right_opposition` | Thumb rotation |
| `Joint.THUMB_RIGHT_STRETCH` | `thumb_right_stretch` | Thumb bend |
| `Joint.INDEX_RIGHT` | `index_right_stretch` | Index finger bend |
| `Joint.MIDDLE_RIGHT` | `middle_right_stretch` | Middle finger bend |
| `Joint.RING_RIGHT` | `ring_right_stretch` | Ring finger bend |
| `Joint.PINKY_RIGHT` | `pinky_right_stretch` | Pinky finger bend |

## Basic Control

```python
from pib3 import Robot, Joint

with Robot(host="172.26.34.149") as robot:
    # Individual finger control
    robot.set_joint(Joint.INDEX_LEFT, 0.0)    # Fully closed/bent
    robot.set_joint(Joint.INDEX_LEFT, 100.0)  # Fully open/stretched

    # Multiple fingers at once
    robot.set_joints({
        Joint.INDEX_LEFT: 50.0,
        Joint.MIDDLE_LEFT: 50.0,
        Joint.RING_LEFT: 50.0,
        Joint.PINKY_LEFT: 50.0,
    })
```

## Custom Gestures

### Pointing Gesture

```python
from pib3 import Robot, Joint

with Robot(host="172.26.34.149") as robot:
    robot.set_joints({
        "left_hand": 0,              # The whole hand closed ...
        Joint.INDEX_LEFT: 100,       # ... but not this finger
    })
```

### Peace Sign

```python
from pib3 import Robot, Joint

with Robot(host="172.26.34.149") as robot:
    robot.set_joints({
        "left_hand": 0,
        Joint.INDEX_LEFT: 100,
        Joint.MIDDLE_LEFT: 100,
    })
```

### Thumbs Up

```python
from pib3 import Robot, Joint

with Robot(host="172.26.34.149") as robot:
    robot.set_joints({
        "left_hand": 0,
        Joint.THUMB_LEFT_OPPOSITION: 100,
        Joint.THUMB_LEFT_STRETCH: 100,
    })
```

## Animation Example

```python
from pib3 import Robot, Joint, HandPose

with Robot(host="172.26.34.149") as robot:
    # Open hand (default async_=False waits for completion)
    robot.set_joints_pose(HandPose.LEFT_OPEN)

    # Wave by moving wrist
    for _ in range(3):
        robot.set_joint(Joint.WRIST_LEFT, 30.0)
        robot.set_joint(Joint.WRIST_LEFT, 70.0)

    # Return to neutral
    robot.set_joint(Joint.WRIST_LEFT, 50.0)
```

## Mirrored Gestures

Apply the same grip to both hands:

```python
from pib3 import Robot

with Robot(host="172.26.34.149") as robot:
    grip = 50.0  # 50% closed
    robot.set_joints({"left_hand": grip, "right_hand": grip})
```
