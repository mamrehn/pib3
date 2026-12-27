# Quick Start

## Install

```bash
pip install "pib3 @ git+https://github.com/mamrehn/pib3.git"
```

Details for Windows, Linux and macOS: [Installation](installation.md).

---

## Your First Program

Switch on "Motor current" in Cerebra, keep clear of the arms, and have the **space bar** in reach: it stops the robot (see [Safety](safety.md)).

```python
from pib3 import Joint, Robot

with Robot(host="172.26.34.149") as robot:        # the address of your pib
    robot.default_speed = 45                      # slowly, for the first time
    robot.set_joint(Joint.TURN_HEAD, 70)          # 0 = left, 50 = middle, 100 = right
    robot.set_joint(Joint.TURN_HEAD, 50)
    print("elbow:", robot.get_joint(Joint.ELBOW_LEFT), "%")
```

Nothing moves, or no connection? This prints what is wrong and what to do:

```python
from pib3 import Robot

with Robot(host="172.26.34.149") as robot:
    robot.diagnose()
```

---

## The Same Program in Webots

Use `pib3.Webots()` instead of `Robot(...)`. Webots starts the program itself, as the *controller* of the simulated pib; `python my_program.py` in a terminal does not work. [Webots](../api/backends/webots.md) shows how to set up a project.

```python
import pib3
from pib3 import Joint

with pib3.Webots() as sim:
    sim.set_joint(Joint.TURN_HEAD, 70)
    sim.sleep(1)                                  # simulated time, not time.sleep()
    sim.go_home()
```

---

## See

```python
from pib3 import AIModel, Robot

with Robot(host="172.26.34.149") as robot:
    robot.camera.get_frame().save("what_pib_sees.jpg")

    robot.ai.set_model(AIModel.YOLO26S)
    for thing in robot.ai.get_detections(latest_only=True):
        print(f"{thing.label}: {thing.confidence:.0%}")
```

More: [Camera, AI & IMU](../tutorials/camera-ai-imu.md).

---

## Speak and Listen

```python
from pib3 import Robot, save_audio_file

with Robot(host="172.26.34.149") as robot:
    robot.speak("Hallo, ich bin pib!")            # German is the default voice
    recording = robot.record_audio(duration=3)
    save_audio_file("what_pib_hears.wav", recording)
```

More: [Audio System](../api/audio.md).

---

## Draw

pib3 turns a picture (dark lines on white) into movements of the arm:

```python
import pib3

trajectory = pib3.generate_trajectory("my_drawing.png")
trajectory.to_json("my_drawing.json")
print(trajectory)
```

Watch the drawing in Webots first, then let the real arm draw it:

```python
import pib3

with pib3.Robot(host="172.26.34.149") as robot:   # in Webots: pib3.Webots()
    robot.run_trajectory("my_drawing.json")
```

More: [Image to Trajectory](../tutorials/image-to-trajectory.md).

---

## Joint Names

Type `Joint.` in your editor to see them all.

| Group | Joints |
|-------|--------|
| `head` | `TURN_HEAD`, `TILT_HEAD` |
| `left_arm` | `SHOULDER_VERTICAL_LEFT`, `SHOULDER_HORIZONTAL_LEFT`, `UPPER_ARM_LEFT_ROTATION`, `ELBOW_LEFT`, `LOWER_ARM_LEFT_ROTATION`, `WRIST_LEFT` |
| `left_hand` | `THUMB_LEFT_OPPOSITION`, `THUMB_LEFT_STRETCH`, `INDEX_LEFT`, `MIDDLE_LEFT`, `RING_LEFT`, `PINKY_LEFT` |
| `right_arm`, `right_hand` | the same with `RIGHT` |

---

**Next:** [Controlling the Robot](../tutorials/controlling-robot.md) | [Camera, AI & IMU](../tutorials/camera-ai-imu.md) | [Calibration](calibration.md) | [Audio System](../api/audio.md)
