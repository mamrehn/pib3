# Camera, AI Detection, and IMU

See what pib sees, let its camera recognize things, and move accordingly.

## Objectives

By the end of this tutorial, you will:

- Fetch single images and live video from pib's camera
- Run AI models on the camera: objects, body pose, hands
- Turn the head toward what the camera sees
- Read the accelerometer and the gyroscope
- Run the same program in Webots

## Prerequisites

- pib3 installed: `pip install "pib3 @ git+https://github.com/mamrehn/pib3.git"`
- A pib with an OAK-D Lite camera, or Webots (see [The Same Code in Webots](#the-same-code-in-webots))
- The models in the robot's model store; for the YOLO26 models of this tutorial see the note in [AI & Camera Subsystems](../api/ai-camera-subsystems.md#aimodel-enum)

The programs below use `Robot(host="172.26.34.149")`. Put in the address of your robot, or set the environment variable `PIB3_HOST` once and write `Robot()`.

---

## Images

```python
from pib3 import Robot

with Robot(host="172.26.34.149") as robot:
    frame = robot.camera.get_frame()
    frame.save("what_pib_sees.jpg")

    image = frame.to_numpy()          # height x width x 3, colours in the order BGR (OpenCV)
    print(image.shape, f"{frame.age * 1000:.0f} ms old")
```

`get_frame()` waits up to 5 seconds for the first image and returns `None` if none comes. After that it returns the newest image at once. `get_frame(new=True)` waits for one that you have not had yet.

For live video, `frames()` hands out every new image until the stream ends:

```python
import cv2
from pib3 import Robot

with Robot(host="172.26.34.149") as robot:
    for frame in robot.camera.frames():
        cv2.imshow("pib", frame.to_numpy())
        if cv2.waitKey(1) == ord("q"):
            break
```

The robot only sends images while a program uses them. `robot.camera.configure(...)` changes what it sends:

```python
robot.camera.configure(fps=10, quality=80, resolution=(1280, 720))
```

!!! warning "Keep the image 16:9"
    The camera sends 1280×720 by default. The AI models read the same image,
    and the camera refuses to feed them one with other proportions, so use
    sizes such as 1280×720 or 640×360. A new resolution restarts the camera,
    which takes a few seconds; frame rate and quality do not.

---

## AI Models

### Recognize Things

```python
from pib3 import AIModel, Robot

with Robot(host="172.26.34.149") as robot:
    if robot.ai.set_model(AIModel.YOLO26S):
        for thing in robot.ai.get_detections(latest_only=True):
            x, y = thing.bbox.center                  # 0..1 across the image
            print(f"{thing.label}: {thing.confidence:.0%} at x={x:.2f}, y={y:.2f}")
```

`set_model` returns when the robot reports the model running, which takes a few seconds. If that fails, it returns `False`, and the log says why: usually the robot does not have the model, then the log lists those it has.

!!! warning "In a loop, always `latest_only=True`"
    Without it you get the results of **every** image since the camera started,
    up to 100. The same cup then appears a hundred times, and a program that
    takes the first one acts on the oldest image.

### Which Model

| Model | Returns | Function |
|---|---|---|
| `AIModel.YOLO26S` | 80 kinds of everyday things ("person", "cup", ...) | `get_detections()` |
| `AIModel.POSE_YOLO` | 17 points of each person's body | `get_poses()` |
| `AIModel.HAND` | 21 points of each hand, and how bent the fingers are | `get_hand_landmarks()` |

`robot.ai.available_models()` lists everything this robot offers, among it faces and QR codes; see [the table of models](../api/ai-camera-subsystems.md#aimodel-enum).

### Body Points by Name

```python
robot.ai.set_model(AIModel.POSE_YOLO)
for person in robot.ai.get_poses(latest_only=True):
    wrist, shoulder = person.right_wrist, person.right_shoulder
    if wrist.confidence > 0.5 and wrist.y < shoulder.y:         # y grows downwards
        print("the right hand is up")
```

The model always returns all 17 points. Those it cannot see it guesses, with a low `confidence`.

### Mirror a Hand

```python
from pib3 import AIModel, Robot

with Robot(host="172.26.34.149") as robot:
    robot.ai.set_model(AIModel.HAND)
    while robot.sleep(0.05):                          # until Ctrl+C or the emergency stop
        for hand in robot.ai.get_hand_landmarks(latest_only=True)[:1]:
            robot.set_joints(hand.finger_angles.to_joints("left"), async_=True)
```

`to_joints("left")` turns the angles of the person's fingers into the six joints of pib's left hand.

### Several Models at Once

```python
robot.ai.start_model(AIModel.YOLO26S)
robot.ai.start_model(AIModel.POSE_YOLO)       # YOLO26S keeps running

things = robot.ai.get_detections(latest_only=True, model=AIModel.YOLO26S)
people = robot.ai.get_poses(latest_only=True)

robot.ai.stop_model(AIModel.POSE_YOLO)        # give one back
robot.ai.stop()                               # give all back (the with-block does it, too)
```

The camera has 16 cores to share, enough for two or three models.

!!! note "What happens in the camera"
    - Every start or stop of a model rebuilds the camera's program: video and
      motion sensor pause for a few seconds. A model that is running already
      costs nothing.
    - Models are shared. Each program names itself (the *owner*), and a model
      runs until its last owner gives it back. Two programs can therefore use
      the camera without taking each other's model away.
    - Depth images exist only while **no** model runs: both need the same cores.
    - If a model fails to start, the camera drops the other models as well.
      `robot.ai.available_models()` shows what runs.

---

## Turn the Head Toward What You See

The camera sits in pib's **head**. When the head turns, the picture moves. So the program must not compute a position for the head. It corrects the current one a little, looks again, and corrects again, until the person is in the middle:

```python
import time
from pib3 import AIModel, Joint, Robot

GAIN = 8            # percent of the head's range per picture width of error
DEAD_ZONE = 0.05    # a smaller error is good enough, the head would only tremble

with Robot(host="172.26.34.149") as robot:
    robot.ai.set_model(AIModel.YOLO26S)
    end = time.monotonic() + 30
    while time.monotonic() < end and robot.sleep(0.2):
        people = [d for d in robot.ai.get_detections(latest_only=True) if d.label == "person"]
        if not people:
            continue
        nearest = max(people, key=lambda d: d.bbox.area)
        error = nearest.bbox.center[0] - 0.5              # > 0: the person is on the right
        if abs(error) > DEAD_ZONE:
            head = robot.get_joint(Joint.TURN_HEAD)
            target = min(max(head + GAIN * error, 10), 90)     # larger: to the right
            robot.set_joint(Joint.TURN_HEAD, target, async_=True)
```

- **Direction.** A larger value of `TURN_HEAD` turns the head to pib's right. A person on the right of the picture therefore needs a **larger** value.
- **`async_=True`** sends the command and goes on. The normal, waiting form would look at the next picture only after the head has arrived.
- **The gain.** A result is about a third of a second old when it arrives. With a large gain the head has turned too far before the program notices, and it starts to swing. Begin small.
- **`robot.sleep()`** is `time.sleep()` that ends at once when the emergency stop is triggered; it returns `False` then, so the loop ends.

---

## The Same Code in Webots

The simulated pib has a camera in its head as well, and `sim.camera` and `sim.ai` work like `robot.camera` and `robot.ai`. The program runs as a Webots controller (see [Webots](../api/backends/webots.md)):

```python
import pib3
from pib3 import Joint

with pib3.Webots() as sim:
    sim.ai.set_model("recognition")             # Webots itself says what is in the picture
    while sim.step():                           # the simulation runs on, and the camera with it
        for thing in sim.ai.get_detections(latest_only=True)[:1]:
            error = thing.bbox.center[0] - 0.5
            head = sim.get_joint(Joint.TURN_HEAD)
            target = min(max(head + 20 * error, 0), 100)
            sim.set_joint(Joint.TURN_HEAD, target, async_=True)
```

| | Real robot | Webots |
|---|---|---|
| Time | passes by itself; `robot.sleep()` waits | passes with `sim.step()`, `sim.sleep()` and with blocking motions |
| Images | arrive on their own | one per step |
| Models | run in the camera | run on your computer (`pip install "pib3[sim] @ git+https://github.com/mamrehn/pib3.git"`), or `"recognition"` |
| Motion sensor | yes | no |

`"recognition"` is the simulator's own knowledge: exact boxes, always 100 % sure, nothing to install. It lets you build the reaction before you deal with a network that is sometimes wrong. A real network sees little in a world without textures.

!!! warning "A loop needs `sim.step()`"
    Without a step no time passes in the simulation: the camera returns the
    same image forever. `sim.step()` returns `False` when Webots closes, so it
    fits as the condition of the loop. The first result also needs a step
    after `set_model()`.

!!! note "Things must be recognizable"
    Webots reports only solids with `recognitionColors`. Their `model` becomes
    `thing.label`. This ball hangs 60 cm in front of pib's head:

    ```
    Solid {
      translation 0 -0.6 1.0
      children [ Shape {
        appearance PBRAppearance { baseColor 1 0 0 roughness 1 metalness 0 }
        geometry Sphere { radius 0.06 }
      } ]
      name "testball"
      model "ball"
      recognitionColors [ 1 0 0 ]
    }
    ```

[`examples/webots_camera_view.py`](https://github.com/mamrehn/pib3/blob/main/examples/webots_camera_view.py) is a complete controller. [`examples/webots_camera_check.py`](https://github.com/mamrehn/pib3/blob/main/examples/webots_camera_check.py) checks the camera, its place in the head and the recognition step by step.

---

## Motion Sensor (IMU)

The camera contains an accelerometer and a gyroscope. They deliver 100 values per second:

```python
from pib3 import Robot

def show(message):
    a = message["linear_acceleration"]            # m/s²; at rest about 9.8 on z
    w = message["angular_velocity"]               # rad/s
    print(f"{a['x']:6.2f} {a['y']:6.2f} {a['z']:6.2f}   {w['x']:6.2f} {w['y']:6.2f} {w['z']:6.2f}")

with Robot(host="172.26.34.149") as robot:
    with robot.subscribe_imu(show):               # ends with this block
        robot.sleep(5)
```

`subscribe_imu(show, data_type="accelerometer")` or `"gyroscope"` delivers only one of the two, as `message["vector"]`. The axes follow ROS: x forward, y left, z up. The sensor gives no orientation.

[`examples/imu_visualization.py`](https://github.com/mamrehn/pib3/blob/main/examples/imu_visualization.py) draws the values as curves.

---

## Raw Messages

`robot.camera` and `robot.ai` are built on subscriptions that you can use directly, for example to record everything. The callback runs on a thread of its own; `unsubscribe()`, or the end of the `with` block, ends it.

```python
from pib3 import AIModel, parse_detection_message

def on_image(jpeg):                               # the bytes of a JPEG file
    print(len(jpeg), "bytes")

def on_result(message):                           # datatypes/DetectionArray as a dict
    for found in parse_detection_message(message):
        print(type(found).__name__)

images = robot.subscribe_camera_image(on_image)
robot.start_ai_model(AIModel.YOLO26S)             # results only arrive while the model runs
with robot.subscribe_ai_detections(AIModel.YOLO26S, on_result):
    robot.sleep(10)
robot.stop_ai_model(AIModel.YOLO26S)
images.unsubscribe()
```

| Method | Delivers |
|---|---|
| `subscribe_camera_image(callback)` | JPEG bytes |
| `subscribe_ai_detections(model, callback)` | one `DetectionArray` per image: pixels, with the size of the image |
| `subscribe_ai_status(callback)` | state of all models, once per second |
| `subscribe_imu(callback, data_type)` | motion sensor, 100 Hz |
| `robot.ros.subscribe(topic, type, callback)` | any other ROS topic |

All of them are described in [Real Robot](../api/backends/robot.md); [`examples/monitor_ai_model.py`](https://github.com/mamrehn/pib3/blob/main/examples/monitor_ai_model.py) watches the models.

---

## Troubleshooting

`robot.diagnose()` checks the connection, the motor current, the camera and the models in one go. It prints what is wrong and what to do.

| Problem | What to do |
|---|---|
| No image | Is the camera plugged into the robot? `diagnose()` says whether images arrive |
| `set_model` returns `False` | The log names the reason and the models the robot has. A failed model shows its reason in `robot.subscribe_ai_status(print)` |
| No results, but the model runs | Nothing in view? The YOLO models leave out everything below 50 %. In Webots: `sim.step()` missing |
| The head turns away from the person | The sign: larger values turn the head to the right |
| The head swings to and fro | Smaller gain |
| Results are slow | `YOLO26S` gives about 12 results per second, `YOLO26N` about twice as many but less reliable ones. Live video costs the robot's computer more than the results do |

---

## Next Steps

- [Controlling the Robot](controlling-robot.md) - Joint control basics
- [AI & Camera Subsystems](../api/ai-camera-subsystems.md) - All functions and results
- [Image to Trajectory](image-to-trajectory.md) - Drawing with the arm
