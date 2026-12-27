# Webots Simulator Backend

`pib3.Webots` controls a simulated pib in [Webots](https://cyberbotics.com). The
program is the *controller* of the robot, so Webots starts it.

```python
import pib3
from pib3 import Joint

with pib3.Webots() as sim:
    sim.go_home()
    sim.set_joint(Joint.TURN_HEAD, 80.0)

    for frame in sim.camera.frames():               # lets the simulation run
        for thing in sim.ai.get_detections(latest_only=True):
            print(thing.label, thing.bbox.center)
```

Moving and reading joints, trajectories, the emergency stop and sound work in the
simulation and on the robot alike; they are described on the page
[Base Backend](base.md). This page has what is special about the simulation.

---

## Creating the simulated robot

::: pib3.backends.webots.WebotsBackend
    options:
      heading_level: 3
      show_source: false
      members: false

::: pib3.backends.webots.WebotsBackend.connect
    options:
      heading_level: 3
      show_source: false

!!! note "Worlds saved with moved joints"
    Webots saves the joint angles with a world. If you save after the robot has
    moved, the next run starts in that pose. `connect()` then says so and brings
    every joint back to zero first. Better: reload the world before you save it.

---

## Simulated time

Time only passes when the program lets the simulation go on. These do:

- `sim.step()`: one time step (the world's `basicTimeStep`)
- `sim.sleep(seconds)`: several steps
- `sim.camera.frames()`: up to the next image
- movements, trajectories and `speak()`: until they are done

Everything pib3 waits for counts in **simulated** seconds. `time.sleep()` does
not: it stops the program *and* the simulation.

::: pib3.backends.webots.WebotsBackend.step
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.webots.WebotsBackend.sleep
    options:
      heading_level: 3
      show_source: false

!!! warning "A loop that only looks must step"
    The camera renders a new image only when time moves on. Without `step()`,
    `sleep()` or `frames()` a loop gets the same image forever. pib3 notices
    this and says what is missing.

---

## Motion like the real robot

The proto's own motors turn at 1150 deg/s and start and stop at once. A program
tuned with them runs eight times too fast for the real robot. By default pib3
therefore moves the simulated joints like the servos of the real one: at most
150 deg/s, speeding up and braking with 150 deg/s², stopping at the target
without overshooting. `Webots(realistic_motion=False)` gives the instant motors
back.

!!! warning "Control loops tuned with instant motors do not transfer"
    With instant motors a loop that adds `K * error` to the target **every
    step** settles in a few steps. With the real robot's ramps the head lags
    behind, the increments pile up, and the loop overshoots until the object
    leaves the image (measured in the course world from K = 20; at K = 10 it
    overshoots and settles). Base the correction on where the joint *is*:

    ```python
    ist = sim.get_joint(Joint.TURN_HEAD, timeout=0)     # instant read
    sim.set_joint(Joint.TURN_HEAD, ist + K * error, async_=True)
    ```

    With realistic motion that settles for K up to 62 (K = 31 in one step
    without overshooting) and swings for good from about 66, as the
    textbook limit 2 / gain of the camera predicts; it behaves the same way
    on the robot.

??? note "Why the ramp runs in pib3, not in Webots"
    Webots' `Motor.setAcceleration` limits speeding up and braking alike,
    but its position controller does not start braking in time: up to
    pib3 0.3.0 a head move from 0 % to 40 % arrived at full speed, swung to
    67 % and back, and a blocking `set_joint` returned on the way through.
    Since 0.3.1 pib3 runs the trapezoid itself, one basic time step at a
    time, measured against the joint's own sensor, and Webots only follows
    it. A target that moves closer than the joint can stop (a control loop)
    is passed and approached again, never braking harder than 150 deg/s².

### Reading a joint

`get_joint()` lets the simulation run until the joint rests, which is what a
program wants to know after a movement. `timeout=0` reads the sensor at once, as
on the real robot; use it in control loops.

### Range of the joints

A joint turns as far as both the calibration (`joint_limits_webots.yaml`) and
the simulated motor allow. The wrists of the simulated robot turn only ±30°,
those of the real one ±90°; pib3 says so the first time a target is cut.

---

## Simulated Perception

The proto carries a camera in the head. Its view follows `turn_head_motor` and
`tilt_forward_motor`, so a program that turns the head towards something sees
the result of its own movement.

`sim.camera` and `sim.ai` have the methods of
[`robot.camera` and `robot.ai`](../ai-camera-subsystems.md). Programs that look
work in both worlds.

### camera

```python
frame = sim.camera.get_frame()      # the image of this simulation step
image = frame.to_numpy()            # height x width x 3, BGR, for OpenCV

frame = sim.camera.get_frame(new=True)      # lets time pass until there is another one
```

Webots delivers raw pixels, so nothing is encoded or decoded: `jpeg_bytes` stays
empty, and `frame.to_jpeg()` makes a JPEG if you need one. `configure()` does
nothing; size and opening angle belong to the `Camera` node in the proto.

### ai

`sim.ai` answers with the same objects as the robot, from one of these sources:

| `sim.ai.set_model(...)` | Runs on your computer | Results |
|---|---|---|
| `"recognition"` (default) | nothing: Webots knows what is in view | `Detection` with exact boxes, confidence 1.0 |
| `AIModel.YOLO26S`, `YOLO26N`, `YOLO26M` | the same YOLO26 network, with ultralytics | `Detection` |
| `AIModel.POSE_YOLO`, `POSE_YOLO26N`, `POSE_YOLO26M` | the pose version of it | `PoseKeypoints`, 17 COCO points |
| `AIModel.HAND` | MediaPipe's hand landmarker | `HandLandmarks`, 21 points |
| `"segmentation"` | `yolo26n-seg` (the robot has none) | `Detection` with `mask_rle` |

All but `"recognition"` need two more packages:

```bash
pip install "pib3[sim] @ git+https://github.com/mamrehn/pib3.git"
```

```python
from pib3 import AIModel

sim.ai.set_model(AIModel.POSE_YOLO)
for person in sim.ai.get_poses(latest_only=True):
    print(person.nose, person.left_shoulder)       # same code as on the robot

sim.ai.set_model(AIModel.HAND)
for hand in sim.ai.get_hand_landmarks(latest_only=True):
    print(hand.handedness, hand.finger_angles.index)
```

- The networks are downloaded with the first use and kept (YOLO26s 20 MB, hands
  8 MB). For a computer without internet put the files into a folder and name it
  in the environment variable `PIB3_WEIGHTS_DIR`.
- Any other weights file (`"yolo26s.pt"`) can be named directly.
- Each network runs once per rendered image, however often its results are read.
- The robot's face, emotion, head pose and QR models have no counterpart in the
  simulation: `set_model()` returns `False`, and the log says why.

**What `"recognition"` sees.** An object is reported if its Solid has
`recognitionColors`; its `model` field becomes `det.label`. That makes it the
right source for practising what comes *after* the detection, such as a state
machine or a control loop.

!!! note "The first image takes a moment"
    Webots switches a camera on with the next step. The first
    `sim.camera.get_frame()` and the first `sim.ai.get_...()` therefore let the
    simulation run on until there is an image, as the same calls wait for one on
    the robot. With `timeout=0` they do not: then `get_frame()` returns `None`
    and `get_detections()` an empty list.

!!! note "What a rendered image is good for"
    A network trained with photos finds little in a world of plain shapes. That
    is the world, not a bug. Give objects a texture, or put a photo onto a plane
    in front of the camera. Classic image processing (colours, outlines) works
    even better than in reality.

!!! note "Speed"
    `sim.ai.avg_latency_ms` is the time *your computer* needs. It is usually
    longer than on the robot's camera, which has a chip made for this.

::: pib3.backends.webots_camera.WebotsCameraSubsystem.show_on_display
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.webots_camera.WebotsCameraSubsystem.draw_detections
    options:
      heading_level: 3
      show_source: false

### Seeing the live camera panel

`sim.camera.show_on_display()` fills the panel, but Webots hides such panels by
default:

| | |
|---|---|
| Shortcut | **`Shift+F12`** switches *Hide All Display Overlays* |
| Menu | **`Overlays`** (a menu of its own, *not* under `View`) → `'pib' Overlays` → `Display Devices` |

Cameras and displays have **separate** switches (`Shift+F10` and `Shift+F12`).
Turning one on does nothing for the other, which is the usual reason for "the
camera works but I see no panel".

Webots remembers the panel in `worlds/.<world>.wbproj` as
`renderingDevicePerspectives: <robot>:camera_display;…`. If that line exists,
the panel was found, and only the switch above is missing.

**Two panels on top of each other.** The camera's own picture and the display
both open at the top left, so one hides the other. The display shows the camera
picture *and* your boxes, so switch the other one off: `Overlays → 'pib'
Overlays → Camera Devices → Show 'camera' Overlay`. Webots saves that on exit as
`<robot>:camera;0;…` (the second field goes from `1` to `0`), so it can be
shipped in the `.wbproj`.

### Seeing where the camera points

**View → Optional Rendering → Show Camera Frustums** draws what the camera sees
as a pyramid into the 3D scene. It turns with the head. It only appears once the
camera has been used, that is after the first `get_frame()`.

The setting is stored per world in `worlds/.<world>.wbproj` under
`globalOptionalRendering:` (token `CameraFrustums`) when Webots exits, so it can
be shipped switched on. `JointAxes` from the same menu shows the joints' axes.

### Fixing the camera orientation

Webots cameras look along their own **+x** axis (+y left, +z up). If the first
image of a robot of your own shows the inside of the head, the ceiling or the
floor, change one line: the `rotation` of the `Camera` node in `pib.proto`.

```
Camera {
  name "camera"
  translation 0.000000 0.000000 -0.003100       # front face of the camera plate
  rotation 0.578467 0.576791 -0.576791 2.092720   # <- this line
  ...
}
```

To check, save an image before and after the head turns. If both are the same,
the camera is not on the head.

```python
with pib3.Webots() as sim:
    sim.camera.get_frame().save("view.png")
    sim.set_joint(Joint.TURN_HEAD, 80.0)
    sim.camera.get_frame().save("view_turned.png")
```

---

## Sound

`speak()`, `play_audio()` and `record_audio()` use the loudspeaker and the
microphone of your computer (the `audio` extra). The simulation goes on while
the robot speaks. `set_volume()` sets how loud *this program* is.

---

## One robot, one program

Webots allows a controller to create the robot only once. pib3 takes care of
that: a second `pib3.Webots()` in the same program, or one after the program's
own `controller.Robot()`, uses the same robot. `disconnect()` leaves the robot
as it is; the simulator owns it.

---

## Webots Project Setup

```
my_project/
├── worlds/
│   └── my_world.wbt
├── controllers/
│   └── my_controller/
│       ├── my_controller.py        # the folder has the same name
│       └── runtime.ini             # which Python runs it
└── protos/
    ├── pib.proto
    └── resources/                  # the robot's 3D shapes
        └── urdf_body.stl, ...
```

1. The robot comes with pib3. Copy it into your project:

    ```python
    import shutil
    from pathlib import Path

    import pib3

    source = Path(pib3.__file__).parent / "resources"
    protos = Path("my_project/protos")
    shutil.copytree(source / "stl", protos / "resources", dirs_exist_ok=True)
    shutil.copy(source / "pib.proto", protos)
    ```

2. Name it in the world file and give it your controller:

    ```
    EXTERNPROTO "../protos/pib.proto"

    pib {
      controller "my_controller"
    }
    ```

3. Tell Webots which Python has pib3, in `runtime.ini` next to the controller:

    ```ini
    [python]
    COMMAND = /path/to/venv/bin/python
    ```

    On Windows: `COMMAND = C:\path\to\venv\Scripts\python.exe`. A controller
    whose first line starts with `#!` ignores this file, so leave that line out.

[`examples/webots_my_controller_template.py`](https://github.com/mamrehn/pib3/blob/main/examples/webots_my_controller_template.py)
is a controller to start from.

---

## Motor Mapping

| pib3 joint | Webots motor |
|-----------------|--------------|
| `turn_head_motor` | `head_horizontal` |
| `tilt_forward_motor` | `head_vertical` |
| `shoulder_vertical_left` | `shoulder_vertical_left` |
| `shoulder_horizontal_left` | `shoulder_horizontal_left` |
| `upper_arm_left_rotation` | `upper_arm_left` |
| `elbow_left` | `elbow_left` |
| `lower_arm_left_rotation` | `forearm_left` |
| `wrist_left` | `wrist_left` |
| `thumb_left_opposition` | `thumb_left_opposition` |
| `thumb_left_stretch` | `thumb_left_proximal`, `thumb_left_distal` |

The right arm and the other fingers follow the same pattern. The real robot
bends both parts of a finger with one servo, so pib3 always moves both motors
together.

Angles are those of the Webots motors: 0 rad is the zero of the proto, where the
arms are raised in a V. More: [Coordinate Systems](../../architecture/coordinates.md).

---

## Troubleshooting

::: pib3.backends.webots.WebotsBackend.diagnose
    options:
      heading_level: 3
      show_source: false

| What happens | Why | What helps |
|---|---|---|
| `ImportError: Webots controller module not found` | the program was not started by Webots | make it the robot's controller and press ▶ in Webots |
| `No module named 'pib3'` | Webots uses another Python | `runtime.ini`, see [above](#webots-project-setup) |
| The robot does not move, no message | the simulation is paused | press ▶ in Webots |
| Movements in a loop are jerky or slow | every command waits until the joint is there | `async_=True` in loops |
| A joint hardly moves with `async_=True` | only one step passed after the command | go on stepping, or leave out `async_=True` |
| `This world was saved with moved joints` | the world was saved while or after the robot moved | reload the world, then save |
| The joint stops short of its target | the target is outside its range | pib3 names the limit once |
