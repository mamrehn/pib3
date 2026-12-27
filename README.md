<h1 align="center">
<a href="https://ghloc.vercel.app/mamrehn/pib3?branch=main"><img src="https://raw.githubusercontent.com/mamrehn/pib3/main/examples/pib3_logo.png" width="440"></a>
</h1><br>

Repository statistics:

| Type | Lines of Code |
| ---- | ------------- |
| 🐍 Python Code | ![Python LOC](https://img.shields.io/endpoint?url=https://ghloc.vercel.app/api/mamrehn/pib3/badge?filter=.py$&format=human) |
| 📜 Documentation | ![Documentation LOC](https://img.shields.io/endpoint?url=https://ghloc.vercel.app/api/mamrehn/pib3/badge?filter=.md$&format=human) |
| 🤖 Robot Definition | ![Robot Config LOC](https://img.shields.io/endpoint?url=https://ghloc.vercel.app/api/mamrehn/pib3/badge?filter=.proto$,.urdf$,.yaml$,.stl$&format=human) |

**piB3** provides motor control, inverse kinematics, and seamless code sharing between digital twin and the [pib](https://github.com/pib-rocks) printable humanoid robot.

**Key Features:**

| | |
|---|---|
| 🔄 **Same Code Everywhere** | Test in Webots simulation, then run on real robot |
| 🎮 **Joint Control** | Read/write motors with IDE autocomplete via `Joint` enum |
| 📐 **Multiple Units** | Work in percent (0-100%), degrees, or radians |
| 🎯 **Hand Positions** | Say where the hand shall be, pib3 computes the angles (inverse kinematics) |
| ✍️ **Drawing** | pib draws a picture with its finger or a pencil |
| 🖐️ **Hand Poses** | Pre-defined gestures or custom poses saved as JSON |
| 📷 **Camera** | pib's camera image, as a NumPy array or a file |
| 🤖 **AI Vision** | Things, people, hands and faces, recognized on the camera |
| 🔊 **Voice and Ears** | Speech, sounds and recordings, on the robot or your computer |
| 📊 **IMU Sensors** | Accelerometer and gyroscope data streaming |
| 🩺 **`robot.diagnose()`** | Prints what is wrong and what to do about it |

## Installation

You need Python 3.11 or newer, 64-bit. In a new folder:

**Windows** (PowerShell):

```powershell
py -m venv venv
.\venv\Scripts\Activate.ps1
pip install "pib3 @ git+https://github.com/mamrehn/pib3.git"
```

**Linux / macOS:**

```bash
python3 -m venv venv
source ./venv/bin/activate
pip install "pib3 @ git+https://github.com/mamrehn/pib3.git"
```

No Git on your computer? This does the same:

```bash
pip install --no-cache-dir https://github.com/mamrehn/pib3/archive/refs/heads/main.zip
```

What not everybody needs is optional. Put the name in brackets, for example
`"pib3[audio] @ git+https://github.com/mamrehn/pib3.git"`:

| Extra | Brings |
|---|---|
| `audio` | sound, recording and speech on **your** computer (Linux: `sudo apt-get install libportaudio2` first). The robot speaks without it. |
| `sim` | AI models for the simulated camera in Webots |
| `toolbox` | the arms as models of the [Robotics Toolbox](https://github.com/petercorke/robotics-toolbox-python) |

### If it does not work

| Message | What to do |
|---|---|
| `Package 'pib3' requires a different Python` | Your Python is older than 3.11. Install a new one from [python.org](https://www.python.org/downloads/); on Windows tick **"Add python.exe to PATH"**. `py --list` shows what you have. |
| `Cannot find command 'git'` | Take the command without Git, or install [Git](https://git-scm.com/downloads) and open a new terminal. |
| `No matching distribution found for onnxruntime` | The extra `audio` needs Python 3.14 or older: one of its packages has not been released for 3.15 yet. |
| `Microsoft Visual C++ 14.0 or greater is required` | A package has no ready-made file for your Python. That happens with a 32-bit Python: `py -c "import platform; print(platform.architecture())"` must say `64bit`. |
| `Activate.ps1 cannot be loaded because running scripts is disabled` | `Set-ExecutionPolicy -Scope CurrentUser RemoteSigned`, then open PowerShell again. Or use `venv\Scripts\activate.bat` in `cmd.exe`. |
| `DLL load failed while importing cv2` | Install the Visual C++ Redistributable: [x64](https://aka.ms/vs/17/release/vc_redist.x64.exe). |
| `Could not install packages ... path too long` | Move the folder close to the root of the drive, such as `C:\pib`, or enable [long paths](https://learn.microsoft.com/windows/win32/fileio/maximum-file-path-limitation). |

More: [Installation Guide](https://mamrehn.github.io/pib3/getting-started/installation/).

## Quick Start

### Emergency Stop

A software emergency stop arms itself with the first motion command. It works
on every laptop, and in Webots for practice (Space in the 3D view):

| Stop with | Notes |
|---|---|
| **Space** or **Esc** (also Numpad-0, Pause) | anywhere on the desktop; macOS needs *Input Monitoring* permission, Wayland blocks it |
| **Ctrl+C** in the terminal | always works |
| the on-screen **STOP** window | appears when the stop arms and shows that it is armed; lists what works on this laptop |
| `pib3-estop --host <robot>` | the teacher's remote stop, from any laptop |

The motors freeze and hold, on the whole robot: every pib3 program connected
to it latches. Further motion commands raise `pib3.EmergencyStopError` until
`robot.resume()`. Slow down a first run with
`robot.default_speed = 45`. Details: [Safety](https://mamrehn.github.io/pib3/getting-started/safety/).

### Digital Twin - Same Code Everywhere

```python
import pib3

def nod(pib):
    pib.set_joint(pib3.Joint.TILT_HEAD, 60)
    pib.set_joint(pib3.Joint.TILT_HEAD, 40)

with pib3.Webots() as sim:                       # simulated, as a Webots controller
    nod(sim)

with pib3.Robot(host="172.26.34.149") as robot:  # the real robot
    nod(robot)
```

`172.26.34.149` stands for the address of your robot. Set the environment
variable `PIB3_HOST` to it, and `Robot()` without an address is enough.

Head, elbows, forearms and hands move the same way on both. Shoulders, upper arms
and wrists count in **opposite directions**: say where the hand shall be with
[`move_hand()`](#move-the-hand-to-a-place), and pib3 takes care of that.

Something does not work? `robot.diagnose()` checks the connection, the motors
and their power, the emergency stop, the camera and the AI models, and prints
what to do.

### Joint Control

```python
from pib3 import Robot, Joint

with Robot(host="172.26.34.149") as robot:
    # Set joints with IDE autocomplete
    robot.set_joint(Joint.TURN_HEAD, 70.0)    # 0 = left, 50 = middle, 100 = right
    robot.set_joint(Joint.ELBOW_LEFT, 75.0)

    # Read current position
    pos = robot.get_joint(Joint.ELBOW_LEFT)
    print(f"Left elbow at {pos:.1f}%")

    # Use degrees or radians
    robot.set_joint(Joint.TURN_HEAD, -30.0, unit="deg")

    # Blocking is the default; async_=True returns at once (for loops)
    robot.set_joint(Joint.ELBOW_LEFT, 50.0, async_=True)

    # Slower, for a first run
    robot.set_joint(Joint.ELBOW_LEFT, 20.0, speed=30.0)

    # Save and restore poses, of the whole robot or of a group
    saved_pose = robot.get_joints("left_arm")
    robot.set_joints(saved_pose)

    # Back to the robot's own rest pose, slowly
    robot.go_home()
```

### Hand Poses

```python
from pib3 import Robot, HandPose, Joint

with Robot(host="172.26.34.149") as robot:
    robot.set_joints_pose(HandPose.LEFT_OPEN)                  # Open hand
    robot.set_joints_pose(HandPose.LEFT_CLOSED)                # Close hand
    robot.set_joints({"left_hand": 50})                        # 50% grip
    robot.set_joints({"left_hand": 0, Joint.INDEX_LEFT: 100})  # Point at something
```

### Move the Hand to a Place

```python
from pib3 import Robot, solve_ik

# in mm: 35 cm in front of pib, 20 cm to its left, 40 cm above the middle
place = [-350, -200, 400]

if solve_ik("left", place):                            # is it within reach?
    with Robot(host="172.26.34.149") as robot:         # the same in Webots
        robot.move_hand("left", place, speed=30)
        print(robot.get_hand_position("left"))
```

Zero is in the middle of pib's torso, and x counts **backwards**: in front of pib
it is negative. [Coordinate Systems](https://mamrehn.github.io/pib3/architecture/coordinates/)
has a picture of it.

### Draw a Picture

```python
import pib3

sketch = pib3.image_to_sketch("drawing.png")
sketch.to_image().save("preview.png")             # what pib is going to draw

trajectory = pib3.sketch_to_trajectory(sketch)
print(trajectory.metadata["paper_config"])        # where the paper has to lie
trajectory.to_json("drawing.json")

with pib3.Robot(host="172.26.34.149") as robot:   # try it in Webots first
    robot.run_trajectory("drawing.json")
```

### Camera & AI Vision

```python
from pib3 import Robot, AIModel

with Robot(host="172.26.34.149") as robot:
    frame = robot.camera.get_frame()
    frame.save("what_pib_sees.jpg")
    pixels = frame.to_numpy()                     # BGR, for OpenCV

    # AI object detection — typed results with class names. The robot runs
    # the model while this client holds it; leaving the with-block releases it.
    robot.ai.set_model(AIModel.YOLO26S)
    for det in robot.ai.get_detections(latest_only=True):
        print(f"{det.label}: {det.confidence:.0%} at {det.bbox}")
```

> **Note — the raw topic carries pixels, not fractions.** If you subscribe with
> `subscribe_ai_detections(model, callback)` directly, you get the robot's
> `DetectionArray`: boxes in pixels of `frame_width` × `frame_height`, labels
> as names. `robot.ai` / `AIDetectionReceiver` turn it into `Detection`,
> `HandLandmarks` and `PoseKeypoints` with coordinates in [0, 1]; prefer them
> unless you need the raw message (`parse_detection_message()` converts one).

> **Note — the models must be in the robot's model store.** The YOLO26 models
> (`AIModel.YOLO26S`, `AIModel.POSE_YOLO` and the faster `YOLO26N` /
> `POSE_YOLO26N`) come with pib-backend's b3 fork (`mamrehn/pib-backend`,
> branch `b3-develop`); on another backend `set_model` returns `False` and logs
> the models the robot does offer. See
> [AI & Camera Subsystems](docs/api/ai-camera-subsystems.md).

#### The same code in simulation

The simulated pib has a camera in its head, so `sim.camera` and `sim.ai` offer
the same contract — and because the head moves the camera, visual servoing in
simulation is a genuinely closed loop.

```python
import pib3
from pib3 import Joint

with pib3.Webots() as sim:               # inside a Webots controller
    sim.ai.set_model("recognition")      # simulator ground truth, no model

    while sim.step():                    # step() renders the next frame
        for det in sim.ai.get_detections(latest_only=True):
            x, _ = det.bbox.center                   # 0..1 across the image
            head = sim.get_joint(Joint.TURN_HEAD, timeout=0)
            sim.set_joint(Joint.TURN_HEAD, head + 20 * (x - 0.5), async_=True)
            break
```

The new target starts from where the head *is*: the camera turns with the head,
so `x` says how far it still has to go.

Differences worth knowing:

- **`sim.step()` is required in a perception loop.** Motion calls step the
  simulator themselves, but a loop that only reads does not — without it the
  camera returns the same frame forever.
- **`"recognition"`** is Webots ground truth: exact boxes, `confidence` always
  `1.0`, no model. Pass a model (`AIModel.YOLO26S`, `AIModel.POSE_YOLO`,
  `AIModel.HAND`; `YOLO26N` on a laptop too slow for s, `YOLO26M` for more accuracy) to run a real network on the simulated frames instead — `pip install "pib3[sim] @ git+https://github.com/mamrehn/pib3.git"`.
  Note a COCO-trained detector sees very little in an untextured world.
- **Objects must opt in.** A Solid is only recognized if it sets
  `recognitionColors`; its `model` field becomes `det.label`.
- **No on-device AI.** Inference runs on the host, so latency is honest but
  different from the OAK-D's accelerator.

Full example: [`examples/webots_camera_view.py`](https://github.com/mamrehn/pib3/blob/main/examples/webots_camera_view.py).
Diagnosing a setup: [`examples/webots_camera_check.py`](https://github.com/mamrehn/pib3/blob/main/examples/webots_camera_check.py).

### IMU Sensors

```python
from pib3 import Robot

with Robot(host="172.26.34.149") as robot:
    def on_imu(data):
        accel = data['linear_acceleration']
        print(f"Accel: ({accel['x']:.2f}, {accel['y']:.2f}, {accel['z']:.2f}) m/s²")

    with robot.subscribe_imu(on_imu, data_type="full"):   # 100 Hz, fixed
        robot.sleep(2)
```

### Speech and Sound

```python
from pib3 import Robot, save_audio_file

with Robot(host="172.26.34.149") as robot:
    robot.speak("Hallo, ich bin pib!")                    # German by default
    save_audio_file("recording.wav", robot.record_audio(duration=3))
```

## Documentation

Full documentation: **[mamrehn.github.io/pib3](https://mamrehn.github.io/pib3/)**

- [Installation Guide](https://mamrehn.github.io/pib3/getting-started/installation/) - Setup for Windows, Linux and macOS
- [Quick Start](https://mamrehn.github.io/pib3/getting-started/quickstart/) - Basic usage examples
- [Calibration Guide](https://mamrehn.github.io/pib3/getting-started/calibration/) - Configure joint limits
- [API Reference](https://mamrehn.github.io/pib3/api/) - Complete API documentation
- [Tutorials](https://mamrehn.github.io/pib3/tutorials/) - Step-by-step guides
- [Examples](https://github.com/mamrehn/pib3/tree/main/examples) - Programs to run and change

## Acknowledgments

- [PIB Project](https://pib.rocks/) - Open source humanoid robot; the arm model is that of its SDK
- [Robotics Toolbox for Python](https://github.com/petercorke/robotics-toolbox-python)
