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
| ✍️ **Trajectory Generation** | Convert 2-D images to 3-D robot arm drawing trajectories |
| 🖐️ **Hand Poses** | Pre-defined gestures or custom poses saved as JSON |
| 📷 **Camera** | pib's camera image, as a NumPy array or a file |
| 🤖 **AI Vision** | Things, people, hands and faces, recognized on the camera |
| 🔊 **Voice and Ears** | Speech, sounds and recordings, on the robot or your computer |
| 📊 **IMU Sensors** | Accelerometer and gyroscope data streaming |
| 🩺 **`robot.diagnose()`** | Prints what is wrong and what to do about it |

## Installation

**Windows** (PowerShell) — read [Windows prerequisites](#windows-prerequisites) first:

```powershell
py -3.14 -m venv venv
.\venv\Scripts\Activate.ps1
python -m pip install --upgrade pip setuptools wheel
pip install -U "pib3 @ git+https://github.com/mamrehn/pib3.git"
```

**Linux / macOS:**

```bash
python3 -m venv venv
source ./venv/bin/activate
pip install -U "pib3 @ git+https://github.com/mamrehn/pib3.git"
```

Local audio playback, recording and text-to-speech are an optional extra:
`pip install -U "pib3[audio] @ git+https://github.com/mamrehn/pib3.git"`
(Linux: `sudo apt-get install libportaudio2 portaudio19-dev` first).

### Windows prerequisites

Two things must be in place before `pip install` succeeds. Getting either wrong is what
produces the usual wall of red text.

#### 1. Python 3.11-3.14, 64-bit — not the newest release

`roboticstoolbox-python` publishes compiled wheels for **CPython 3.11 to 3.14 on
`win_amd64`**. On the **Python 3.15** that [python.org](https://www.python.org/downloads/)
currently offers as its default download button, pip takes its pure-Python wheel instead:
the install succeeds, but the IK runs about 25 times slower. On an older or a 32-bit
interpreter there is no usable wheel at all, so pip would compile C extensions from source
and fail with `error: Microsoft Visual C++ 14.0 or greater is required`. Installing a
redistributable does not fix that: the redistributable is a *runtime*, not a compiler.

pib3 therefore declares `requires-python = ">=3.11,<3.15"`, so pip stops early with a
readable message:

```text
ERROR: Package 'pib3' requires a different Python: 3.15.2 not in '<3.15,>=3.11'
```

If you see that, you are on the wrong interpreter — not missing a build tool.

Install the latest **3.14.x** *Windows installer (64-bit)* from the
[Windows downloads page](https://www.python.org/downloads/windows/) and tick
**"Add python.exe to PATH"**. Then check what you actually have:

```powershell
py --list   # lists every installed interpreter
py -3.14 -c "import sys, platform; print(sys.version, platform.machine())"
# expected: 3.14.x ...  AMD64
```

`AMD64` matters — a 32-bit (`x86`) Python has no wheels for `scipy`, which
`roboticstoolbox-python` needs. Always create the environment with that interpreter
(`py -3.14 -m venv venv`), never with a bare `python` that may point at 3.15.

#### 2. Git for Windows

The install command fetches from a Git URL, so `git` must be on `PATH` or pip aborts with
`Cannot find command 'git' - do you have 'git' installed and in your PATH?`.

Install [Git for Windows](https://git-scm.com/download/win), then verify in a **newly
opened** terminal (`PATH` changes do not reach already-running shells):

```powershell
git --version
```

#### Troubleshooting

| Symptom | Cause and fix |
|---|---|
| `error: Microsoft Visual C++ 14.0 or greater is required` | No wheel matches your interpreter, so pip is building from source. Fix the Python version (step 1) — that resolves it in almost every case. Only if you truly must build from source, install the [Visual C++ Build Tools](https://visualstudio.microsoft.com/visual-cpp-build-tools/) and select the **"Desktop development with C++"** workload; the redistributable alone will not do. |
| `Cannot find command 'git'` | Step 2, then reopen the terminal. |
| `Package 'pib3' requires a different Python` | Your interpreter is outside 3.11-3.14. Step 1 — do not try to force it with `--ignore-requires-python`. |
| `No matching distribution found ...`, or pip resolves a years-old `roboticstoolbox-python` and then fails to build it | A 32-bit install, or a stale checkout whose pins let pip backtrack. pip does not warn about this — it quietly picks a prehistoric release and compiles that instead. Step 1. |
| `ImportError: DLL load failed while importing cv2` / `onnxruntime` at *runtime* (install succeeded) | Missing C++ runtime. Install the Visual C++ Redistributable: [x64](https://aka.ms/vs/17/release/vc_redist.x64.exe). |
| `Activate.ps1 cannot be loaded because running scripts is disabled` | `Set-ExecutionPolicy -Scope CurrentUser RemoteSigned`, confirm, reopen PowerShell. Or use `venv\Scripts\activate.bat` from `cmd.exe`. |
| `Could not install packages ... path too long` | Enable [long paths](https://learn.microsoft.com/windows/win32/fileio/maximum-file-path-limitation) or move the project close to the drive root, e.g. `C:\pib`. |

#### Windows on ARM (Snapdragon X, Surface Pro 11)

Not supported natively: neither `roboticstoolbox-python` nor `opencv-python`
publishes `win_arm64` wheels, so both would have to be compiled from source — and building
OpenCV that way is impractical. Install the **x64** build of Python and let Windows run it
under emulation, or use an x64 machine or WSL2.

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
from pib3 import Robot, HandPose, LEFT_HAND_JOINTS

with Robot(host="172.26.34.149") as robot:
    robot.set_joints_pose(HandPose.LEFT_OPEN)              # Open hand
    robot.set_joints_pose(HandPose.LEFT_CLOSED)            # Close hand
    robot.set_joints({j: 50.0 for j in LEFT_HAND_JOINTS})  # 50% grip
```

### Image to Drawing Trajectory

```python
import pib3

trajectory = pib3.generate_trajectory("drawing.png")
trajectory.to_json("output.json")

with pib3.Robot(host="172.26.34.149") as robot:   # try it in Webots first
    robot.run_trajectory("output.json")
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

- [Installation Guide](https://mamrehn.github.io/pib3/getting-started/installation/) - Setup for Linux/Windows
- [Quick Start](https://mamrehn.github.io/pib3/getting-started/quickstart/) - Basic usage examples
- [Calibration Guide](https://mamrehn.github.io/pib3/getting-started/calibration/) - Configure joint limits
- [API Reference](https://mamrehn.github.io/pib3/api/) - Complete API documentation
- [Tutorials](https://mamrehn.github.io/pib3/tutorials/) - Step-by-step guides

## Acknowledgments

- [PIB Project](https://pib.rocks/) - Open source humanoid robot
- [Robotics Toolbox for Python](https://github.com/petercorke/robotics-toolbox-python)
