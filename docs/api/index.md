# API Reference

Complete API documentation for pib3.

## Module Overview

```
pib3
├── Core Functions
│   ├── solve_ik()               # Joint angles that bring the hand to a place
│   ├── forward_kinematics()     # Where the hand is with given angles
│   ├── image_to_sketch()        # Picture to strokes
│   ├── sketch_to_trajectory()   # Strokes to a movement of the arm
│   └── generate_trajectory()    # Both at once
│
├── Core Types
│   ├── Joint                    # Enum for joint names (IDE autocomplete)
│   ├── AIModel                  # Enum for AI models (YOLO26S, HAND, POSE_YOLO, etc.)
│   ├── Stroke                   # Single continuous line
│   ├── Sketch                   # Collection of strokes
│   └── Trajectory               # Robot joint positions
│
├── AI/Camera Types
│   ├── Detection                # Object detection result
│   ├── HandLandmarks            # Hand tracking with finger angles
│   ├── FingerAngles             # Finger bend angles → servo values
│   ├── PoseKeypoints            # Body pose estimation
│   └── CameraFrame              # Single camera frame
│
├── Configuration
│   ├── TrajectoryConfig         # Main configuration
│   ├── PaperConfig              # Where the paper lies
│   ├── IKConfig                 # Which arm draws, and with what
│   └── ImageConfig              # What counts as a line in a picture
│
├── Backends
│   ├── Robot / RealRobotBackend # Real robot via rosbridge
│   │   ├── robot.ai             # AI subsystem (simplified API)
│   │   └── robot.camera         # Camera subsystem (simplified API)
│   └── Webots / WebotsBackend   # Webots simulator
│
└── Hand Poses
    ├── HandPose                 # Preset hand poses (enum)
    ├── LEFT_HAND_JOINTS         # Left hand joint list
    └── RIGHT_HAND_JOINTS        # Right hand joint list
```

## Quick Reference

### Main Functions

| Function | Description |
|----------|-------------|
| [`move_hand()`](backends/base.md#pib3.backends.base.RobotBackend.move_hand) | Bring the hand to a place |
| [`solve_ik()`](kinematics.md#pib3.kinematics.solve_ik) | Joint angles for a place of the hand |
| [`forward_kinematics()`](kinematics.md#pib3.kinematics.forward_kinematics) | Place of the hand for joint angles |
| [`image_to_sketch()`](image.md#pib3.image.image_to_sketch) | Turn a picture into strokes |
| [`sketch_to_trajectory()`](trajectory.md#pib3.trajectory.sketch_to_trajectory) | Turn strokes into a movement of the arm |
| [`generate_trajectory()`](trajectory.md#pib3.generate_trajectory) | Turn a picture into a movement of the arm |
| [`play_audio()`](backends/base.md#pib3.backends.base.RobotBackend.play_audio) | Play raw audio data |
| [`play_file()`](backends/base.md#pib3.backends.base.RobotBackend.play_file) | Play audio from WAV file |
| [`speak()`](backends/base.md#pib3.backends.base.RobotBackend.speak) | Text-to-speech synthesis |

### Core Types

| Type | Description |
|------|-------------|
| [`Stroke`](types.md#pib3.types.Stroke) | Single continuous drawing line |
| [`Sketch`](types.md#pib3.types.Sketch) | Collection of strokes |
| [`Trajectory`](trajectory.md#pib3.trajectory.Trajectory) | Robot joint positions over time |
| [`Joint`](types.md) | Enum for joint names with IDE autocomplete |
| [`AIModel`](ai-camera-subsystems.md#aimodel-enum) | Enum for AI models with IDE autocomplete |

### Backends

| Backend | Description |
|---------|-------------|
| [`RealRobotBackend`](backends/robot.md) | Control real PIB robot |
| [`WebotsBackend`](backends/webots.md) | Webots simulator |

### AI/Camera Subsystems

| Subsystem | Description |
|-----------|-------------|
| [`robot.ai`](ai-camera-subsystems.md#aisubsystem-robotai) | AI inference with auto-managed subscriptions |
| [`robot.camera`](ai-camera-subsystems.md#camerasubsystem-robotcamera) | Camera streaming with auto-managed subscriptions |

## Import Examples

```python
import pib3
from pib3 import Robot, Joint, Trajectory

# Generate trajectory
trajectory = pib3.generate_trajectory("image.png")

# Control robot with IDE tab completion
with Robot(host="172.26.34.149") as robot:
    robot.set_joint(Joint.ELBOW_LEFT, 50.0)
    robot.run_trajectory(trajectory)
```

## Documentation Sections

<div class="grid cards" markdown>

-   :material-vector-polyline: **[Core Types](types.md)**

    ---

    Stroke, Sketch - Data structures for 2D drawings

-   :material-cog: **[Configuration](config.md)**

    ---

    All settings of drawings and of the connection

-   :material-image: **[Image Processing](image.md)**

    ---

    From a picture to strokes

-   :material-robot-industrial: **[Trajectory Generation](trajectory.md)**

    ---

    Drawings and other movements of the arms

-   :material-chip: **[Backends](backends/base.md)**

    ---

    Robot and Webots backends

-   :material-tools: **[Tools](tools.md)**

    ---

    Calibration and utility tools

-   :material-hand-wave: **[Hand Poses](hand-poses.md)**

    ---

    Hand position presets and functions

-   :material-volume-high: **[Audio System](audio.md)**

    ---

    Audio playback, TTS, and recording

-   :material-robot: **[AI & Camera Subsystems](ai-camera-subsystems.md)**

    ---

    Simplified AI inference and camera APIs

-   :material-axis-arrow: **[Kinematics](kinematics.md)**

    ---

    Where the hand is, and which angles bring it somewhere

</div>
