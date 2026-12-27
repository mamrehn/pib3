# pib3

**Program the humanoid robot pib in Python: motors, hands, camera, AI, speech and drawings.**

<div class="grid cards" markdown>

-   :material-robot:{ .lg .middle } **What is pib3?**

    ---

    A Python library for [pib](https://pib.rocks/), the humanoid robot from the 3D printer. The same functions control the real robot and the simulated one in Webots.

-   :material-lightning-bolt:{ .lg .middle } **Quick & Easy**

    ---

    Three lines turn the head. Something does not work? `robot.diagnose()` says what and why.

-   :material-devices:{ .lg .middle } **Multiple Backends**

    ---

    Works with real robots and Webots simulation.

-   :material-percent:{ .lg .middle } **Intuitive Control**

    ---

    Joints from 0 to 100 percent, or a place for the hand in millimetres: pib3 computes the angles.

-   :material-volume-high:{ .lg .middle } **Audio System**

    ---

    Play audio, record from microphones, and use text-to-speech on the robot.

</div>

## Features

- **Hand Positions**: Say where the hand shall be, pib3 computes the angles (inverse kinematics)
- **Drawing**: pib draws a picture with its finger or a pencil
- **Joint Enum**: IDE tab completion for joint names (`Joint.ELBOW_LEFT`)
- **Percentage Control**: 0 to 100 percent of each joint's range, or degrees, or radians
- **Real Robot Support**: Connect via rosbridge websocket
- **Webots Integration**: Full simulator support
- **Audio Playback & Recording**: Play sounds, record from microphones, text-to-speech
- **Camera & AI**: Stream camera images and run AI detection models

## Quick Example

```python
import pib3
from pib3 import Robot, Joint

with Robot(host="172.26.34.149") as robot:                 # or pib3.Webots()
    robot.set_joint(Joint.TURN_HEAD, 70)                   # 0 = left, 100 = right
    robot.move_hand("left", [-350, -200, 400], speed=30)   # a place in mm
    robot.speak("Hallo, ich bin pib!")
    robot.run_trajectory(pib3.generate_trajectory("drawing.png"))
```

## Installation

```bash
pip install "pib3 @ git+https://github.com/mamrehn/pib3.git"
```

See the [Installation Guide](getting-started/installation.md) for detailed instructions.

## Getting Started

<div class="grid cards" markdown>

-   :material-download:{ .lg .middle } **[Installation](getting-started/installation.md)**

    ---

    Set up pib3 on Windows, Linux or macOS.

-   :material-rocket-launch:{ .lg .middle } **[Quick Start](getting-started/quickstart.md)**

    ---

    Get up and running in 5 minutes with simple examples.

-   :material-tune:{ .lg .middle } **[Calibration](getting-started/calibration.md)**

    ---

    Calibrate joint limits for accurate percentage-based control.

</div>

## Tutorials

Learn how to use pib3 effectively:

- [Controlling the Robot](tutorials/controlling-robot.md) - Master the joint control API
- [Image to Trajectory](tutorials/image-to-trajectory.md) - pib draws a picture
- [Camera, AI & IMU](tutorials/camera-ai-imu.md) - Stream camera, run AI models, read sensors
- [Audio System](api/audio.md) - Play audio, record, text-to-speech
- [Working with Sketches](tutorials/working-with-sketches.md) - Shapes and texts made in Python
- [Custom Configurations](tutorials/custom-configurations.md) - Every setting of a drawing

## API Reference

- [Core Types](api/types.md) - Joint enum, Stroke, Sketch, Trajectory
- [Configuration](api/config.md) - All configuration options
- [Kinematics](api/kinematics.md) - Where the hand is, and which angles bring it somewhere
- [Backends](api/backends/base.md) - Robot, Webots
- [Audio System](api/audio.md) - Playback, recording, text-to-speech
- [Camera & AI](tutorials/camera-ai-imu.md) - Camera streaming, AI detection, IMU sensors

## Project Links

- [GitHub Repository](https://github.com/mamrehn/pib3)
- [PIB Project](https://pib.rocks/)
- [Report Issues](https://github.com/mamrehn/pib3/issues)

## License

MIT License - see [LICENSE](https://github.com/mamrehn/pib3/blob/main/LICENSE) for details.
