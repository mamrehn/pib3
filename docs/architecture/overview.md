# Architecture Overview

High-level design of the pib3 library.

## Design Goals

1. **Simple API**: One-liner for common tasks
2. **Modular**: Components can be used independently
3. **Backend-agnostic**: Same code works with real robot, simulator, or visualization
4. **Well-documented**: Clear examples and comprehensive docs

## System Architecture

```mermaid
graph TB
    subgraph Input
        IMG[Image File]
        ARR[NumPy Array]
        PIL[PIL Image]
    end

    subgraph Processing
        IMG --> IP[Image Processing]
        ARR --> IP
        PIL --> IP
        IP --> SK[Sketch]
        SK --> IK[IK Solver]
        IK --> TJ[Trajectory]
    end

    subgraph Backends

        TJ --> WB[Webots<br/>Simulator]
        TJ --> RR[Real Robot<br/>via rosbridge]
    end
```

## Package Structure

```
pib3/
├── __init__.py             # public API: Robot, Webots, Joint, generate_trajectory, ...
├── types.py                # Joint, AIModel, Stroke, Sketch, limits of the joints
├── config.py               # configuration dataclasses
├── hand_poses.py           # HandPose presets and hand_pose()
├── image.py                # image → sketch
├── trajectory.py           # sketch → trajectory, inverse kinematics
├── dh_model.py             # the arms' DH model (torso frame, tool)
├── safety.py               # emergency stop: keys, Ctrl+C, all programs of a robot
├── backends/
│   ├── base.py             # RobotBackend: everything both robots share
│   ├── robot.py            # the real robot: servo bricklets and ROS
│   ├── rosbridge.py        # one connection to the robot's ROS system
│   ├── webots.py           # the simulated robot
│   ├── camera.py           # images and AI results (robot.camera, robot.ai)
│   ├── webots_camera.py    # the same for the simulation
│   ├── sim_ai.py           # AI models that run on this computer
│   ├── audio.py            # playing, recording, Piper text-to-speech
│   └── hints.py            # messages about mistakes that fail silently
├── tools/                  # python -m pib3.tools.<name>
└── resources/              # robot model, joint limits
```

## Data Flow

### Image to Trajectory Pipeline

```mermaid
sequenceDiagram
    participant User
    participant image.py
    participant trajectory.py
    participant Backend

    User->>image.py: image_to_sketch("drawing.png")
    image.py->>image.py: Load & grayscale
    image.py->>image.py: Threshold & find contours
    image.py->>image.py: Simplify & normalize
    image.py-->>User: Sketch

    User->>trajectory.py: sketch_to_trajectory(sketch)
    trajectory.py->>trajectory.py: Map 2D → 3D points
    trajectory.py->>trajectory.py: Solve IK for each point
    trajectory.py->>trajectory.py: Interpolate failed points
    trajectory.py-->>User: Trajectory

    User->>Backend: run_trajectory(trajectory)
    Backend->>Backend: Convert to backend format
    Backend->>Backend: Execute waypoints
```

### A motor command

```mermaid
flowchart LR
    U["robot.set_joint(...)"] --> B["base.py<br/>name, unit, limits,<br/>emergency stop"]
    B --> W["webots.py<br/>speed ramp,<br/>simulation steps"]
    B --> R["robot.py"]
    R -->|direct| T["servo bricklets"]
    R -->|"motor_mode='ros'"| Q["rosbridge.py"] --> M["motor node"]
```

### Images and AI results

The robot's camera publishes messages, the simulation creates the same messages
on this computer. Both go through the same receivers and become the same Python
objects, so a program does not notice the difference.

## Core Components

### Sketch & Stroke

The fundamental data types for representing drawings:

```python
@dataclass
class Stroke:
    points: np.ndarray           # shape (N, 2), each 0.0 to 1.0
    closed: bool = False         # the last point is connected to the first

@dataclass
class Sketch:
    strokes: List[Stroke]
```

All coordinates are normalized to [0, 1] for resolution independence.

### Trajectory

Joint-space representation of robot motion:

```python
@dataclass
class Trajectory:
    joint_names: List[str]      # 26 joint names
    waypoints: np.ndarray       # Shape: (N, 26) in radians
    metadata: Dict[str, Any]    # Source info, timestamps, etc.
```

### Backend Interface

`RobotBackend` holds what both robots share; `RealRobotBackend` and
`WebotsBackend` implement a few methods below it (`_set_joints_impl`,
`_get_joints_radians`, `_execute_waypoints`, `_halt_motion`, ...). A program
therefore uses the same methods on both:

| | Methods |
|---|---|
| Connection | `connect`, `disconnect`, `with ... as robot` |
| Joints | `set_joint`, `set_joints`, `set_joints_pose`, `set_joints_sequence`, `go_home`, `get_joint`, `get_joints` |
| Trajectories | `run_trajectory` |
| Time | `sleep` |
| Emergency stop | `stop`, `resume`, `stopped`, `enable_estop_key`, ... |
| Images and AI | `camera.*`, `ai.*` |
| Sound | `speak`, `play_audio`, `play_file`, `record_audio`, `set_volume`, `stop_audio` |

See the [Base Backend API](../api/backends/base.md) for complete documentation.

## IK Solver

The inverse kinematics solver converts Cartesian end-effector positions to joint angles.

### Algorithm

The solver uses the expert-calibrated **DH model** for each arm (from
`pib3.dh_model`), which carries a `base` transform (torso → shoulder) and a
`tool` transform (wrist → drawing tip). Targets are expressed in the **torso
frame, in millimetres**, matching the expert pib-sdk.

1. **Target**: Map each 2-D sketch point to a 3-D torso-frame point on the paper plane.
2. **Solve**: roboticstoolbox `ikine_LM` (Levenberg-Marquardt) on the 6 arm joints (position-only mask).
3. **Layered retries**: warm-start → ignore joint limits → random restarts; first success wins. This recovers reachable poses that a single limited solve would reject.
4. **Fallback**: linearly interpolate any points that still fail.

The solved joint angles are in the motor convention — **degrees map directly to
motor commands** (no per-joint sign/offset). Validate offline with
[`verify_ik`](../api/kinematics.md#validating-inverse-kinematics).

### Kinematic Chain

The DH solver actuates only the 6 arm joints; the `base` and `tool` transforms
bracket them. Finger joints are **not** part of the chain — they stay at a fixed
grip pose, and the drawing tip is reached via the `tool` transform.

```
torso frame
  └─ base  (torso → shoulder)
       └─ shoulder_vertical_left
            └─ shoulder_horizontal_left
                 └─ upper_arm_left_rotation
                      └─ elbow_left
                           └─ lower_arm_left_rotation
                                └─ wrist_left
                                     └─ tool  (→ drawing tip = end effector)
```

### Configuration

```python
from pib3 import IKConfig

config = IKConfig(
    max_iterations=100,   # ikine_LM iterations per attempt
    slimit=100,           # random-restart attempts per point
    tolerance=0.001,      # 1 mm
)
```

## Configuration System

All configurable parameters use dataclasses:

```python
@dataclass
class TrajectoryConfig:
    paper: PaperConfig
    ik: IKConfig

@dataclass
class PaperConfig:  # torso frame, metres; None fields are auto-placed
    start_x: Optional[float] = None
    center_y: Optional[float] = None
    height_z: Optional[float] = None
    size: float = 0.10

@dataclass
class IKConfig:
    max_iterations: int = 300
    slimit: int = 100
    tolerance: float = 0.002
```

## Error Handling

The library uses a fail-soft approach:

1. **IK failures**: Points that fail to solve are interpolated from neighbors
2. **Connection failures**: Clear error messages with troubleshooting hints
3. **Invalid input**: Validated early with descriptive exceptions

```python
# IK progress shows success/failure per point
def on_progress(current, total, success):
    status = "✓" if success else "✗"
    print(f"{status} Point {current}/{total}")

trajectory = pib3.sketch_to_trajectory(
    sketch,
    progress_callback=on_progress,
)

# Check overall success rate
print(f"Success rate: {trajectory.metadata['success_rate']:.1%}")
```
