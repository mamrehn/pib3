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
        SK --> IK[Kinematics]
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
├── image.py                # picture → sketch
├── kinematics.py           # place of the hand ↔ angles of the arm
├── trajectory.py           # sketch → trajectory
├── dh_model.py             # the arms for the Robotics Toolbox (extra "toolbox")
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
    image.py->>image.py: What is drawn, what is paper?
    image.py->>image.py: Middle of lines, outline of shapes
    image.py->>image.py: Simplify, sort, scale
    image.py-->>User: Sketch

    User->>trajectory.py: sketch_to_trajectory(sketch)
    trajectory.py->>trajectory.py: Way of the pen over the paper
    trajectory.py->>kinematics.py: solve_path(way)
    kinematics.py-->>trajectory.py: Joint angles
    trajectory.py-->>User: Trajectory

    User->>Backend: run_trajectory(trajectory)
    Backend->>Backend: Angles as this robot's motors count them
    Backend->>Backend: Move to the start, play the waypoints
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
    joint_names: List[str]      # in a drawing: 6 of the arm, 6 of the hand
    waypoints: np.ndarray       # shape (N, number of joints), in radians
    metadata: Dict[str, Any]    # place of the paper, reached points, ...
    coordinate_frame: str       # whose angles: "model", "robot" or "webots"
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
| Hands | `move_hand`, `get_hand_position` |
| Trajectories | `run_trajectory` |
| Time | `sleep` |
| Emergency stop | `stop`, `resume`, `stopped`, `enable_estop_key`, ... |
| Images and AI | `camera.*`, `ai.*` |
| Sound | `speak`, `play_audio`, `play_file`, `record_audio`, `set_volume`, `stop_audio` |

See the [Base Backend API](../api/backends/base.md) for complete documentation.

## Kinematics

[`pib3.kinematics`](../api/kinematics.md) turns a place of the hand into joint
angles and back. It needs only numpy.

```
torso frame
  └─ shoulder up/down
       └─ shoulder sideways
            └─ upper arm rotation
                 └─ elbow
                      └─ forearm rotation
                           └─ wrist
                                └─ fingertip, palm or pencil
```

- **The model** is the Denavit-Hartenberg table of the pib SDK. The points of the
  hand were measured at pib's 3D model.
- **One place** (`solve_ik`): several arm poses that are close already are improved
  at the same time with Newton's method. Among those that get there without leaving
  the joints' limits or touching the body, the most comfortable one wins.
- **A path** (`solve_path`): every pose that reaches the beginning is followed along
  the whole path. The one that gets along best is kept, so the elbow never flips
  over in the middle of a line.
- **Directions**: motors can count the other way round than the model. Each backend
  knows its own (`_mirrored_arm_joints`); the real robot's are read from its stored
  rest pose.

The tests compare the model with the pib SDK's, and with positions measured in
Webots.

## Error Handling

1. **Mistakes in a program** raise an exception at once, with a sentence that says
   what is wrong: an unknown joint, a hand that cannot get to a place, a paper out
   of reach.
2. **Things that happen at a robot** (no answer, no motor current, no camera image)
   return `False` or `None` and log a hint, once. `robot.diagnose()` collects them.
3. **The emergency stop** raises `EmergencyStopError` for everything that would move,
   until `robot.resume()`.

A drawing that is partly out of reach still gets a trajectory, with the closest
poses and a warning:

```python
trajectory = pib3.sketch_to_trajectory(sketch)
print(f"{trajectory.metadata['success_rate']:.0%} of the points are within reach")
```
