# Configuration

All configuration dataclasses for pib3.

## Overview

Configuration is organized into specialized dataclasses:

| Class | Purpose |
|-------|---------|
| `TrajectoryConfig` | Main config combining all others |
| `PaperConfig` | Drawing surface settings |
| `IKConfig` | Inverse kinematics solver |
| `ImageConfig` | Image processing |
| `RobotConfig` | Robot connection |
| `LowLatencyConfig` | Direct Tinkerforge motor control |

## TrajectoryConfig

Main configuration class that combines all settings.

::: pib3.config.TrajectoryConfig
    options:
      show_root_heading: true
      show_source: true

### Usage

```python
from pib3 import TrajectoryConfig, PaperConfig, IKConfig, ImageConfig

# Default configuration
config = TrajectoryConfig()

# Custom configuration
config = TrajectoryConfig(
    paper=PaperConfig(size=0.15, drawing_scale=0.9),
    ik=IKConfig(max_iterations=200),
    image=ImageConfig(threshold=100),
    point_density=0.005,
)

# Use with trajectory generation
import pib3
trajectory = pib3.generate_trajectory("image.png", config=config)
```

---

## PaperConfig

Configuration for the drawing surface.

::: pib3.config.PaperConfig
    options:
      show_root_heading: true
      show_source: true

### Usage

```python
from pib3 import PaperConfig

# Default paper
paper = PaperConfig()

# Large paper, higher table
paper = PaperConfig(
    size=0.20,       # 20cm x 20cm
    height_z=0.80,   # 80cm table height
    drawing_scale=0.85,
)

# Specific position
paper = PaperConfig(
    start_x=0.08,
    center_y=0.18,
    lift_height=0.02,
)
```

### Parameter Guide

| Parameter | Default | Range | Notes |
|-----------|---------|-------|-------|
| `start_x` | 0.10 | 0.05-0.20 | Closer = easier reach |
| `size` | 0.12 | 0.08-0.25 | Limited by arm reach |
| `height_z` | 0.74 | 0.60-0.85 | Table height |
| `drawing_scale` | 0.8 | 0.5-1.0 | Margin within paper |
| `lift_height` | 0.03 | 0.01-0.05 | Pen lift distance |

---

## IKConfig

Configuration for the inverse kinematics solver.

::: pib3.config.IKConfig
    options:
      show_root_heading: true
      show_source: true

### Usage

```python
from pib3 import IKConfig

# Default settings
ik = IKConfig()

# High accuracy
ik = IKConfig(
    max_iterations=300,
    tolerance=0.001,  # 1mm
)

# Solve more hard poses (more random restarts)
ik = IKConfig(slimit=200)

# Fast (less accurate)
ik = IKConfig(
    max_iterations=50,
    tolerance=0.005,  # 5mm
)

# Use right arm
ik = IKConfig(arm="right")
```

The solver is roboticstoolbox `ikine_LM` (Levenberg-Marquardt) on the
expert-calibrated DH model. Only `max_iterations`, `slimit` and `tolerance`
affect it.

### Parameter Guide

| Parameter | Default | Range | Notes |
|-----------|---------|-------|-------|
| `max_iterations` | 300 | 30-500 | `ikine_LM` iterations per attempt |
| `slimit` | 100 | 50-300 | Random-restart attempts per point; higher solves more poses |
| `tolerance` | 0.002 | 0.001-0.01 | Position accuracy (meters) |
| `arm` | "left" | "left"/"right" | Which arm to use |
| `grip_style` | "index_finger" | "index_finger"/"pencil_grip" | Drawing tool |

---

## ImageConfig

Configuration for image processing and contour extraction.

::: pib3.config.ImageConfig
    options:
      show_root_heading: true
      show_source: true

### Usage

```python
from pib3 import ImageConfig

# Default settings
image = ImageConfig()

# For light pencil sketches
image = ImageConfig(
    threshold=200,
    simplify_tolerance=3.0,
)

# For detailed images
image = ImageConfig(
    simplify_tolerance=0.5,
    min_contour_length=5,
)

# Noisy images
image = ImageConfig(
    simplify_tolerance=4.0,
    min_contour_length=20,
    min_contour_points=5,
)
```

### Parameter Guide

| Parameter | Default | Range | Notes |
|-----------|---------|-------|-------|
| `threshold` | 128 | 0-255 | Higher = lighter strokes count, too |
| `auto_foreground` | True | - | Auto-detect dark/light |
| `simplify_tolerance` | 2.0 | 0.5-5.0 | Higher = simpler |
| `min_contour_length` | 10 | 5-50 | Filter small contours |
| `min_contour_points` | 3 | 3-10 | Min vertices per stroke |
| `margin` | 0.05 | 0-0.2 | Border padding |
| `optimize_path_order` | True | - | Minimize pen travel |

---

## RobotConfig

Everything `Robot(...)` takes, as an object. Use it to keep the settings of a
robot in one place:

```python
from pib3 import RobotConfig
from pib3.backends import RealRobotBackend

config = RobotConfig(host="192.168.1.100", timeout=10.0)

with RealRobotBackend.from_config(config) as robot:
    robot.go_home()
```

Often the address is all you need. Set the environment variable `PIB3_HOST`
once, and `Robot()`, the examples and the command-line tools use it.

::: pib3.config.RobotConfig
    options:
      show_root_heading: true
      show_source: false

---

## LowLatencyConfig

Details of the [direct motor control](../tutorials/low-latency-mode.md). Direct
control works without any of this; it is for robots whose brick daemon or
pib-api has another port, or whose wiring differs.

```python
from pib3 import LowLatencyConfig, Robot

robot = Robot(
    host="172.26.34.149",
    low_latency=LowLatencyConfig(tinkerforge_port=4224),
)
```

`motor_mode="ros"` switches direct control off:

```python
robot = Robot(host="172.26.34.149", motor_mode="ros")
```

::: pib3.config.LowLatencyConfig
    options:
      show_root_heading: true
      show_source: false
