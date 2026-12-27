# Custom Configurations

Every setting of a drawing in one place, and how to keep your own for later.

## Objectives

By the end of this tutorial, you will:

- know which setting changes what
- have a configuration for your table, your paper and your pen
- save it in a file and load it again

## Prerequisites

- pib3 installed: `pip install "pib3 @ git+https://github.com/mamrehn/pib3.git"`
- [Image to Trajectory](image-to-trajectory.md)

---

## Overview

```mermaid
graph TD
    A[TrajectoryConfig] --> B[PaperConfig<br/>where is the paper?]
    A --> C[IKConfig<br/>which arm, which pen?]
    A --> D[ImageConfig<br/>what counts as a line?]
```

```python
from pib3 import IKConfig, ImageConfig, PaperConfig, TrajectoryConfig

config = TrajectoryConfig(
    paper=PaperConfig(size=0.15, height_z=0.25),
    ik=IKConfig(arm="right", grip_style="pencil_grip", pen_length=0.06),
    image=ImageConfig(crop=True),
)
```

Leave out what you do not need: every setting has a default that works for most
drawings.

---

## The paper

In **meters** from the middle of pib's torso.
[x counts backwards](../architecture/coordinates.md#on-the-paper).

| Setting | Default | Meaning |
|---------|---------|---------|
| `size` | 0.10 | width and height of the paper |
| `height_z` | `None`: 0.2 | height of the paper; 0.2 is 55.5 cm above the surface that pib stands on |
| `start_x` | `None`: pib3 chooses | edge that is far from pib; negative in front of it |
| `center_y` | `None`: pib3 chooses | middle of the paper; negative to pib's left |
| `drawing_scale` | 0.8 | share of the paper that the picture fills |
| `lift_height` | 0.03 | how high the pen goes between strokes |
| `rotation` | 0 | turns the picture, in degrees counter-clockwise; with 180, somebody who faces pib sees it upright |

If your paper lies where it lies, measure its place and write it down:

```python
paper = PaperConfig(
    size=0.14,
    height_z=0.250,     # 60.5 cm above the surface that pib stands on
    start_x=-0.370,     # far edge: 37 cm in front of the middle of the shoulders
    center_y=-0.150,    # middle: 15 cm to pib's left
)
```

!!! tip "Set the height with the pen itself"
    Bring the pen above the paper with `robot.move_hand("left", [-300, -150, 280],
    point="pencil_grip", pointing="down", speed=20)`, go down in small steps, and
    use the z at which it touches, divided by 1000, as `height_z`.

---

## The arm and the pen

| Setting | Default | Meaning |
|---------|---------|---------|
| `arm` | `"left"` | `"left"` or `"right"`: pib's own left and right |
| `grip_style` | `"index_finger"` | `"index_finger"`: the fingertip draws; `"pencil_grip"`: a pencil in the fist |
| `pen_length` | `None` | how far the pen stands out, in meters: beyond the fingertip (`None`: no pen), or below the little finger (`None`: 0.05) |
| `tolerance` | 0.002 | how far from its place a point still counts as reached, in meters |

---

## The picture

| Setting | Default | Meaning |
|---------|---------|---------|
| `threshold` | `"auto"` | what counts as drawn: clearly darker than the paper; or a number from 0 (black) to 255 (white), and everything darker counts |
| `auto_foreground` | `True` | find light lines on a dark ground, too |
| `trace` | `"auto"` | `"centerline"`: the middle of every line; `"outline"`: the outline of everything; `"auto"`: lines by their middle, filled shapes by their outline |
| `crop` | `False` | let the drawing fill the paper, without the empty space around it |
| `margin` | 0.05 | empty border around the picture |
| `simplify_tolerance` | 1.0 | how far a stroke may be from the drawn line, in pixels |
| `min_contour_length` | 10 | leave out what is smaller, in pixels around it |
| `min_contour_points` | 3 | leave out outlines with fewer corners |
| `optimize_path_order` | `True` | draw what is near next |

Compare settings by their picture, before any robot moves:

```python
from pib3 import ImageConfig, image_to_sketch

for name, image in {
    "standard": ImageConfig(),
    "pale": ImageConfig(threshold=200),
    "smooth": ImageConfig(simplify_tolerance=3, min_contour_length=40),
    "outline": ImageConfig(trace="outline"),
}.items():
    sketch = image_to_sketch("drawing.png", image)
    sketch.to_image().save(f"{name}.png")
    print(f"{name}: {len(sketch)} strokes, {sketch.total_points()} points")
```

---

## Slow and fine, or fast

`point_density` is the distance between two points of a stroke, as a share of the
picture. `rate_hz` is how many points per second the arm plays:

```python
import pib3
from pib3 import TrajectoryConfig

config = TrajectoryConfig(point_density=0.005)
fine = pib3.generate_trajectory("drawing.png", config=config)
print(f"{fine.duration(rate_hz=20):.0f} s")

with pib3.Robot(host="172.26.34.149") as robot:
    robot.run_trajectory(fine, rate_hz=20)
```

---

## Keep a configuration

```python
import json
from dataclasses import asdict
from pib3 import IKConfig, ImageConfig, PaperConfig, TrajectoryConfig


def save(config, path):
    with open(path, "w", encoding="utf-8") as file:
        json.dump(asdict(config), file, indent=2)


def load(path):
    with open(path, encoding="utf-8") as file:
        data = json.load(file)
    return TrajectoryConfig(
        paper=PaperConfig(**data["paper"]),
        ik=IKConfig(**data["ik"]),
        image=ImageConfig(**data["image"]),
        point_density=data["point_density"],
    )


save(config, "our_table.json")
config = load("our_table.json")
```

---

## The connection to the robot

`RobotConfig` holds everything that `Robot(...)` takes, for programs that talk to
several robots:

```python
from pib3 import RobotConfig
from pib3.backends import RealRobotBackend

station_1 = RobotConfig(host="172.26.34.149", timeout=10)

with RealRobotBackend.from_config(station_1) as robot:
    robot.go_home()
```

---

## Next Steps

- [API Reference: Configuration](../api/config.md) - The same settings with the documentation from the code
- [Image to Trajectory](image-to-trajectory.md) - Use them
- [Coordinate Systems](../architecture/coordinates.md) - Where x, y and z go
