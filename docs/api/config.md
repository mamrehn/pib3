# Configuration

Settings for drawings and for the connection to the robot. All of them have
defaults; change only what you need.

| Class | Decides |
|-------|---------|
| [`TrajectoryConfig`](#trajectoryconfig) | how a picture becomes a movement; holds the next three |
| [`PaperConfig`](#paperconfig) | where the paper lies |
| [`IKConfig`](#ikconfig) | which arm draws, and with what |
| [`ImageConfig`](#imageconfig) | what counts as a line in a picture |
| [`RobotConfig`](#robotconfig) | how to connect to the robot |
| [`LowLatencyConfig`](#lowlatencyconfig) | details of the direct motor control |

## TrajectoryConfig

```python
import pib3
from pib3 import IKConfig, ImageConfig, PaperConfig, TrajectoryConfig

config = TrajectoryConfig(
    paper=PaperConfig(size=0.15),
    ik=IKConfig(arm="right"),
    image=ImageConfig(crop=True),
)
trajectory = pib3.generate_trajectory("drawing.png", config=config)
```

`point_density` is the distance between two points of a stroke, as a share of the
picture: 0.01 is about 1 mm on a sheet of 10 cm. Smaller values make the drawing
slower and finer.

::: pib3.config.TrajectoryConfig

---

## PaperConfig

Meters from the middle of pib's torso. **x counts backwards**, so the paper in
front of pib has a negative `start_x`; see
[Coordinate Systems](../architecture/coordinates.md#on-the-paper).

```python
from pib3 import PaperConfig

PaperConfig()                               # pib3 chooses the place
PaperConfig(size=0.20, height_z=0.35)       # 20 cm wide, at another height
PaperConfig(rotation=180)                   # upright for somebody who faces pib

# exactly there: 30 cm in front (far edge at 37 cm), 15 cm to pib's left
PaperConfig(start_x=-0.37, center_y=-0.15, height_z=0.25, size=0.14)
```

`trajectory.metadata["paper_config"]` tells which place was chosen.

::: pib3.config.PaperConfig

---

## IKConfig

```python
from pib3 import IKConfig

IKConfig()                                          # left index finger
IKConfig(arm="right", grip_style="pencil_grip")     # a pencil in the right fist
IKConfig(pen_length=0.07)                           # 7 cm beyond the fingertip
```

The solver itself needs no settings. `max_iterations` and `slimit` are only still
there so that older programs run.

::: pib3.config.IKConfig

---

## ImageConfig

```python
from pib3 import ImageConfig

ImageConfig()                                   # right for most pictures
ImageConfig(crop=True)                          # the drawing fills the paper
ImageConfig(threshold=200)                      # pale lines count, too
ImageConfig(trace="outline")                    # outlines, not middle lines
ImageConfig(min_contour_length=40, simplify_tolerance=3)    # noisy pictures
```

What the settings do is shown on the page [Image Processing](image.md).

::: pib3.config.ImageConfig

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
      show_source: false
