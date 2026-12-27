# Trajectory Generation

A trajectory is a list of arm poses that the robot runs through: a drawing, or a
movement of your own.

```python
import pib3

trajectory = pib3.generate_trajectory("drawing.png")
print(trajectory)
# Trajectory(312 waypoints, 12 joints, arm=left, success=100%)
trajectory.to_json("drawing.json")

with pib3.Robot(host="172.26.34.149") as robot:       # the same with pib3.Webots()
    robot.run_trajectory("drawing.json")
```

## Drawings

`generate_trajectory()` does two steps at once. Take them one by one if you want
to look at the strokes in between:

```python
import pib3
from pib3 import IKConfig, PaperConfig, TrajectoryConfig

config = TrajectoryConfig(paper=PaperConfig(size=0.15), ik=IKConfig(arm="right"))

sketch = pib3.image_to_sketch("drawing.png", config.image)
sketch.to_image().save("preview.png")
trajectory = pib3.sketch_to_trajectory(sketch, config)

print(trajectory.metadata["paper_config"])     # put the paper there
print(trajectory.metadata["success_rate"])     # 1.0: every point is within reach
print(f"{trajectory.duration():.0f} s")        # how long run_trajectory() needs
```

The fingertip or the pencil follows the strokes, points down as far as the arm
can, and is lifted between strokes. Points out of reach get the closest pose and a
warning.

Pass the drawing before as `initial_q`, and the arm goes on from there without
turning more than it needs:

```python
first = pib3.generate_trajectory("image1.png")
second = pib3.generate_trajectory("image2.png", initial_q=first)
```

A progress display is rarely worth it, as most drawings take less than a second:

```python
def show(point, total, reached):
    print(f"\r{point} of {total}", end="")

trajectory = pib3.sketch_to_trajectory(sketch, progress_callback=show)
```

::: pib3.generate_trajectory

::: pib3.trajectory.sketch_to_trajectory

---

## Movements of your own

A row for each time step, a column for each joint, angles in **radians**:

```python
import numpy as np
from pib3 import Joint, Trajectory

time = np.linspace(0, 4, 80)                   # 4 s at 20 per second
head = 20 * np.sin(2 * np.pi * time / 4)       # 20 degrees to each side
wrist = 25 * np.sin(2 * np.pi * time)          # faster

wave = Trajectory(
    joint_names=[Joint.TURN_HEAD, Joint.WRIST_RIGHT],
    waypoints=np.radians(np.column_stack([head, wrist])),
)

with pib3.Webots() as sim:
    sim.run_trajectory(wave, rate_hz=20)
```

Joints that are not in the list stay where they are.

### Whose angles are they?

Motors in Webots and on the real robot
[count some joints differently](../architecture/units.md#the-direction-of-the-joints).
`coordinate_frame` says which way the numbers are meant:

| `coordinate_frame` | The numbers are | In Webots | On the real robot |
|--------------------|-----------------|-----------|-------------------|
| `"webots"` (default) | those of the motors in Webots | as they are | fingers converted, arms **as they are** |
| `"robot"` | those of the real robot's motors | converted | as they are |
| `"model"` | those of pib3's arm model (drawings, `solve_ik`) | converted | converted if the robot needs it |

!!! warning "Arm movements made in Webots"
    With the default, the real robot gets the same numbers as Webots. Its
    shoulders, upper arms and wrists turn the *other* way then. Play such a
    movement slowly the first time, or use `"model"`:

    ```python
    import numpy as np
    from pib3 import Trajectory, solve_ik

    places = [[-350, -300, 400], [-350, -200, 450], [-350, -100, 400]]
    poses = [solve_ik("left", place) for place in places]
    trajectory = Trajectory(
        joint_names=list(poses[0].angles),
        waypoints=[np.radians(pose.angles_deg) for pose in poses],
        coordinate_frame="model",
    )
    ```

### Looking at it before the robot moves

`hand_path()` tells where the hand goes, in mm (N rows of x, y, z); `validate()`
finds angles outside a robot's limits:

```python
way = trajectory.hand_path()
print("lowest point:", way[:, 2].min(), "mm")

with pib3.Robot(host="172.26.34.149") as robot:
    for problem in trajectory.validate(robot)[:5]:
        print(problem)
```

---

## Files

```python
from pib3 import Trajectory

trajectory.to_json("my_trajectory.json")
loaded = Trajectory.from_json("my_trajectory.json")
```

```json
{
  "format_version": "1.1",
  "unit": "radians",
  "coordinate_frame": "model",
  "joint_names": ["shoulder_vertical_left", "shoulder_horizontal_left", "..."],
  "waypoints": [[-1.57, -0.48, "..."], [-1.57, -0.47, "..."]],
  "metadata": {
    "source": "pib3",
    "arm": "left",
    "grip_style": "index_finger",
    "success_rate": 1.0,
    "paper_config": {"start_x": -0.27, "size": 0.1, "center_y": -0.44, "height_z": 0.2},
    "created_at": "2026-12-27T12:00:00+00:00"
  }
}
```

`from_json()` checks the file and says what is wrong with it. A file from a newer
pib3 gives a warning.

!!! note "Drawings from before pib3 0.4"
    They are mirrored, and the fingertip was assumed 18 cm away from where it is.
    `from_json()` warns about such a file. Compute the drawing again from the
    picture.

---

## Reference

::: pib3.trajectory.Trajectory
