# Core Types

Data structures for drawings and robot joints.

---

## Joint Enum

Enum for robot joint names with IDE tab completion support.

```python
from pib3 import Joint, Robot

with Robot(host="172.26.34.149") as robot:
    # Use enum for tab completion
    robot.set_joint(Joint.ELBOW_LEFT, 50.0)
    pos = robot.get_joint(Joint.SHOULDER_VERTICAL_RIGHT)

    # Multiple joints
    robot.set_joints({
        Joint.SHOULDER_VERTICAL_LEFT: 30.0,
        Joint.ELBOW_LEFT: 60.0,
    })
```

### Available Joints

| Joint | Name as text | What it does |
|-------|--------------|--------------|
| **Head** | | |
| `Joint.TURN_HEAD` | `turn_head_motor` | Turn the head: 0 left, 100 right |
| `Joint.TILT_HEAD` | `tilt_forward_motor` | Nod |
| **Left arm** | | |
| `Joint.SHOULDER_VERTICAL_LEFT` | `shoulder_vertical_left` | Swing the arm forwards and up |
| `Joint.SHOULDER_HORIZONTAL_LEFT` | `shoulder_horizontal_left` | Lift the arm to the side |
| `Joint.UPPER_ARM_LEFT_ROTATION` | `upper_arm_left_rotation` | Turn the upper arm: the bent forearm swings inwards or outwards |
| `Joint.ELBOW_LEFT` | `elbow_left` | 0 stretched, 100 bent |
| `Joint.LOWER_ARM_LEFT_ROTATION` | `lower_arm_left_rotation` | Turn the forearm, and the palm with it |
| `Joint.WRIST_LEFT` | `wrist_left` | Tilt the hand |
| **Left hand** | | |
| `Joint.THUMB_LEFT_OPPOSITION` | `thumb_left_opposition` | 0 thumb across the palm, 100 beside the hand |
| `Joint.THUMB_LEFT_STRETCH` | `thumb_left_stretch` | 0 bent, 100 stretched |
| `Joint.INDEX_LEFT` | `index_left_stretch` | 0 bent, 100 stretched |
| `Joint.MIDDLE_LEFT` | `middle_left_stretch` | 0 bent, 100 stretched |
| `Joint.RING_LEFT` | `ring_left_stretch` | 0 bent, 100 stretched |
| `Joint.PINKY_LEFT` | `pinky_left_stretch` | 0 bent, 100 stretched |
| **Right arm and hand** | | the same joints with `RIGHT` and `_right` |

!!! tip "Names as text"
    `robot.set_joint("elbow_left", 50.0)` works, too, for example with names from a file.

!!! warning "Arm poses from Webots: try them slowly on the real robot"
    The Webots model and the arm model of pib's developers count four joints of
    each arm in opposite directions: `SHOULDER_VERTICAL`, `SHOULDER_HORIZONTAL`,
    `UPPER_ARM_ROTATION` and `WRIST`. On a real robot the direction also depends
    on "invert" in Cerebra's motor settings. A pose of these joints that you
    found in Webots can therefore look different on your robot. Head, elbows,
    forearms and hands turn the same way.

    `robot.move_hand()` does the same on both. More:
    [The direction of the joints](../architecture/units.md#the-direction-of-the-joints).

---

## Stroke

A stroke represents a single continuous drawing motion - a sequence of points connected without lifting the pen.

::: pib3.types.Stroke
    options:
      show_root_heading: true
      show_source: true
      members:
        - __init__
        - __len__
        - length
        - reverse
        - start
        - end

### Creating Strokes

```python
import numpy as np
from pib3 import Stroke

# From a list of points
stroke = Stroke(
    points=[[0.1, 0.1], [0.5, 0.2], [0.9, 0.1]],
    closed=False
)

# From numpy array
points = np.array([[0, 0], [1, 0], [1, 1], [0, 1]])
closed_stroke = Stroke(points=points, closed=True)

# Access properties
print(f"Length: {stroke.length()}")
print(f"Start: {stroke.start()}")
print(f"End: {stroke.end()}")
```

### Coordinate System

Stroke coordinates are **normalized** to the range [0, 1]:

- `(0, 0)` = top-left corner
- `(1, 1)` = bottom-right corner
- `(0.5, 0.5)` = center

---

## Sketch

A sketch is a collection of strokes representing a complete drawing.

::: pib3.types.Sketch
    options:
      show_root_heading: true
      show_source: true
      members:
        - __init__
        - __len__
        - __iter__
        - __getitem__
        - total_points
        - total_length
        - bounds
        - add_stroke
        - to_image
        - to_dict
        - from_dict

### Creating Sketches

```python
from pib3 import Sketch, Stroke

# Empty sketch
sketch = Sketch()

# Add strokes
sketch.add_stroke(Stroke(points=[[0.1, 0.1], [0.9, 0.1]]))
sketch.add_stroke(Stroke(points=[[0.1, 0.9], [0.9, 0.9]]))

# With strokes and source info
stroke1, stroke2 = sketch.strokes
sketch = Sketch(
    strokes=[stroke1, stroke2],
    source_size=(800, 600)  # Original image dimensions
)
```

### Iterating and Accessing

```python
# Iterate over strokes
for stroke in sketch:
    print(f"Stroke with {len(stroke)} points")

# Access by index
first = sketch[0]
last = sketch[-1]

# Get statistics
print(f"Strokes: {len(sketch)}")
print(f"Total points: {sketch.total_points()}")
print(f"Total length: {sketch.total_length()}")
print(f"Bounds: {sketch.bounds()}")

# Look at it: what pib is going to draw
sketch.to_image().save("preview.png")
```

!!! warning "`Sketch.bounds()` raises on empty sketches"
    Calling `bounds()` on a sketch with no strokes (or strokes containing
    no points) raises `ValueError` instead of silently returning a
    degenerate `(0, 0, 0, 0)` box. Check `len(sketch) > 0` before
    relying on the returned bounding box.

### Serialization

```python
import json
from pib3 import Sketch

# To dictionary (JSON-serializable)
data = sketch.to_dict()

# Save to file
with open("sketch.json", "w") as f:
    json.dump(data, f)

# Load from file
with open("sketch.json") as f:
    data = json.load(f)
sketch = Sketch.from_dict(data)
```
