# Image to Trajectory

pib draws a picture: from the file to the moving arm.

## Objectives

By the end of this tutorial, you will:

- turn a picture into strokes and look at them before the robot moves
- put the paper where pib reaches it
- let pib draw, in Webots and on the real robot
- know what to change if something looks wrong

## Prerequisites

- pib3 installed: `pip install "pib3 @ git+https://github.com/mamrehn/pib3.git"`
- A picture: a line drawing, writing, an icon, or a photo of a sheet of paper

---

## The Pipeline

```mermaid
graph LR
    A[Picture] -->|image_to_sketch| B[Sketch: strokes on a sheet]
    B -->|sketch_to_trajectory| C[Trajectory: joint angles]
    C -->|run_trajectory| D[pib draws]
```

If you change nothing, two lines are enough:

```python
import pib3

trajectory = pib3.generate_trajectory("my_drawing.png")
trajectory.to_json("my_drawing.json")
```

The next steps do the same one by one.

---

## Step 1: The strokes

```python
import pib3

sketch = pib3.image_to_sketch("my_drawing.png")
print(f"{len(sketch)} strokes, {sketch.total_points()} points")
sketch.to_image().show()                   # what pib is going to draw
```

A drawn line becomes one stroke along its middle. A filled shape becomes its
outline. Always look at `sketch.to_image()` before you let the arm move: it is
the quickest way to see what is missing.

| Works well | Does not work |
|------------|---------------|
| line drawings, writing, icons, logos | photos of people or landscapes |
| dark on light, or light on dark | lines that are hardly darker than the paper |
| a photo of a sheet, also with a plain table around it | a sheet on a patterned cloth, or on a table nearly as light as the paper: cut the picture to the sheet first |

### If the strokes are not what you want

```python
from pib3 import ImageConfig, image_to_sketch

# pale pencil lines: everything darker than 200 of 255 counts as drawn
sketch = image_to_sketch("pencil.jpg", ImageConfig(threshold=200))

# dust and noise: leave out what is smaller than 40 pixels around
sketch = image_to_sketch("scan.png", ImageConfig(min_contour_length=40))

# the drawing is small in a big picture: let it fill the paper
sketch = image_to_sketch("logo.png", ImageConfig(crop=True))
```

All settings: [`ImageConfig`](../api/config.md#imageconfig). You can also
[make or change strokes yourself](working-with-sketches.md).

---

## Step 2: The paper

```python
import pib3
from pib3 import PaperConfig, TrajectoryConfig

config = TrajectoryConfig(paper=PaperConfig(size=0.15))      # 15 cm x 15 cm
trajectory = pib3.sketch_to_trajectory(sketch, config)

print(trajectory)
print(trajectory.metadata["paper_config"])
```

```text
Trajectory(412 waypoints, 12 joints, arm=left, success=100%)
{'start_x': -0.295, 'size': 0.15, 'center_y': -0.44, 'height_z': 0.2, ...}
```

pib3 chooses a place where the arm draws well, and `paper_config` tells where it
is, in meters from the middle of pib's torso. Put the real sheet there:

| Value | Means |
|-------|-------|
| `height_z` 0.2 | the paper lies 0.2 + 0.355 = 0.555 m above the surface that pib stands on |
| `center_y` -0.44 | its middle is 44 cm to pib's **left** (the right arm gets +0.44) |
| `start_x` -0.295 | its far edge is 29.5 cm **in front** of pib: x counts backwards |

If your table has another height, say so, and pib3 finds the place for it:

```python
config = TrajectoryConfig(paper=PaperConfig(size=0.15, height_z=0.35))
```

pib sees the drawing upright. For somebody who sits opposite, take
`PaperConfig(rotation=180)`.

!!! tip "How large, how high?"
    Up to 20 cm x 20 cm and with the paper at `height_z` from 0.1 to 0.4, both arms
    reach every corner. `success` in the printed trajectory tells how much of the
    drawing is within reach.

More about the axes: [Coordinate Systems](../architecture/coordinates.md).

---

## Step 3: The arm and the pen

```python
from pib3 import IKConfig, TrajectoryConfig

config = TrajectoryConfig(ik=IKConfig(arm="right", grip_style="pencil_grip"))
```

| `grip_style` | What touches the paper | `pen_length` |
|--------------|------------------------|--------------|
| `"index_finger"` (default) | the tip of the stretched index finger | how far a pen that is fixed to the finger goes beyond its tip; without a value: no pen |
| `"pencil_grip"` | a pencil in the fist | how far it stands out below the little finger; without a value: 0.05 (5 cm) |

`pen_length` is in meters. Measure it at your robot: if the value is 1 cm too
small, the pen presses 1 cm into the table.

pib's hand cannot point straight down everywhere. pib3 holds the finger or the
pencil as steep as the arm allows.

---

## Step 4: Draw

First in Webots, then on the robot. It is the same call:

```python
import pib3

with pib3.Robot(host="172.26.34.149") as robot:      # in Webots: pib3.Webots()
    trajectory = pib3.Trajectory.from_json("my_drawing.json")
    print(f"This takes {trajectory.duration():.0f} s")
    robot.run_trajectory(trajectory)
    robot.go_home()
```

!!! warning "Before the first drawing on the real robot"
    - Draw in the air first: put nothing under the hand, and watch the height of
      the fingertip.
    - The arm swings from its rest position to the paper, from below the table if
      it hangs there. Lift the hand first, or put the table there afterwards:
      `robot.move_hand("left", [-350, -300, 400], speed=20)`.
    - Keep the emergency stop within reach: <kbd>Space</kbd>, or
      <kbd>Ctrl</kbd>+<kbd>C</kbd> in the terminal. See
      [Safety](../getting-started/safety.md).

`run_trajectory(trajectory, rate_hz=20)` plays 20 waypoints per second. Take a
smaller number to draw more slowly.

---

## Several drawings in a row

Tell pib3 where the arm is, and it does not turn more than it needs:

```python
import pib3

first = pib3.generate_trajectory("image1.png")
second = pib3.generate_trajectory("image2.png", initial_q=first)

with pib3.Robot(host="172.26.34.149") as robot:
    robot.run_trajectory(first)
    input("Change the paper, then press Enter")
    robot.run_trajectory(second)
```

---

## Other sources of a picture

`image_to_sketch()` and `generate_trajectory()` take a file, a PIL image or a
NumPy array. So pib can draw what it sees:

```python
import pib3

with pib3.Robot(host="172.26.34.149") as robot:
    frame = robot.camera.get_frame()
    picture = frame.to_numpy()[:, :, ::-1]          # from OpenCV's BGR to RGB
    sketch = pib3.image_to_sketch(picture)
    sketch.to_image().save("what_pib_would_draw.png")
```

---

## Complete example

```python
"""pib draws a picture with a pencil in its left fist."""
import pib3
from pib3 import IKConfig, ImageConfig, PaperConfig, TrajectoryConfig

config = TrajectoryConfig(
    paper=PaperConfig(size=0.15, height_z=0.25),
    image=ImageConfig(crop=True),
    ik=IKConfig(arm="left", grip_style="pencil_grip", pen_length=0.06),
)

sketch = pib3.image_to_sketch("my_drawing.png", config.image)
sketch.to_image().save("preview.png")
print(f"{len(sketch)} strokes; look at preview.png")

trajectory = pib3.sketch_to_trajectory(sketch, config)
paper = trajectory.metadata["paper_config"]
print(f"{trajectory}, {trajectory.duration():.0f} s")
print(f"Far edge of the paper: {-100 * paper['start_x']:.0f} cm in front of pib")
print(f"Middle of the paper: {-100 * paper['center_y']:.0f} cm to pib's left")
trajectory.to_json("my_drawing.json")
```

---

## Troubleshooting

| Problem | Reason and help |
|---------|-----------------|
| `ValueError: There is nothing to draw` | No line was found. Try `ImageConfig(threshold=200)`, or `min_contour_length=0` for tiny drawings. |
| Every line is drawn twice | `trace="outline"` is set; the default `"auto"` draws lines once. |
| A shape is drawn as a single line, or a thick line as an outline | Say what you want: `ImageConfig(trace="outline")` or `"centerline"`. |
| Curves have corners | `ImageConfig(simplify_tolerance=0.5)`. |
| `RuntimeError: The left arm reaches no point of the drawing` | The paper is out of reach. Leave `start_x` and `center_y` out, and pib3 chooses the place. |
| `success` is below 100 % | Part of the paper is out of reach. Take a smaller `size` or another `height_z`. |
| The pen is above the paper, or presses into it | Correct `height_z` by the distance, or `pen_length`. |
| The drawing is mirrored | The file was made by pib3 before 0.4. Compute it again from the picture. |

---

## Next Steps

- [Controlling the Robot](controlling-robot.md) - More about moving the arms
- [Working with Sketches](working-with-sketches.md) - Make and change strokes in Python
- [Custom Configurations](custom-configurations.md) - All settings
