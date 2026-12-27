# Coordinate Systems

Where is "35 cm in front of pib"? This page says how pib3 counts: around the
robot, on the paper, in a picture and in the camera's image.

| Frame | Used by | Unit | Zero is | Directions |
|-------|---------|------|---------|------------|
| [Torso](#around-the-robot-the-torso-frame) | `move_hand`, `solve_ik`, `forward_kinematics` | mm | middle of pib's torso | x **backwards**, y to pib's right, z up |
| [Paper](#on-the-paper) | `PaperConfig` | **m** | middle of pib's torso | the same |
| [Picture](#in-a-picture-or-sketch) | `Sketch`, `Stroke` | 0 to 1 | top left | x to the right, y **down** |
| [Camera image](#in-the-cameras-image) | `det.bbox`, landmarks | 0 to 1 | top left | x to the right, y **down** |

Angles of joints have a page of their own: [Unit Conventions](units.md).

## Around the robot: the torso frame

The developers of pib put the zero point into the middle of the robot's torso.
pib3 counts the same way, so numbers from the pib SDK fit.

<svg viewBox="0 0 700 330" role="img" aria-label="The torso frame, from above and from the left side" style="max-width: 44rem; width: 100%; height: auto; font: 13px sans-serif">
  <defs>
    <marker id="tip" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path d="M0 0 L10 5 L0 10 z" fill="var(--md-accent-fg-color)"/></marker>
  </defs>
  <g fill="var(--md-default-fg-color)" stroke="none">
    <text x="20" y="20" font-weight="bold">From above</text>
    <text x="390" y="20" font-weight="bold">From pib's left</text>
  </g>
  <!-- from above: 1 mm = 0.25 px, zero at (190, 230); right = y, down = x -->
  <g stroke="var(--md-default-fg-color)" fill="none" stroke-width="1.5">
    <rect x="152" y="203" width="76" height="52" rx="10" fill="var(--md-default-fg-color--lightest)"/>
    <circle cx="190" cy="222" r="22" fill="var(--md-default-bg-color)"/>
    <path d="M184 201 L190 194 L196 201"/>
    <circle cx="135" cy="232" r="9"/>
    <circle cx="245" cy="232" r="9"/>
  </g>
  <g stroke="var(--md-accent-fg-color)" stroke-width="2.5">
    <line x1="190" y1="230" x2="190" y2="302" marker-end="url(#tip)"/>
    <line x1="190" y1="230" x2="318" y2="230" marker-end="url(#tip)"/>
  </g>
  <rect x="67.500" y="162.500" width="25" height="25" fill="var(--md-primary-fg-color)" opacity="0.7"/>
  <circle cx="140" cy="142.500" r="4" fill="var(--md-primary-fg-color)"/>
  <g fill="var(--md-default-fg-color)">
    <text x="198" y="300">+x backwards</text>
    <text x="262" y="222">+y right</text>
    <text x="20" y="206">paper (default)</text>
    <text x="100" y="130">[-350, -200, 400]</text>
    <text x="166" y="184">front</text>
  </g>
  <!-- from the left side: zero at (520, 215); right = x, up = z -->
  <g stroke="var(--md-default-fg-color)" fill="none" stroke-width="1.5">
    <rect x="493" y="75" width="53" height="215" rx="10" fill="var(--md-default-fg-color--lightest)"/>
    <rect x="497" y="35" width="50" height="38" rx="12" fill="var(--md-default-bg-color)"/>
    <line x1="470" y1="303.700" x2="575" y2="303.700"/>
    <line x1="505" y1="290" x2="505" y2="303.700"/><line x1="535" y1="290" x2="535" y2="303.700"/>
    <circle cx="521" cy="95" r="9" fill="var(--md-default-bg-color)"/>
  </g>
  <g stroke="var(--md-accent-fg-color)" stroke-width="2.5">
    <line x1="520" y1="215" x2="600" y2="215" marker-end="url(#tip)"/>
    <line x1="520" y1="215" x2="520" y2="128" marker-end="url(#tip)"/>
  </g>
  <rect x="452.500" y="163" width="25" height="4" fill="var(--md-primary-fg-color)" opacity="0.7"/>
  <circle cx="432.500" cy="115" r="4" fill="var(--md-primary-fg-color)"/>
  <g fill="var(--md-default-fg-color)">
    <text x="606" y="219">+x backwards</text>
    <text x="552" y="140">+z up</text>
    <text x="552" y="99">shoulder: z = 480</text>
    <text x="552" y="322">pib stands at z = -355</text>
    <text x="378" y="184">paper: z = 200</text>
    <text x="372" y="104">[-350, -200, 400]</text>
  </g>
</svg>

| Axis | Counts | So |
|------|--------|----|
| x | **backwards** | a place in front of pib has a **negative** x |
| y | to pib's right | pib's left hand is at a negative y |
| z | up | the shoulders are at z = 480, the bottom of pib's base is at z = -355 |

```python
from pib3 import solve_ik

# 35 cm in front of pib, 20 cm to its left, 40 cm above the middle
place = [-350, -200, 400]
print(solve_ik("left", place).reached)
```

!!! tip "Measure from the floor"
    The middle of the torso cannot be touched with a ruler. For heights, measure
    from the surface that pib stands on and subtract 355 mm: a box that is
    555 mm high has its top at z = 200. For x and y, measure from the middle
    between the shoulders.

`robot.get_hand_position("left")` tells where the fingertip is right now. Move the
arm with `set_joint`, read the numbers, and compare them with a ruler. (Pushing the
arm by hand changes nothing there: pib's servos do not report where they are.)

### In Webots

A Webots world has its own axes, in meters. If pib stands at the world's zero
point without being turned:

```python
def to_world(xyz_mm):
    """A place of the torso frame in the Webots world, in meters."""
    x, y, z = xyz_mm
    return [(-y - 13) / 1000, (x + 5) / 1000, (z + 355) / 1000]


print(to_world([-350, -200, 400]))      # [0.187, -0.345, 0.755]
```

pib looks along the world's -y axis then. If you moved or turned the robot in the
world, move and turn the result the same way.

## On the paper

[`PaperConfig`](../api/config.md#paperconfig) uses the torso frame too, but in
**meters**. The paper is square and lies flat; its `start_x` is the edge that is
*far* from pib.

```python
import pib3
from pib3 import PaperConfig, TrajectoryConfig

config = TrajectoryConfig(paper=PaperConfig(size=0.15))   # pib3 finds a place
trajectory = pib3.generate_trajectory("drawing.png", config=config)
print(trajectory.metadata["paper_config"])
```

```text
{'start_x': -0.295, 'size': 0.15, 'center_y': -0.44, 'height_z': 0.2,
 'drawing_scale': 0.8, 'rotation': 0.0}
```

Put the real paper there: its middle is 44 cm to pib's left and 22 cm in front
(-0.295 + 0.15 / 2 = -0.22), 55.5 cm above the surface that pib stands on.

pib sees its drawing upright: the top of the picture is at the far edge, the left
side of the picture is on pib's left.

```text
              far from pib
          start_x ┌─────────┐
                  │   top   │
   pib's left     │ left    │     pib's right
                  │         │
start_x + size    └─────────┘
              ↑ center_y (middle)
                   pib
```

`rotation=180` turns the picture round for somebody who faces pib.

A point `(u, v)` of the picture lands here, if `rotation` is 0:

```python
def on_the_paper(u, v, paper):
    """Where the point (u, v) of a sketch lies on the paper, in meters."""
    scale = paper["size"] * paper["drawing_scale"]
    x = paper["start_x"] + paper["size"] / 2 + (v - 0.5) * scale
    y = paper["center_y"] + (u - 0.5) * scale
    return x, y, paper["height_z"]
```

You rarely need this. `trajectory.hand_path()` gives the whole way of the
fingertip or the pencil in mm, also up and down between the strokes:

```python
way = trajectory.hand_path()
print(way.min(axis=0), way.max(axis=0))     # the box in which the tip moves
```

## In a picture or sketch

A picture file counts pixels from the top left. A
[`Sketch`](../api/types.md#sketch) has the same directions, but counts from 0 to
1, whatever the size of the picture:

| Point | Where |
|-------|-------|
| `(0, 0)` | top left |
| `(1, 0)` | top right |
| `(0, 1)` | bottom left |
| `(0.5, 0.5)` | middle |

A picture that is not square keeps its proportions and lies in the middle, with
empty space at two sides.

## In the camera's image

`det.bbox`, hands and poses count from 0 to 1 as well: x to the right, y down.
The right side of the image is pib's right.

The [camera frame](../api/kinematics.md#from-the-camera-to-the-torso) of the pib
SDK is another one: it is in mm and counts x to the *left* and y *up*.

## Common mistakes

| What happens | Why |
|--------------|-----|
| "The left hand cannot get to [350, -200, 400]" | x counts backwards: 35 cm in front is `-350` |
| The hand is 1000 times too far away | `PaperConfig` is in meters, `move_hand` and `solve_ik` are in millimetres |
| The paper is out of reach | it lies too far away, too low or on the other arm's side; leave `start_x` and `center_y` at `None` |
| The left arm cannot reach places on the right | pib's own body is in the way: take the right arm |
