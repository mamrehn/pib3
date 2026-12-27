# Working with Sketches

Draw without a picture file: make strokes in Python, change them, combine them.

## Objectives

By the end of this tutorial, you will:

- know what a sketch and a stroke are
- make shapes with a few lines of Python
- let pib write a text
- change, combine and save sketches

## Prerequisites

- pib3 installed: `pip install "pib3 @ git+https://github.com/mamrehn/pib3.git"`

---

## Sketch and stroke

A **stroke** is a line that pib draws without lifting the pen: a list of points. A
**sketch** is a list of strokes, drawn in that order.

Points go from 0 to 1, whatever the size of the paper: `(0, 0)` is the top left
corner, `(1, 1)` the bottom right one. So y counts **downwards**.

```python
from pib3 import Sketch, Stroke

roof = Stroke([[0.2, 0.5], [0.5, 0.2], [0.8, 0.5]])
walls = Stroke([[0.2, 0.5], [0.8, 0.5], [0.8, 0.9], [0.2, 0.9]], closed=True)

house = Sketch([roof, walls])
house.to_image().show()                  # look at it
```

`closed=True` leads the pen from the last point back to the first.

---

## Shapes

Anything that you can compute becomes a stroke:

```python
import numpy as np
from pib3 import Sketch, Stroke


def around(x, y, radius, angle):
    """Points around (x, y): angle 0 is above it, and it goes on clockwise."""
    return np.column_stack([x + radius * np.sin(angle), y - radius * np.cos(angle)])


def circle(x, y, radius, corners=40):
    angle = np.linspace(0, 2 * np.pi, corners, endpoint=False)
    return Stroke(around(x, y, radius, angle), closed=True)


def star(x, y, outer, inner, tips=5):
    angle = np.linspace(0, 2 * np.pi, 2 * tips, endpoint=False)
    radius = np.where(np.arange(2 * tips) % 2, inner, outer)
    return Stroke(around(x, y, radius, angle), closed=True)


def spiral(x, y, radius, turns=4):
    angle = np.linspace(0, 2 * np.pi * turns, 40 * turns)
    return Stroke(around(x, y, radius * angle / angle[-1], angle))


sketch = Sketch([star(0.5, 0.5, 0.45, 0.2), circle(0.5, 0.5, 0.15)])
sketch.add_stroke(spiral(0.5, 0.5, 0.12))
sketch.to_image().save("star.png")
```

---

## Writing

Pillow paints the text, and pib3 finds the strokes in it:

```python
from PIL import Image, ImageDraw, ImageFont
from pib3 import ImageConfig, image_to_sketch


def write(text):
    """The strokes of a text, as large as the paper allows."""
    font = ImageFont.load_default(200)
    left, top, right, bottom = font.getbbox(text)
    size = (int(right - left) + 40, int(bottom - top) + 40)
    picture = Image.new("L", size, 255)
    ImageDraw.Draw(picture).text((20 - left, 20 - top), text, font=font, fill=0)
    return image_to_sketch(picture, ImageConfig(crop=True, trace="centerline"))


write("pib").to_image().show()
```

`trace="centerline"` draws each letter with single lines; with `trace="outline"`
pib draws around the letters. The built-in font has no ä, ö, ü and ß: use
`ImageFont.truetype("DejaVuSans.ttf", 200)` or another font of your computer.

---

## Looking inside

```python
sketch = write("pib")

print(len(sketch))                 # number of strokes
print(sketch.total_length())       # of all lines; 1 is the width of the paper
print(sketch.bounds())             # left, top, right, bottom

for stroke in sketch:
    print(len(stroke), "points, from", stroke.start(), "to", stroke.end())

first, last = sketch[0], sketch[-1]
print(first.length(), last.closed)
```

`bounds()` raises a `ValueError` if the sketch is empty.

---

## Changing sketches

A stroke's `points` are a NumPy array with one row `[x, y]` for each point:

```python
import numpy as np
from pib3 import Sketch, Stroke


def place(sketch, x, y, size):
    """The sketch, smaller and with its top left corner at (x, y)."""
    return Sketch([Stroke(stroke.points * size + [x, y], stroke.closed)
                   for stroke in sketch])


def turn(sketch, degrees):
    """The sketch, turned clockwise around the middle of the paper."""
    c, s = np.cos(np.radians(degrees)), np.sin(np.radians(degrees))
    turned = [[c, s], [-s, c]]
    return Sketch([Stroke((stroke.points - 0.5) @ turned + 0.5, stroke.closed)
                   for stroke in sketch])


def without_short_strokes(sketch, shortest):
    return Sketch([stroke for stroke in sketch if stroke.length() >= shortest])


# a sheet with four small pictures
sheet = Sketch()
for x in (0.0, 0.5):
    for y in (0.0, 0.5):
        for stroke in place(house, x, y, 0.5):
            sheet.add_stroke(stroke)
```

pib draws the strokes in the order of the list. `image_to_sketch` sorts them so
that the pen travels little. If you combine sketches, keep together what is close
together.

---

## Saving

```python
import json
from pib3 import Sketch

with open("house.json", "w", encoding="utf-8") as file:
    json.dump(house.to_dict(), file)

with open("house.json", encoding="utf-8") as file:
    house = Sketch.from_dict(json.load(file))
```

```json
{
  "strokes": [
    {"points": [[0.2, 0.5], [0.5, 0.2], [0.8, 0.5]], "closed": false},
    {"points": [[0.2, 0.5], [0.8, 0.5], [0.8, 0.9], [0.2, 0.9]], "closed": true}
  ],
  "source_size": null
}
```

---

## Drawing

```python
import pib3

trajectory = pib3.sketch_to_trajectory(house)
print(trajectory, f"{trajectory.duration():.0f} s")
print(trajectory.metadata["paper_config"])            # where the paper has to lie
trajectory.to_json("house_drawing.json")
```

How it goes on from there: [Image to Trajectory](image-to-trajectory.md#step-2-the-paper).

---

## Next Steps

- [Image to Trajectory](image-to-trajectory.md) - The paper, the pen, and the robot
- [Custom Configurations](custom-configurations.md) - All settings
- [API Reference: Types](../api/types.md) - Everything a `Stroke` and a `Sketch` can do
