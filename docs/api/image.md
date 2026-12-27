# Image Processing

`image_to_sketch()` turns a picture into the strokes of a pen.

```python
import pib3

sketch = pib3.image_to_sketch("drawing.png")
print(f"{len(sketch)} strokes")
sketch.to_image().save("preview.png")          # what pib is going to draw
```

The [tutorial](../tutorials/image-to-trajectory.md) goes on from here to the
moving arm.

## What it takes

| Picture | Notes |
|---------|-------|
| path of a file | everything Pillow opens: PNG, JPEG, WebP, GIF, BMP, TIFF, ... |
| PIL image | in any mode |
| NumPy array | `(height, width)` or `(height, width, channels)`, colours in the order red, green, blue |

- Values may go from 0 to 255, from 0 to 1, or be 16-bit numbers.
- Transparent counts as white, like paper.
- A photo from a phone is turned the way it was held.
- Pictures with more than 1000 pixels at one side are made smaller first: a pen
  does not need more.

```python
import numpy as np
import pib3

picture = np.full((200, 200), 255, dtype=np.uint8)    # white
picture[95:105, 20:180] = 0                           # a black bar
print(len(pib3.image_to_sketch(picture)))             # 1: a stroke along its middle
```

## How it works

```mermaid
graph LR
    A[Picture] --> B[Brightness]
    B --> C[What is drawn?]
    C --> D[Lines]
    C --> E[Filled shapes]
    D --> F[Middle of each line]
    E --> G[Outline]
    F --> H[Simplify, sort, scale]
    G --> H
    H --> I[Sketch]
```

1. **What is drawn?** pib3 estimates how bright the bare paper is at every place,
   also if one side of a photo is darker. What is clearly darker counts as drawn.
   On a dark ground it looks for light lines instead. The drawing may reach the
   border of the picture. If a photo shows the table around the sheet, the table
   is left out; a frame around a drawing is drawn.
2. **Lines and shapes.** Where the drawing is about as thick as a pen stroke, it is
   a line; where it is much thicker, it is a filled shape. Both can be parts of the
   same figure, as in an arrow with a filled head.
3. **Strokes.** A line becomes one stroke along its middle and goes straight on at
   crossings. A shape becomes its outline.
4. **Simplify.** Points that a straight line replaces are left out
   (Douglas-Peucker, `simplify_tolerance`).
5. **Sort.** The next stroke is always the nearest one, and may begin at either end,
   so the pen travels little in the air.
6. **Scale.** Coordinates go from 0 to 1. The picture keeps its proportions.

## Settings

Most pictures need none. [`ImageConfig`](config.md#imageconfig) has them all:

```python
from pib3 import ImageConfig, image_to_sketch

# pale pencil lines
sketch = image_to_sketch("pencil.jpg", ImageConfig(threshold=200))

# much noise: leave out small things, smooth the rest
noisy = ImageConfig(min_contour_length=40, simplify_tolerance=3)
sketch = image_to_sketch("scan.png", noisy)

# fine details
fine = ImageConfig(min_contour_length=0, simplify_tolerance=0.5)
sketch = image_to_sketch("detailed.png", fine)

# the outline of everything, also of thick lines
sketch = image_to_sketch("letters.png", ImageConfig(trace="outline"))
```

## What comes out

A [`Sketch`](types.md#sketch) with the strokes in the order in which to draw them.
If nothing was found, it is empty; `len(sketch)` is 0 then.

| Mistake | Exception |
|---------|-----------|
| The file does not exist | `FileNotFoundError` |
| The file or the array is no picture | `ValueError` |
| A setting is out of range | `ValueError` |

---

## Reference

::: pib3.image.image_to_sketch
