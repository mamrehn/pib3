"""From a picture to strokes: what pib draws must look like the picture."""

import cv2
import numpy as np
import pytest
from PIL import Image

from pib3 import ImageConfig, Sketch, Stroke, image_to_sketch


def paper(height=600, width=600, brightness=255):
    return np.full((height, width), brightness, np.uint8)


def drawn(*lines, thickness=4, image=None):
    image = paper() if image is None else image
    for start, end in lines:
        cv2.line(image, start, end, 0, thickness)
    return image


def house(thickness):
    return drawn(((150, 280), (450, 280)), ((450, 280), (450, 520)), ((450, 520), (150, 520)),
                 ((150, 520), (150, 280)), ((150, 280), (300, 130)), ((300, 130), (450, 280)),
                 ((150, 280), (450, 520)), ((450, 280), (150, 520)), thickness=thickness)


def photo(image, noise=6):
    """The picture as a phone sees it: large, noisy, and darker at one side."""
    image = cv2.resize(image, (2400, 2400), interpolation=cv2.INTER_CUBIC)
    y, x = np.mgrid[0:1:2400j, 0:1:2400j]
    light = (60 + image / 255.0 * 150) * (1.0 - 0.45 * (0.6 * x + 0.4 * y))
    return np.clip(light + np.random.default_rng(0).normal(0, noise, image.shape), 0, 255).astype(np.uint8)


def farthest(sketch, image, margin=0.05):
    """How far the strokes and the drawn lines are apart at most, in pixels of the picture.

    In both directions: nothing invented, and nothing left out.
    """
    height, width = image.shape[:2]
    size, scale = max(height, width), 1 - 2 * margin
    painted = np.array(sketch.to_image(size=size, line_width=1).convert("L")) < 128
    shape = np.array([[scale, 0, (size - scale * width) / 2], [0, scale, (size - scale * height) / 2]])
    ink = cv2.warpAffine((image < 128).astype(np.uint8), shape, (size, size)) > 0
    far = [cv2.distanceTransform((~mask).astype(np.uint8), cv2.DIST_L2, 5) for mask in (ink, painted)]
    return float(far[0][painted].max()), float(far[1][ink].max())


# ==================== lines ====================


@pytest.mark.parametrize("thickness", [1, 2, 3, 6, 12, 25])
def test_a_straight_line_is_one_stroke(thickness):
    """Thin ones used to vanish, thick ones were drawn twice."""
    sketch = image_to_sketch(drawn(((100, 300), (500, 340)), thickness=thickness))
    assert len(sketch) == 1
    stroke = sketch[0]
    assert len(stroke) == 2 and not stroke.closed
    drawn_length = 401.4 + thickness if thickness > 1 else 401.4    # OpenCV's lines have round ends
    assert stroke.length() == pytest.approx(0.9 * drawn_length / 600, abs=0.01)


@pytest.mark.parametrize("thickness", [3, 8, 16])
def test_a_house_is_drawn_line_by_line(thickness):
    image = house(thickness)
    sketch = image_to_sketch(image)
    assert len(sketch) <= 5
    invented, left_out = farthest(sketch, image)
    assert invented <= 2 and left_out <= thickness + 3


def test_a_circle_is_one_closed_stroke():
    image = paper()
    cv2.circle(image, (300, 300), 150, 0, 8)
    sketch = image_to_sketch(image)
    assert len(sketch) == 1 and sketch[0].closed
    assert sketch.total_length() == pytest.approx(0.9 * 2 * np.pi * 150 / 600, rel=0.03)


def test_lines_go_straight_on_where_they_cross():
    sketch = image_to_sketch(drawn(((100, 100), (500, 500)), ((500, 120), (100, 480)), thickness=9))
    assert sorted(len(stroke) for stroke in sketch) == [2, 2]


def test_a_corner_does_not_lift_the_pen():
    sketch = image_to_sketch(drawn(((100, 100), (100, 500)), ((100, 500), (500, 500)), thickness=20))
    assert len(sketch) == 1


def test_a_dot_is_a_dot():
    """The dot of an i, whatever its size and shape."""
    for radius in (3, 4, 5, 8):
        image = drawn(((300, 250), (300, 450)), thickness=8)
        cv2.circle(image, (300, 180), radius, 0, -1)
        sketch = image_to_sketch(image)
        assert sorted(len(stroke) for stroke in sketch) == [1, 2], radius
    image = paper()
    cv2.rectangle(image, (300, 200), (313, 210), 0, -1)
    assert len(image_to_sketch(image)[0]) == 1


# ==================== shapes ====================


def test_a_filled_shape_is_its_outline():
    image = paper()
    cv2.rectangle(image, (150, 200), (450, 400), 0, -1)
    sketch = image_to_sketch(image)
    assert len(sketch) == 1 and sketch[0].closed and len(sketch[0]) == 4
    assert sketch.total_length() == pytest.approx(0.9 * 1000 / 600, rel=0.02)


def test_a_line_at_a_shape_stays_a_line():
    """A balloon on its string."""
    image = drawn(((300, 280), (300, 560)), thickness=6)
    cv2.circle(image, (300, 180), 100, 0, -1)
    sketch = image_to_sketch(image)
    assert sorted((len(stroke) == 2, stroke.closed) for stroke in sketch) == [(False, True), (True, False)]


def test_the_way_of_tracing_can_be_chosen():
    image = drawn(((100, 300), (500, 300)), thickness=12)
    outline = image_to_sketch(image, ImageConfig(trace="outline"))
    assert outline[0].closed and outline.total_length() == pytest.approx(1.2, abs=0.1)
    thin = image_to_sketch(drawn(((100, 300), (500, 300)), thickness=2), ImageConfig(trace="outline"))
    assert len(thin) == 1, "a thin line has an outline too"
    square = paper()
    cv2.rectangle(square, (200, 200), (400, 400), 0, -1)
    assert not image_to_sketch(square, ImageConfig(trace="centerline"))[0].closed


# ==================== paper and ink ====================


def test_a_photo_of_a_drawing():
    image = house(6)
    sketch = image_to_sketch(photo(image))
    assert len(sketch) <= 6
    invented, left_out = farthest(sketch, image)
    assert invented <= 3 and left_out <= 10


def test_a_pencil_on_grey_paper():
    image = paper(brightness=225)
    cv2.line(image, (100, 300), (500, 340), 165, 4)
    assert len(image_to_sketch(image)) == 1


@pytest.mark.parametrize("color", [(255, 0, 0), (0, 160, 0), (0, 0, 255), (255, 140, 0)])
def test_colours(color):
    image = np.full((400, 400, 3), 255, np.uint8)
    cv2.line(image, (50, 100), (350, 300), color, 6)
    assert len(image_to_sketch(image)) == 1


def test_light_lines_on_a_dark_ground():
    image = paper(brightness=30)
    cv2.line(image, (100, 300), (500, 340), 230, 8)
    assert len(image_to_sketch(image)) == 1
    assert len(image_to_sketch(image, ImageConfig(threshold=128))) == 1
    assert len(image_to_sketch(image, ImageConfig(threshold=128, auto_foreground=False))[0]) > 2


def cut_out(image):
    """The picture without the empty paper around the drawing."""
    rows, columns = np.nonzero(image < 128)
    return image[rows.min():rows.max() + 1, columns.min():columns.max() + 1]


@pytest.mark.parametrize("light_on_dark", [False, True])
def test_a_drawing_may_reach_the_border(light_on_dark):
    """What the border shows most of was taken for the paper, and often nothing was left."""
    image = cut_out(house(8))
    sketch = image_to_sketch(255 - image if light_on_dark else image)
    assert len(sketch) <= 5
    invented, left_out = farthest(sketch, image)
    assert invented <= 3 and left_out <= 11


def test_a_shape_cut_off_by_the_border():
    image = drawn(((60, 200), (120, 130)), ((60, 260), (200, 480)), thickness=5)
    cv2.circle(image, (330, 60), 150, 60, -1)
    sketch = image_to_sketch(image)
    assert sorted(stroke.closed for stroke in sketch) == [False, False, True]
    assert farthest(sketch, image)[0] <= 2


@pytest.mark.parametrize("light_on_dark", [False, True])
def test_a_drawing_that_fills_the_picture(light_on_dark):
    """There is more ink than paper; a disc has no empty corner of its own."""
    disc = paper(400, 400)
    cv2.circle(disc, (200, 200), 199, 0, -1)
    sketch = image_to_sketch(255 - disc if light_on_dark else disc)
    assert len(sketch) == 1 and sketch.total_length() == pytest.approx(0.9 * np.pi, rel=0.03)

    letters = paper(400, 700)
    cv2.putText(letters, "PIB", (20, 330), cv2.FONT_HERSHEY_SIMPLEX, 10, 0, 60)
    around = 0 if light_on_dark else 60                    # tight: nobody could say what is paper
    letters = np.pad(cut_out(letters), 60 - around, constant_values=255)
    sketch = image_to_sketch(255 - letters if light_on_dark else letters)
    assert len(sketch) == 6, "three letters and three holes"
    assert farthest(sketch, letters)[0] <= 3


@pytest.mark.parametrize("thickness", [2, 6, 14])
def test_a_frame_is_a_line_like_others(thickness):
    """A frame right at the border was taken for the paper."""
    image = house(6)
    cv2.rectangle(image, (0, 0), (599, 599), 0, 2 * thickness - 1)      # half of it is outside
    sketch = image_to_sketch(image)
    alone = image_to_sketch(house(6))
    assert len(sketch) == len(alone) + 1
    assert sketch.total_length() - alone.total_length() == pytest.approx(0.9 * 4, abs=0.1)
    grid = drawn(((0, 300), (600, 300)), ((300, 0), (300, 600)), thickness=8)
    cv2.rectangle(grid, (0, 0), (599, 599), 0, 15)
    assert image_to_sketch(grid).total_length() == pytest.approx(0.9 * 6, abs=0.15)


def test_a_line_along_the_border_is_not_thicker_than_others():
    image = paper()
    image[:24] = 0
    assert [len(stroke) for stroke in image_to_sketch(image)] == [2]


@pytest.mark.parametrize("table", [40, 120])
def test_the_table_around_a_sheet_is_left_out(table):
    """Every line was drawn twice, and the edge of the sheet with it."""
    sheet = 255 - (255 - house(6)) // 8 * 7                                # black is never black
    turned = cv2.getRotationMatrix2D((300, 300), 5, 0.7)
    image = photo(cv2.warpAffine(sheet, turned, (600, 600), borderValue=table), noise=3)
    sketch = image_to_sketch(image)
    alone = image_to_sketch(house(6))
    assert len(sketch) <= len(alone) + 1
    assert sketch.total_length() == pytest.approx(0.7 * alone.total_length(), rel=0.05)
    # An empty card is a drawing itself: light on dark.
    card = np.pad(paper(300, 300), 100, constant_values=table)
    assert [len(stroke) for stroke in image_to_sketch(card)] == [4]


def test_a_wooden_table_is_left_out():
    """The grain of the wood was drawn."""
    y, x = np.mgrid[0:600, 0:600]
    wood = (145 + 14 * np.sin(y / 6 + 2.5 * np.sin(x / 90))).astype(np.uint8)
    turned = cv2.getRotationMatrix2D((300, 300), 5, 0.7)
    sheet = cv2.warpAffine(house(6), turned, (600, 600), flags=cv2.INTER_NEAREST, borderValue=1)
    sketch = image_to_sketch(photo(np.where(sheet == 1, wood, sheet), noise=3))
    alone = image_to_sketch(house(6))
    assert len(sketch) <= len(alone) + 1
    assert sketch.total_length() == pytest.approx(0.7 * alone.total_length(), rel=0.05)


@pytest.mark.parametrize("cut_off", [0, 560])
def test_a_ring_that_fills_a_photo_is_no_table(cut_off):
    """The paper inside was taken for a sheet, and the ring for the table around it."""
    ring = paper(300, 300)
    cv2.circle(ring, (150, 150), 140, 0, 20)
    sketch = image_to_sketch(photo(ring, noise=3)[:, cut_off:])
    assert len(sketch) <= 2 and sketch.total_length() > 1.8


def test_half_a_disc_that_fills_the_picture():
    """The corners beside it were drawn instead."""
    half = paper(400, 400)
    cv2.circle(half, (200, 200), 199, 0, -1)
    sketch = image_to_sketch(half[:, :220])
    assert len(sketch) == 1 and sketch[0].closed
    assert farthest(sketch, half[:, :220])[0] <= 3


def test_empty_paper_has_no_lines():
    assert len(image_to_sketch(paper())) == 0
    assert len(image_to_sketch(paper(brightness=0))) == 0
    blank = photo(paper())
    assert len(image_to_sketch(blank)) == 0, "noise is no drawing"


def test_a_threshold_counts_what_is_darker():
    image = paper()
    cv2.line(image, (100, 200), (500, 200), 90, 6)
    cv2.line(image, (100, 400), (500, 400), 160, 6)
    assert len(image_to_sketch(image, ImageConfig(threshold=128))) == 1
    assert len(image_to_sketch(image, ImageConfig(threshold=200))) == 2


# ==================== files and arrays ====================


def test_every_kind_of_picture_gives_the_same(tmp_path):
    gray = house(6)
    expected = image_to_sketch(gray).to_dict()["strokes"]
    rgb = np.repeat(gray[:, :, None], 3, axis=2)
    clear = np.dstack([np.zeros_like(rgb), 255 - gray])            # black ink on nothing
    wide = gray.astype(np.uint16) * 257
    file, deep = tmp_path / "house.png", tmp_path / "deep.png"
    Image.fromarray(gray).save(file)
    Image.fromarray(wide).save(deep)
    for picture in (rgb, clear, gray[:, :, None], np.dstack([gray, np.full_like(gray, 255)]),
                    gray / 255.0, gray > 128, (gray > 128).astype(np.uint8), wide, wide.astype(np.int32),
                    file, str(file), deep, Image.open(file), Image.open(file).convert("P"),
                    Image.open(file).convert("1"), Image.open(file).convert("CMYK")):
        assert image_to_sketch(picture).to_dict()["strokes"] == expected


def test_a_photo_held_upright_is_upright(tmp_path):
    """Phones save how the picture is to be turned."""
    image = drawn(((100, 50), (100, 350)), image=paper(400, 600))
    exif = Image.Exif()
    exif[0x0112] = 6                                                # turn it 90 degrees to the right
    file = tmp_path / "photo.jpg"
    Image.fromarray(image).save(file, exif=exif)
    sketch = image_to_sketch(file)
    assert sketch.source_size == (400, 600)
    (u0, v0), (u1, v1) = sketch[0].points
    assert v0 == pytest.approx(v1, abs=0.02) and abs(u1 - u0) > 0.3, "the line lies now"


@pytest.mark.parametrize("picture", [np.zeros((3, 40, 40)), np.zeros(10), np.zeros((0, 5)), 7, None])
def test_what_is_no_picture_gets_a_message(picture):
    with pytest.raises(ValueError, match="A picture"):
        image_to_sketch(picture)


def test_a_damaged_file_says_so(tmp_path):
    text = tmp_path / "text.png"
    text.write_text("no picture", encoding="utf-8")
    half = tmp_path / "half.png"
    Image.fromarray(house(4)).save(half)
    half.write_bytes(half.read_bytes()[:400])                       # the download broke off
    for file in (text, half):
        with pytest.raises(ValueError, match=f"{file.name} is not a picture, or damaged"):
            image_to_sketch(file)


def test_a_missing_file():
    with pytest.raises(FileNotFoundError):
        image_to_sketch("there_is_no_such_file.png")


@pytest.mark.parametrize("config, message", [
    (ImageConfig(trace="middle"), "centerline"),
    (ImageConfig(threshold="otsu"), "auto"),
    (ImageConfig(margin=0.6), "margin"),
])
def test_wrong_settings_get_a_message(config, message):
    with pytest.raises(ValueError, match=message):
        image_to_sketch(paper(), config)


@pytest.mark.parametrize("trace", ["auto", "centerline", "outline"])
def test_strange_pictures_do_no_harm(trace):
    rng = np.random.default_rng(4)
    for shape in ((1, 1), (1, 50), (50, 1), (3, 3), (40, 60), (200, 150)):
        for image in (np.zeros(shape, np.uint8), rng.integers(0, 256, shape, np.uint8),
                      (rng.random(shape) > 0.9) * np.uint8(255), (rng.random(shape) > 0.4) * np.uint8(255)):
            for threshold in ("auto", 128):
                sketch = image_to_sketch(image, ImageConfig(trace=trace, threshold=threshold, min_contour_length=1))
                for stroke in sketch:
                    assert np.isfinite(stroke.points).all()
                    assert (stroke.points > 0).all() and (stroke.points < 1).all()


# ==================== place, size and order ====================


def test_the_picture_keeps_its_place_and_proportions():
    image = drawn(((100, 50), (500, 50)), image=paper(300, 600))
    sketch = image_to_sketch(image, ImageConfig(margin=0.1))
    left, top, right, bottom = sketch.bounds()
    assert (left, right) == pytest.approx((0.1 + 0.8 * 100 / 600, 0.1 + 0.8 * 500 / 600), abs=0.01)
    assert top == bottom == pytest.approx(0.3 + 0.8 * 50 / 600, abs=0.01), "a wide picture lies in the middle"


def test_a_small_drawing_can_fill_the_paper():
    image = drawn(((50, 60), (110, 60)), ((110, 60), (110, 90)))
    left, top, right, bottom = image_to_sketch(image, ImageConfig(crop=True, margin=0.1)).bounds()
    assert (left, right) == pytest.approx((0.1, 0.9), abs=0.02)
    assert (top + bottom) / 2 == pytest.approx(0.5, abs=0.02)


def test_the_pen_travels_little_in_the_air():
    image = paper()
    for i in range(8):
        cv2.line(image, (60, 60 + 65 * i), (540, 60 + 65 * i), 0, 4)
    cv2.circle(image, (300, 90), 14, 0, 3)

    def air(sketch):
        ends = [(s.points[0], s.points[0] if s.closed else s.points[-1]) for s in sketch]
        return sum(np.linalg.norm(b[0] - a[1]) for a, b in zip(ends, ends[1:]))

    ordered = image_to_sketch(image)
    assert air(ordered) < 0.6 * air(image_to_sketch(image, ImageConfig(optimize_path_order=False)))
    assert ordered[0].points[0] == pytest.approx([0.14, 0.14], abs=0.02), "it begins at the top left"


def test_specks_are_left_out():
    image = drawn(((100, 300), (500, 340)))
    image[100, 100] = image[450:452, 200:202] = 0
    assert len(image_to_sketch(image)) == 1


# ==================== the preview ====================


def test_a_sketch_can_be_looked_at():
    sketch = Sketch([Stroke([[0.2, 0.2], [0.8, 0.2]]), Stroke([[0.5, 0.7]]),
                     Stroke([[0.2, 0.4], [0.4, 0.4], [0.4, 0.6]], closed=True), Stroke(np.empty((0, 2)))])
    image = np.array(sketch.to_image(size=200, line_width=4).convert("L"))
    assert image.shape == (200, 200)
    assert image[40, 100] == 0 and image[140, 100] == 0 and image[100, 60] == 0
    assert image[180, 20] == 255
