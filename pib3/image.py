"""From a picture to the strokes of a pen.

A drawn line becomes one stroke along its middle, a filled shape becomes its
outline. See :func:`image_to_sketch`.
"""

from functools import lru_cache
from pathlib import Path
from typing import Dict, List, Optional, Tuple, Union

import numpy as np

from .config import ImageConfig
from .types import Sketch, Stroke

try:
    from PIL import Image, ImageOps
    HAS_PIL = True
except ImportError:
    HAS_PIL = False

try:
    import cv2
    HAS_CV2 = True
except ImportError:             # also on a Linux without a desktop: libGL is missing
    HAS_CV2 = False

# A pen needs no more pixels than this; photos are made smaller first.
_LARGEST = 1000

# Points (N, 2) as x, y in pixels, and whether the last leads back to the first.
_Line = Tuple[np.ndarray, bool]


def _check_dependencies() -> None:
    for available, module, package in ((HAS_PIL, "PIL", "Pillow"), (HAS_CV2, "cv2", "opencv-python")):
        if not available:
            raise ImportError(
                f"Pictures need {package}, but `import {module}` fails here. "
                f"Install it with: pip install {package}"
            )


# ==================== the picture ====================


def _to_gray(image) -> np.ndarray:
    """Any picture as its brightness (H, W): 0 is black, 255 is white."""
    if isinstance(image, (str, Path)):
        try:
            with Image.open(image) as file:
                return _to_gray(file)
        except (OSError, SyntaxError) as exc:
            if getattr(exc, "errno", None) is not None:
                raise                                     # not found, not allowed, ...
            raise ValueError(f"{image} is not a picture, or damaged: {exc}") from exc
    if isinstance(image, Image.Image):
        image = ImageOps.exif_transpose(image)            # phones store how they were held
        if image.mode[0] not in "IF":                     # those hold 16 or 32 bits per pixel
            clear = "A" in image.mode or image.mode == "P" or "transparency" in image.info
            image = image.convert("RGBA" if clear else "RGB")
        image = np.asarray(image)
    if not isinstance(image, np.ndarray):
        raise ValueError(f"A picture is a file, a numpy array or a PIL image; got {type(image).__name__}.")
    if image.ndim not in (2, 3) or not image.size or (image.ndim == 3 and image.shape[2] > 4):
        raise ValueError(f"A picture has the shape (height, width) or (height, width, 1 to 4); got {image.shape}.")

    values: np.ndarray = np.nan_to_num(image.astype(np.float32))
    largest = float(values.max())
    if largest <= 1.0 + 1e-6:
        values = values * 255.0                           # shares, or a mask of 0 and 1
    elif largest > 255.0:
        values = values / 257.0                           # 16 bits: 65535 is white
    values = np.clip(values, 0.0, 255.0)
    if values.ndim == 2:
        return values
    channels = values.shape[2]
    gray: np.ndarray = values[:, :, 0]
    if channels > 2:
        gray = values[:, :, :3] @ np.array([0.299, 0.587, 0.114], np.float32)
    if channels in (2, 4):                                # transparent is white, like paper
        opaque = values[:, :, -1] / 255.0
        gray = gray * opaque + 255.0 * (1.0 - opaque)
    return gray


def _paper_brightness(gray: np.ndarray) -> np.ndarray:
    """The brightness that the bare paper has at every pixel.

    A photo is darker at one side than at the other. A bent surface follows
    that: it begins with some places, and goes on with everything that is as
    bright. Paper surrounds a drawing, so it begins at the picture's border.
    But a drawing may touch the border, or a table may be there. So there are
    several beginnings, each with another brightness, and the surface wins
    that fits most of the border and of the picture.
    """
    # 48 x 48 places with the brightness that most of each has: thin lines do not count.
    places = cv2.resize(gray, (240, 240), interpolation=cv2.INTER_AREA).reshape(48, 5, 48, 5)
    small = np.median(places, axis=(1, 3)).astype(float).ravel()
    y, x = np.mgrid[-1:1:48j, -1:1:48j].reshape(2, -1)
    terms = np.stack([np.ones_like(x), x, y, x * y, x * x, y * y], axis=1)
    inwards = np.round(23.5 * (1.0 - np.maximum(np.abs(x), np.abs(y)))).astype(int)    # 0: at the border
    border = inwards == 0
    levels = [*np.quantile(small[border], (0.1, 0.3, 0.5, 0.7, 0.9)), *np.quantile(small, (0.3, 0.5, 0.7, 0.9))]

    def at_every_pixel(surface: np.ndarray) -> np.ndarray:
        size = (gray.shape[1], gray.shape[0])
        return cv2.resize(surface.reshape(48, 48).astype(np.float32), size, interpolation=cv2.INTER_LINEAR)

    found = []
    for paper in [border, *(np.abs(small - level) <= 8.0 for level in levels)]:
        surface = None
        for _ in range(12):
            if paper.sum() < 20:
                break
            surface = terms @ np.linalg.lstsq(terms[paper], small[paper], rcond=None)[0]
            off = np.abs(small - surface)
            now = off <= max(4.0, 4.5 * float(np.median(off[paper])))
            if (now == paper).all():
                break
            paper = now
        if surface is not None:
            near = np.abs(small - surface) <= 8.0
            edge = float(near[border].mean())
            if edge < 0.05:                               # paper within a frame begins right behind it
                edge = max(float(near[inwards == i].mean()) for i in (1, 2, 3))
            if near.any():                                # where there is no paper, nobody knows better
                surface = np.clip(surface, small[near].min(), small[near].max())
            found.append((edge + float(near.mean()), float(near.mean()), near, surface))
    best = max(found, key=lambda one: one[0])[3]
    lighter = [one for one in found if one[1] > 0.1 and np.median((one[3] - best)[one[2]]) > 50.0]
    if lighter:
        light = max(lighter, key=lambda one: one[1])[3]
        if _is_paper(gray > at_every_pixel((best + light) / 2.0)):
            best = light
    return at_every_pixel(best)


def _is_paper(bright: np.ndarray) -> bool:
    """Whether the bright part of a picture is its paper, although much of the border is dark."""
    border = np.concatenate([bright[0], bright[-1], bright[:, 0], bright[:, -1]])
    if border.mean() > 0.25 and bright.mean() > 0.25:
        return True                                       # between large dark shapes; light lines are less
    if border.mean() > 0.4:                               # the corners around a disc: wide, but hollow
        widest = 2.0 * float(np.max(cv2.distanceTransform(np.pad(bright, 1).astype(np.uint8), cv2.DIST_L2, 5)))
        around, _ = cv2.findContours(bright.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        hulls = sum(cv2.contourArea(cv2.convexHull(part)) for part in around)
        if widest > 0.12 * max(bright.shape) and bright.sum() < 0.7 * hulls:
            return True
    sheet = _sheet(bright, frame=0.0)
    return sheet is not None and bool(0.6 < bright[sheet].mean() < 0.999)      # with some ink on it


def _sheet(paper: np.ndarray, frame: float = 0.03) -> Optional[np.ndarray]:
    """The pixels of a sheet that lies on a table, or None if the picture shows no table.

    Args:
        paper: Which pixels are as bright as paper.
        frame: A narrower strip around the paper is no table but a drawn
            frame; as a share of the picture.
    """
    size = max(paper.shape)
    across = max(3, round(0.04 * size))                   # lines may cut the paper in pieces
    whole = cv2.morphologyEx(paper.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((across, across), np.uint8))
    around, _ = cv2.findContours(whole, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not around:
        return None
    hull = cv2.convexHull(max(around, key=cv2.contourArea))
    area, (_, (width, height), _) = cv2.contourArea(hull), cv2.minAreaRect(hull)
    corners = len(cv2.approxPolyDP(hull, 0.015 * size, True))
    if area < max(0.2 * paper.size, 0.8 * width * height) or corners > 6:       # round: within a ring
        return None
    sheet = cv2.fillConvexPoly(np.zeros(paper.shape, np.uint8), hull, 1)
    # A table shows at two sides at least, and along all of them. Paper that is
    # only here and there at a side lies between large letters.
    sides = [float(side.mean()) for side in (sheet[0], sheet[-1], sheet[:, 0], sheet[:, -1])]
    if sum(share < 0.1 for share in sides) < 2 or any(0.1 <= share < 0.6 for share in sides):
        return None
    beside = cv2.distanceTransform(np.pad(1 - sheet, 1), cv2.DIST_L2, 5)
    if 1.7 * float(np.max(beside)) <= frame * size:
        return None
    edge = max(1, round(0.005 * size))                    # neither paper nor table
    return cv2.erode(sheet, np.ones((2 * edge + 1, 2 * edge + 1), np.uint8)) > 0


def _find_ink(gray: np.ndarray, threshold: Union[int, float, str], auto_foreground: bool) -> np.ndarray:
    """Which pixels are drawn (True), and which are paper."""
    if threshold != "auto":
        ink = gray < float(threshold)
        border = np.concatenate([ink[0], ink[-1], ink[1:-1, 0], ink[1:-1, -1]])
        # Paper surrounds a drawing: if the border is dark, the lines are light.
        return ~ink if auto_foreground and border.mean() > 0.5 else ink

    contrast = _paper_brightness(gray) - gray
    few = -min(20, contrast.size)                         # single wrong pixels do not count
    dark, light = (float(np.partition(c, few, axis=None)[few]) for c in (contrast, -contrast))
    off = np.abs(contrast)
    bare = off[off <= 0.5 * max(dark, light)]             # paper, even if there is little of it
    noise = float(np.percentile(bare, 25)) / 0.32 if bare.size else 0.0
    if auto_foreground and light > dark:
        contrast, dark = -contrast, light                 # light lines on a dark ground
    ink = contrast > max(30.0, 6.0 * noise, 0.3 * dark)
    if noise > 0.3:                                       # a photo: it may show the table, too
        sheet = _sheet(np.abs(contrast) <= max(15.0, 5.0 * noise))
        if sheet is not None and (ink & sheet).any():
            return ink & sheet
    return ink


# ==================== lines and shapes ====================


@lru_cache(maxsize=None)
def _thinning_tables() -> Tuple[np.ndarray, np.ndarray, List[bool]]:
    """What to do with a pixel, by the neighbours it has (a number from 0 to 255).

    The first two say whether it stays in the two halves of a thinning step
    (Zhang and Suen), the third whether a line stays whole without it.
    """
    stays = np.ones((2, 256), np.uint8)
    needless = [False] * 256
    for code in range(256):
        n = [(code >> bit) & 1 for bit in range(8)]       # clockwise from the upper neighbour
        up, right, down, left = n[0], n[2], n[4], n[6]
        begins = sum(not n[i] and n[(i + 1) % 8] for i in range(8))
        if 2 <= sum(n) <= 6 and begins == 1:
            stays[0, code] = right and down and (up or left)
            stays[1, code] = up and left and (right or down)
        gaps = sum((not n[i]) and (n[i + 1] or n[(i + 2) % 8]) for i in (0, 2, 4, 6))
        needless[code] = sum(n) >= 2 and gaps == 1
    return stays[0], stays[1], needless


def _thin(ink: np.ndarray) -> np.ndarray:
    """The middle of every line, one pixel wide; of a dot, one pixel."""
    first, second, needless = _thinning_tables()
    pixels: np.ndarray = np.pad(ink, 1).astype(np.uint8)
    count, labels, _, centres = cv2.connectedComponentsWithStats(pixels, connectivity=8)
    neighbours = np.array([[128, 1, 2], [64, 0, 4], [32, 16, 8]], np.float32)
    left = -1
    while left != (left := cv2.countNonZero(pixels)):
        for table in (first, second):
            code = cv2.filter2D(pixels, cv2.CV_8U, neighbours, borderType=cv2.BORDER_CONSTANT)
            pixels = cv2.bitwise_and(pixels, cv2.LUT(code, table))
    # The last four pixels of a dot vanish together.
    gone = np.setdiff1d(np.arange(1, count), labels[pixels > 0])
    column, row = np.round(centres[gone]).astype(int).T
    pixels[row, column] = 1

    # Corners of steps are left over; without them, only crossings have more
    # than two neighbours.
    width = pixels.shape[1]
    around = (-width, 1 - width, 1, 1 + width, width, width - 1, -1, -1 - width)
    flat = pixels.ravel().tolist()
    for p in np.flatnonzero(pixels).tolist():
        if needless[sum(flat[p + step] << bit for bit, step in enumerate(around))]:
            flat[p] = 0
    return np.array(flat, bool).reshape(pixels.shape)[1:-1, 1:-1]


def _split(ink: np.ndarray, trace: str) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """What of the ink is lines, and what is filled shapes.

    Returns:
        (centre lines, shapes, thickness): two masks, and for every pixel how
        thick the ink is there.
    """
    # Beyond the picture there is no ink: a line along its border is not thicker than others.
    inside = cv2.distanceTransform(np.pad(ink, 1).astype(np.uint8), cv2.DIST_L2, 5)[1:-1, 1:-1]
    thickness = np.maximum(2.0 * inside - 1.0, 0.0)
    if trace == "outline":
        return np.zeros_like(ink), ink, thickness
    if trace == "centerline" or not ink.any():
        return _thin(ink), np.zeros_like(ink), thickness

    def parts(mask: np.ndarray):
        """The connected parts of a mask: number, labels, area, largest extent, thickness."""
        count, labels, stats, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8), connectivity=8)
        widest = np.zeros(count)
        np.maximum.at(widest, labels[mask], thickness[mask])
        return count, labels, stats[:, cv2.CC_STAT_AREA], stats[:, 2:4].max(axis=1), widest

    # Whatever holds a disc of 2.5 % of the picture may be a shape; the small
    # knots where thin lines cross are none.
    size = max(ink.shape)
    radius = 0.0125 * size
    solid = np.zeros_like(ink)
    if (inside > radius).any():
        outside = cv2.distanceTransform((inside <= radius).astype(np.uint8), cv2.DIST_L2, 5)
        solid = ink & (outside <= radius + 2.0)
        count, labels, area, _, _ = parts(solid)
        solid &= (area > 16.0 * radius ** 2)[labels]

    # Bold lines are long for their thickness, and equally thick everywhere.
    count, labels, area, _, widest = parts(solid)
    bold = (widest <= 0.06 * size) & (area >= 2.5 * widest ** 2)
    bold[0] = False
    middle = _thin(bold[labels])
    on, thick = labels[middle], thickness[middle]
    for part in np.flatnonzero(bold):
        along = thick[on == part]
        usual = np.median(along)
        bold[part] = np.mean((along > 0.6 * usual) & (along < 1.5 * usual)) >= 0.7
    shapes = solid & ~bold[labels]

    # What sticks out of a shape is a line if it is long and thin, else a corner.
    count, labels, area, extent, widest = parts(ink & ~shapes)
    touching = cv2.dilate(shapes.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
    corner = np.isin(np.arange(count), labels[touching]) & ((extent < 4.0 * radius) | (area < 4.0 * widest ** 2))
    corner[0] = False
    shapes |= corner[labels]
    return _thin(ink & ~shapes), shapes, thickness


def _outlines(shapes: np.ndarray, tolerance: float) -> List[_Line]:
    """The outlines of filled shapes, and of the holes in them."""
    found, _ = cv2.findContours(shapes.astype(np.uint8), cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
    lines = []
    for contour in found:
        points = cv2.approxPolyDP(contour, tolerance, True).reshape(-1, 2).astype(float)
        lines.append((points, len(points) > 2))
    return lines


def _at(thickness: np.ndarray, place: np.ndarray) -> float:
    """How thick the ink is at a place (x, y)."""
    column, row = np.clip(np.round(place).astype(int), 0, np.array(thickness.shape[::-1]) - 1)
    return float(thickness[row, column])


def _center_lines(middle: np.ndarray, thickness: np.ndarray, tolerance: float) -> List[_Line]:
    """The strokes that draw a centre line: straight on where lines cross."""
    width = middle.shape[1] + 2
    pixels = set(np.flatnonzero(np.pad(middle, 1)).tolist())
    around = (-width, 1, width, -1, 1 - width, 1 + width, width - 1, -1 - width)
    near = {p: [p + step for step in around if p + step in pixels] for p in pixels}

    def place(p: int) -> np.ndarray:
        return np.array([p % width - 1, p // width - 1], float)

    # Ends and crossings. The pixels of one crossing belong together.
    node: Dict[int, int] = {}
    spots: List[np.ndarray] = []
    for p in sorted(pixels):
        if len(near[p]) == 2 or p in node:
            continue
        node[p] = len(spots)
        group = [p]
        for q in group:                                   # grows while it is read
            for r in near[q]:
                if len(near[q]) > 2 and len(near[r]) > 2 and r not in node:
                    node[r] = len(spots)
                    group.append(r)
        spots.append(np.mean([place(q) for q in group], axis=0))

    def walk(before: int, p: int) -> List[int]:
        """The pixels from p on, up to the next end or crossing (or round to p)."""
        way = [p]
        while p not in node:
            before, p = p, next(q for q in near[p] if q != before)
            if p == way[0]:
                break
            way.append(p)
        return way

    # The pieces of line between them, single dots, and rings.
    pieces: List[Tuple[int, int, List[int]]] = []
    lines: List[_Line] = []
    done = set()
    for p in node:
        if not near[p]:
            lines.append((place(p)[None], False))
        for q in near[p]:
            if node.get(q) == node[p] or (p, q) in done:
                continue
            way = walk(p, q)
            done.update([(p, q), (way[-1], way[-2] if len(way) > 1 else p)])
            pieces.append((node[p], node[way[-1]], way[:-1]))
    rest = pixels.difference(node, *(way for _, _, way in pieces))
    for p in sorted(rest):
        if p in rest:
            way = walk(near[p][0], p)
            rest.difference_update(way)
            lines.append((_simplify(np.array([place(q) for q in way]), True, tolerance), True))

    # Thinning turns the crossing of two thick lines into two forks with a
    # short piece between them, and gives thick ends a little beard.
    degree = np.bincount([end for a, b, _ in pieces for end in (a, b)], minlength=len(spots))
    joined = list(range(len(spots)))

    def root(i: int) -> int:
        while joined[i] != i:
            i = joined[i]
        return i

    kept = []
    for a, b, way in pieces:
        length = len(way) + 1
        if degree[a] > 1 and degree[b] > 1:               # between two crossings
            if length < 0.8 * _at(thickness, (spots[a] + spots[b]) / 2):
                joined[root(b)] = root(a)
                continue
        elif degree[a] > 1 or degree[b] > 1:              # from a crossing to an end
            if length < 0.75 * _at(thickness, spots[a] if degree[a] > 1 else spots[b]):
                continue
        kept.append((a, b, way))
    groups: Dict[int, List[np.ndarray]] = {}
    for i, spot in enumerate(spots):
        groups.setdefault(root(i), []).append(spot)
    centre = {i: np.mean(group, axis=0) for i, group in groups.items()}
    chains = [(root(a), root(b), np.array([place(p) for p in way]).reshape(-1, 2)) for a, b, way in kept]

    # At a crossing, the pen goes on into the piece that leads straight on.
    ends: Dict[int, List[Tuple[int, int, np.ndarray]]] = {}
    for i, (a, b, points) in enumerate(chains):
        for side, spot_id, inward in ((0, a, points), (1, b, points[::-1])):
            far = inward[: max(4, int(1.5 * _at(thickness, centre[spot_id])))]
            away = (far[-1] if len(far) else centre[b if side == 0 else a]) - centre[spot_id]
            ends.setdefault(spot_id, []).append((i, side, away / max(float(np.linalg.norm(away)), 1e-9)))
    follows: Dict[Tuple[int, int], Tuple[int, int]] = {}
    for here in ends.values():
        pairs = sorted(
            (float(u @ v), (i, e), (j, f))
            for n, (i, e, u) in enumerate(here) for (j, f, v) in here[n + 1:]
        )
        for cosine, one, other in pairs:
            if (cosine < -0.5 or len(here) == 2) and one not in follows and other not in follows:
                follows[one], follows[other] = other, one

    used = set()
    loose = [(i, e) for i in range(len(chains)) for e in (0, 1) if (i, e) not in follows]
    for begin in loose + [(i, 0) for i in range(len(chains))]:
        drawn: List[np.ndarray] = []
        now: Optional[Tuple[int, int]] = begin
        while now is not None and now[0] not in used:
            i, end = now
            used.add(i)
            a, b, inner = chains[i]
            drawn += [centre[a], *inner] if end == 0 else [centre[b], *inner[::-1]]
            last = b if end == 0 else a
            now = follows.get((i, 1 - end))
        if drawn:
            closed = now == begin
            if closed:
                lines.append((_simplify(np.array(drawn), True, tolerance), True))
                continue
            line = _simplify(np.array(drawn + [centre[last]]), False, tolerance)
            middle_of_it = line.mean(axis=0)
            if Stroke(line).length() < 0.5 * _at(thickness, middle_of_it):
                lines.append((middle_of_it[None], False))         # a dot that is not quite round
                continue
            # Thinning has shortened the free ends by half the thickness.
            a, b, _ = chains[begin[0]]
            first = a if begin[1] == 0 else b
            for spot_id, tip, before in ((first, 0, 1), (last, -1, -2)):
                if len(ends[spot_id]) == 1 and len(line) > 1:
                    away = line[tip] - line[before]
                    line[tip] += away / np.linalg.norm(away) * max(_at(thickness, centre[spot_id]) - 1.0, 0.0) / 2.0
            lines.append((line, False))
    return lines


def _simplify(points: np.ndarray, closed: bool, tolerance: float) -> np.ndarray:
    """A chain of pixels as a smooth line with few points."""
    if len(points) < 3:
        return points
    if len(points) > 6:                                   # pixels go in steps: take the mean of five
        around = np.pad(points, ((2, 2), (0, 0)), mode="wrap" if closed else "edge")
        smooth = np.mean([around[i: len(points) + i] for i in range(5)], axis=0)
        points = smooth if closed else np.vstack([points[:1], smooth[2:-2], points[-1:]])
    return cv2.approxPolyDP(points.astype(np.float32)[:, None], tolerance, closed).reshape(-1, 2).astype(float)


# ==================== the drawing ====================


def _in_drawing_order(lines: List[_Line]) -> List[_Line]:
    """Always go on with the nearest line, so the pen travels little in the air.

    A line may be drawn from either end; a closed one may begin anywhere.
    """
    if not lines:
        return []
    owner, corner = np.array([
        (i, k) for i, (points, closed) in enumerate(lines)
        for k in (range(len(points)) if closed else sorted({0, len(points) - 1}))
    ]).T
    places = np.array([lines[i][0][k] for i, k in zip(owner, corner)])
    ordered, pen = [], np.zeros(2)
    for _ in range(len(lines)):
        nearest = int(np.argmin(((places - pen) ** 2).sum(axis=1)))
        i, k = owner[nearest], corner[nearest]
        points, closed = lines[i]
        if closed:
            points = np.roll(points, -k, axis=0)
        elif k:
            points = points[::-1]
        ordered.append((points, closed))
        pen = points[0] if closed else points[-1]
        places[owner == i] = np.inf
    return ordered


def image_to_sketch(
    image: Union[str, Path, np.ndarray, "Image.Image"],
    config: Optional[ImageConfig] = None,
) -> Sketch:
    """
    Turn a picture into the strokes that draw it.

    A drawn line becomes one stroke along its middle; a filled shape becomes
    its outline. That works for line drawings, writing, icons and photos of a
    sheet of paper, but not for photos of people or landscapes.

    Args:
        image: The picture: path of a file, numpy array (H, W) or (H, W, C)
            with RGB colours, or PIL Image.
        config: How to read the picture. Uses defaults if None.

    Returns:
        Sketch with the strokes in the order in which to draw them, in
        coordinates from 0 to 1: (0, 0) = top-left, (1, 1) = bottom-right.
        The picture keeps its proportions. Without any line, the sketch is
        empty.

    Raises:
        FileNotFoundError: If the file does not exist.
        ValueError: If this is no picture, or the configuration is invalid.
        ImportError: If Pillow or OpenCV cannot be loaded.

    Examples:
        >>> sketch = image_to_sketch("drawing.png")
        >>> print(f"Extracted {len(sketch)} strokes")
        >>> sketch.to_image().show()              # what pib is going to draw
    """
    _check_dependencies()
    config = config or ImageConfig()
    if config.trace not in ("auto", "centerline", "outline"):
        raise ValueError(f"ImageConfig.trace must be 'auto', 'centerline' or 'outline', got {config.trace!r}.")
    if isinstance(config.threshold, str) and config.threshold != "auto":
        raise ValueError(f"ImageConfig.threshold must be 'auto' or a number, got {config.threshold!r}.")
    if not 0.0 <= config.margin < 0.5:
        raise ValueError(f"ImageConfig.margin must be at least 0 and less than 0.5, got {config.margin!r}.")

    gray = _to_gray(image)
    height, width = gray.shape
    scale = min(1.0, _LARGEST / max(height, width))
    if scale < 1.0:
        size = (max(1, round(width * scale)), max(1, round(height * scale)))
        gray = cv2.resize(gray, size, interpolation=cv2.INTER_AREA)

    ink = _find_ink(gray, config.threshold, config.auto_foreground)
    middle, shapes, thickness = _split(ink, config.trace)
    tolerance = max(0.5, config.simplify_tolerance * scale)
    shortest = max(config.min_contour_length * scale, 0.01 * max(gray.shape))

    # What counts is the length around it: a line has two sides.
    lines = [
        (points, closed) for points, closed in _outlines(shapes, tolerance)
        if Stroke(points, closed).length() >= shortest and (not closed or len(points) >= config.min_contour_points)
    ] + [
        (points, closed) for points, closed in _center_lines(middle, thickness, tolerance)
        if 2.0 * Stroke(points, closed).length() + 3.0 * _at(thickness, points[len(points) // 2]) >= shortest
    ]
    if config.optimize_path_order:
        lines = _in_drawing_order(lines)
    if not lines:
        return Sketch(source_size=(width, height))

    # One scale for both directions, so that a circle stays a circle.
    low, high = np.zeros(2), np.array([width, height]) * scale
    if config.crop:
        everything = np.vstack([points for points, _ in lines]) + 0.5
        low, high = everything.min(axis=0), everything.max(axis=0)
    share = (1.0 - 2.0 * config.margin) / max(float((high - low).max()), 1.0)
    return Sketch(
        strokes=[Stroke(0.5 + (points + 0.5 - (low + high) / 2.0) * share, closed) for points, closed in lines],
        source_size=(width, height),
    )
