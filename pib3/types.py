"""Core data types for pib3 package."""

from dataclasses import dataclass, field
from types import MappingProxyType
from typing import TYPE_CHECKING, List, Optional, Tuple, Union
import warnings
import numpy as np
from enum import Enum

if TYPE_CHECKING:
    import PIL.Image


class ImuType(str, Enum):
    """Types of IMU data streams available."""
    FULL = "full"
    ACCELEROMETER = "accelerometer"
    GYROSCOPE = "gyroscope"


class AIModel(str, Enum):
    """AI models of the robot's OAK-D Lite camera (pib-backend model store).

    The values are the model ids the backend lists in ``/list_models`` and
    that cerebra shows, so ``robot.ai.model`` and the web interface name the
    same thing. Start one with ``robot.ai.set_model(AIModel.YOLO26S)``; the
    robot answers with ``/start_model`` and publishes the results on
    ``detections/<model_id>``.

    Use the enum rather than a bare string for IDE completion:
        >>> robot.ai.set_model(AIModel.HAND)
        >>> robot.ai.set_model(AIModel.YOLO26S)

    Any other model id the robot lists (``robot.get_available_ai_models()``)
    works as a plain string, for example ``"yolov6n_coco_640x640"``.

    The YOLO26 models are Ultralytics builds (AGPL-3.0). Three sizes, and
    where each runs:

    ===========  ==========================  =================================
    Size         Robot (OAK-D, 512x288)      Laptop (simulation, ultralytics)
    ===========  ==========================  =================================
    s (default)  ``YOLO26S``, ``POSE_YOLO``  ``YOLO26S``, ``POSE_YOLO``
    n (faster)   ``YOLO26N``, fallback       ``YOLO26N``, for weaker laptops
    m (better)   not offered: 4 results/s    ``YOLO26M``, on request
    ===========  ==========================  =================================

    The robot's model store must contain its models: pib-backend's b3 fork
    (branch ``b3-develop``) provisions them from its model release; otherwise
    ``set_model`` reports that the robot does not list the model. The m models
    are :data:`LAPTOP_ONLY_MODELS`: ``robot.ai`` refuses them without asking
    the robot.
    """

    # Object detection, 80 COCO classes: small (default), nano (faster),
    # medium (more accurate, laptop only, on request)
    YOLO26S = "yolo26s_coco_512x288"
    YOLO26N = "yolo26n_coco_512x288"
    YOLO26M = "yolo26m_coco_512x288"
    # Body pose, a person box with 17 COCO keypoints: the same three sizes
    POSE_YOLO = "yolo26s_pose_coco_512x288"
    POSE_YOLO26S = "yolo26s_pose_coco_512x288"  # same model as POSE_YOLO
    POSE_YOLO26N = "yolo26n_pose_coco_512x288"
    POSE_YOLO26M = "yolo26m_pose_coco_512x288"
    # Hand landmarks, 21 points per hand (MediaPipe landmarker, crops computed
    # on the camera). The older chains "hand_tracking_mp" and "hand_tracking"
    # still start as strings, but the robot no longer lists them.
    HAND = "hand_tracking_fast"
    # Faces: boxes, emotion, head pose
    FACE = "face_detection_yunet_160x120"
    EMOTION = "emotion_recognition_crop"
    HEAD_POSE = "head_pose_estimation_crop"
    # QR codes
    QR_CODE = "qr_code_detection_384x384"


#: Models only the simulation runs (on the laptop, with ultralytics). On the
#: OAK-D YOLO26m reached 4 results/s, too slow for anything that moves, so the
#: robot's model store does not have it.
LAPTOP_ONLY_MODELS = frozenset({AIModel.YOLO26M.value, AIModel.POSE_YOLO26M.value})


#: Names pib3 used before the robot switched to pib-backend's model store,
#: mapped to the model that replaces them. ``set_model`` on the robot and in
#: the simulation remaps these and emits a DeprecationWarning, so old scripts
#: keep working.
#:
#: Older YOLO detectors give way to YOLO26 of the same size class (same COCO
#: class ids): nano names to YOLO26n, the rest to the default YOLO26s.
#: ``"segmentation"`` stays a simulation-only name: the robot has no
#: segmentation model, and the simulation runs YOLO26n-seg for it.
DEPRECATED_MODEL_ALIASES = MappingProxyType({
    "yolo26n": AIModel.YOLO26N.value,
    "yolo26s": AIModel.YOLO26S.value,
    "yolo26m": AIModel.YOLO26M.value,
    "yolov6n": AIModel.YOLO26N.value,
    "yolov10n": AIModel.YOLO26N.value,
    "yolov8n": AIModel.YOLO26N.value,
    "yolo11n": AIModel.YOLO26N.value,
    "yolo11s": AIModel.YOLO26S.value,
    "mobilenet-ssd": AIModel.YOLO26S.value,
    "pose_yolo": AIModel.POSE_YOLO.value,
    "pose_yolov8": AIModel.POSE_YOLO26N.value,
    "pose_hrnet": AIModel.POSE_YOLO.value,
    "pose": AIModel.POSE_YOLO.value,
    "hand": AIModel.HAND.value,
    "face": AIModel.FACE.value,
    "deeplabv3": "segmentation",
    "yolov8n-seg": "segmentation",
    "fastsam": "segmentation",
})

def resolve_model_name(model: Union["AIModel", str], stacklevel: int = 2) -> str:
    """
    Normalise a model argument to the model id pib3 uses.

    Deprecated names are remapped via :data:`DEPRECATED_MODEL_ALIASES` with a
    DeprecationWarning; anything else passes through unchanged. Shared by the
    robot and the Webots backend so both accept the same names.

    Args:
        model: ``AIModel`` value or string name.
        stacklevel: Passed to :func:`warnings.warn`; count the frames between
            the caller's code and this function.
    """
    name = model.value if isinstance(model, AIModel) else str(model)
    replacement = DEPRECATED_MODEL_ALIASES.get(name)
    if replacement is None:
        return name
    warnings.warn(
        f"AI model name {name!r} is deprecated; using {replacement!r}. "
        f"Use AIModel (for example AIModel.YOLO26N) or a model id from "
        f"robot.get_available_ai_models().",
        DeprecationWarning,
        stacklevel=stacklevel + 1,
    )
    return replacement


class Joint(str, Enum):
    """The 26 joints of pib. Type ``Joint.`` and your editor lists them.

    In percent, 0 is one end of a joint's range and 100 the other:

    - ``TURN_HEAD``: 0 left, 100 right (as pib sees it)
    - elbows: 0 stretched, 100 bent
    - fingers and thumbs (``..._STRETCH``): 0 bent, 100 stretched

    The joint's name as text works, too: ``"elbow_left"``.

    Examples:
        >>> robot.set_joint(Joint.ELBOW_LEFT, 50.0)
        >>> robot.get_joint(Joint.SHOULDER_VERTICAL_RIGHT)
        >>> robot.set_joint("elbow_left", 50.0)
    """

    # Head
    TURN_HEAD = "turn_head_motor"
    TILT_HEAD = "tilt_forward_motor"

    # Left arm
    SHOULDER_VERTICAL_LEFT = "shoulder_vertical_left"
    SHOULDER_HORIZONTAL_LEFT = "shoulder_horizontal_left"
    UPPER_ARM_LEFT_ROTATION = "upper_arm_left_rotation"
    ELBOW_LEFT = "elbow_left"
    LOWER_ARM_LEFT_ROTATION = "lower_arm_left_rotation"
    WRIST_LEFT = "wrist_left"

    # Left hand
    THUMB_LEFT_OPPOSITION = "thumb_left_opposition"
    THUMB_LEFT_STRETCH = "thumb_left_stretch"
    INDEX_LEFT = "index_left_stretch"
    MIDDLE_LEFT = "middle_left_stretch"
    RING_LEFT = "ring_left_stretch"
    PINKY_LEFT = "pinky_left_stretch"

    # Right arm
    SHOULDER_VERTICAL_RIGHT = "shoulder_vertical_right"
    SHOULDER_HORIZONTAL_RIGHT = "shoulder_horizontal_right"
    UPPER_ARM_RIGHT_ROTATION = "upper_arm_right_rotation"
    ELBOW_RIGHT = "elbow_right"
    LOWER_ARM_RIGHT_ROTATION = "lower_arm_right_rotation"
    WRIST_RIGHT = "wrist_right"

    # Right hand
    THUMB_RIGHT_OPPOSITION = "thumb_right_opposition"
    THUMB_RIGHT_STRETCH = "thumb_right_stretch"
    INDEX_RIGHT = "index_right_stretch"
    MIDDLE_RIGHT = "middle_right_stretch"
    RING_RIGHT = "ring_right_stretch"
    PINKY_RIGHT = "pinky_right_stretch"


# Joint groups for convenience
LEFT_HAND_JOINTS: List[Joint] = [
    Joint.THUMB_LEFT_OPPOSITION,
    Joint.THUMB_LEFT_STRETCH,
    Joint.INDEX_LEFT,
    Joint.MIDDLE_LEFT,
    Joint.RING_LEFT,
    Joint.PINKY_LEFT,
]

RIGHT_HAND_JOINTS: List[Joint] = [
    Joint.THUMB_RIGHT_OPPOSITION,
    Joint.THUMB_RIGHT_STRETCH,
    Joint.INDEX_RIGHT,
    Joint.MIDDLE_RIGHT,
    Joint.RING_RIGHT,
    Joint.PINKY_RIGHT,
]


# Default motor settings from expert control.py
# These match the datatypes/MotorSettings fields on the ROS node
DEFAULT_MOTOR_SETTINGS = {
    "turned_on": True,
    "visible": True,
    "invert": False,
    "velocity": 16000,
    "acceleration": 10000,
    "deceleration": 5000,
    "pulse_width_min": 700,
    "pulse_width_max": 2500,
    "period": 19500,
    "rotation_range_min": -9000,  # centidegrees (-90°)
    "rotation_range_max": 9000,   # centidegrees (+90°)
}

# Motor groups from expert control.py - defines which motors belong to each group
MOTOR_GROUPS = {
    "right_arm": [
        "shoulder_vertical_right",
        "shoulder_horizontal_right",
        "upper_arm_right_rotation",
        "elbow_right",
        "lower_arm_right_rotation",
        "wrist_right",
    ],
    "left_arm": [
        "shoulder_vertical_left",
        "shoulder_horizontal_left",
        "upper_arm_left_rotation",
        "elbow_left",
        "lower_arm_left_rotation",
        "wrist_left",
    ],
    "right_hand": [
        "index_right_stretch",
        "middle_right_stretch",
        "ring_right_stretch",
        "pinky_right_stretch",
        "thumb_right_stretch",
        "thumb_right_opposition",
    ],
    "left_hand": [
        "index_left_stretch",
        "middle_left_stretch",
        "ring_left_stretch",
        "pinky_left_stretch",
        "thumb_left_stretch",
        "thumb_left_opposition",
    ],
    "head": [
        "turn_head_motor",
        "tilt_forward_motor",
    ],
}


class HandPose(Enum):
    """Hand pose presets (values in percent).

    Physical mapping: 0% = bent/closed, 100% = stretched/open

    Use with robot.set_joints_pose():
        >>> robot.set_joints_pose(HandPose.LEFT_OPEN)
        >>> robot.set_joints_pose(HandPose.RIGHT_CLOSED)

    For anything in between, name the hand:
        >>> robot.set_joints({"left_hand": 50})                        # half closed
        >>> robot.set_joints({"left_hand": 0, Joint.INDEX_LEFT: 100})  # point at something
    """

    # Values are wrapped in MappingProxyType so callers can't mutate the
    # shared pose dict and corrupt every future set_joints_pose(HandPose.X) call.
    LEFT_OPEN = MappingProxyType({
        "thumb_left_opposition": 100.0,
        "thumb_left_stretch": 100.0,
        "index_left_stretch": 100.0,
        "middle_left_stretch": 100.0,
        "ring_left_stretch": 100.0,
        "pinky_left_stretch": 100.0,
    })

    LEFT_CLOSED = MappingProxyType({
        "thumb_left_opposition": 0.0,
        "thumb_left_stretch": 0.0,
        "index_left_stretch": 0.0,
        "middle_left_stretch": 0.0,
        "ring_left_stretch": 0.0,
        "pinky_left_stretch": 0.0,
    })

    RIGHT_OPEN = MappingProxyType({
        "thumb_right_opposition": 100.0,
        "thumb_right_stretch": 100.0,
        "index_right_stretch": 100.0,
        "middle_right_stretch": 100.0,
        "ring_right_stretch": 100.0,
        "pinky_right_stretch": 100.0,
    })

    RIGHT_CLOSED = MappingProxyType({
        "thumb_right_opposition": 0.0,
        "thumb_right_stretch": 0.0,
        "index_right_stretch": 0.0,
        "middle_right_stretch": 0.0,
        "ring_right_stretch": 0.0,
        "pinky_right_stretch": 0.0,
    })


@dataclass
class Stroke:
    """A single continuous drawing stroke (pen-down motion).

    Represents a sequence of 2D points that form a continuous line
    drawn without lifting the pen.

    Attributes:
        points: Array of shape (N, 2) with normalized [0,1] coordinates.
                (0,0) = top-left of drawing area, (1,1) = bottom-right.
        closed: If True, the stroke forms a closed loop (first and last
                points should be connected).
    """
    points: np.ndarray
    closed: bool = False

    def __post_init__(self):
        """Ensure points is a numpy array with correct shape (N, 2)."""
        self.points = np.asarray(self.points, dtype=np.float64)
        if self.points.ndim == 1:
            if self.points.shape[0] % 2 != 0:
                raise ValueError(
                    f"1D points array must have an even number of elements "
                    f"to reshape to (N, 2), got {self.points.shape[0]}"
                )
            self.points = self.points.reshape(-1, 2)
        if self.points.ndim != 2 or self.points.shape[1] != 2:
            raise ValueError(
                f"Points must have shape (N, 2), got {self.points.shape}"
            )

    def __repr__(self) -> str:
        closed_str = ", closed" if self.closed else ""
        return f"Stroke({len(self.points)} points, length={self.length():.3f}{closed_str})"

    def __len__(self) -> int:
        """Return number of points in the stroke."""
        return len(self.points)

    def length(self) -> float:
        """Total arc length of the stroke, including the closing segment if closed."""
        if len(self.points) < 2:
            return 0.0
        pts = self.points
        if self.closed and len(pts) >= 3:
            pts = np.vstack([pts, pts[:1]])
        diffs = np.diff(pts, axis=0)
        distances = np.linalg.norm(diffs, axis=1)
        return float(np.sum(distances))

    def reverse(self) -> "Stroke":
        """Return a new stroke with reversed point order."""
        return Stroke(points=self.points[::-1].copy(), closed=self.closed)

    def start(self) -> np.ndarray:
        """Return the starting point of the stroke."""
        return self.points[0]

    def end(self) -> np.ndarray:
        """Return the ending point of the stroke."""
        return self.points[-1]


@dataclass
class Sketch:
    """A collection of strokes extracted from an image.

    Represents a complete drawing as a list of individual strokes,
    typically in optimized drawing order to minimize pen-up travel.

    Attributes:
        strokes: List of Stroke objects in drawing order.
        source_size: Original image dimensions (width, height) in pixels.
                     None if not created from an image.
    """
    strokes: List[Stroke] = field(default_factory=list)
    source_size: Optional[Tuple[int, int]] = None

    def __repr__(self) -> str:
        size_str = f", source={self.source_size[0]}x{self.source_size[1]}" if self.source_size else ""
        return f"Sketch({len(self.strokes)} strokes, {self.total_points()} points{size_str})"

    def __len__(self) -> int:
        """Return number of strokes in the sketch."""
        return len(self.strokes)

    def __iter__(self):
        """Iterate over strokes."""
        return iter(self.strokes)

    def __getitem__(self, idx) -> Stroke:
        """Get stroke by index."""
        return self.strokes[idx]

    def total_points(self) -> int:
        """Return total number of points across all strokes."""
        return sum(len(s) for s in self.strokes)

    def total_length(self) -> float:
        """Return total arc length of all strokes."""
        return sum(s.length() for s in self.strokes)

    def bounds(self) -> Tuple[float, float, float, float]:
        """Return bounding box (min_u, min_v, max_u, max_v) of all strokes.

        Raises:
            ValueError: If the sketch is empty (no strokes or no points).
                Callers should check ``total_points() > 0`` first, or handle
                the exception — returning a dummy ``(0, 0, 1, 1)`` silently
                has caused downstream scaling bugs.
        """
        if not self.strokes:
            raise ValueError("Cannot compute bounds of an empty sketch (no strokes)")
        all_points = np.vstack([s.points for s in self.strokes])
        if all_points.size == 0:
            raise ValueError("Cannot compute bounds of a sketch with no points")
        min_coords = all_points.min(axis=0)
        max_coords = all_points.max(axis=0)
        return (
            float(min_coords[0]),
            float(min_coords[1]),
            float(max_coords[0]),
            float(max_coords[1]),
        )

    def add_stroke(self, stroke: Stroke) -> None:
        """Add a stroke to the sketch."""
        self.strokes.append(stroke)

    def to_image(self, size: int = 600, line_width: int = 3) -> "PIL.Image.Image":
        """
        Paint the strokes on a white square: what pib is going to draw.

        Args:
            size: Width and height of the image in pixels.
            line_width: Width of the lines in pixels.

        Examples:
            >>> sketch = image_to_sketch("drawing.png")
            >>> sketch.to_image().save("preview.png")
        """
        from PIL import Image, ImageDraw

        image = Image.new("RGB", (size, size), "white")
        pen = ImageDraw.Draw(image)
        for stroke in self.strokes:
            points = [tuple(point) for point in (stroke.points * size).tolist()]
            if stroke.closed:
                points += points[:1]
            if len(points) > 1:
                pen.line(points, fill="black", width=line_width, joint="curve")
            for x, y in points[:1] + points[-1:]:         # round ends; a single point is a dot
                r = line_width / 2
                pen.ellipse((x - r, y - r, x + r, y + r), fill="black")
        return image

    def to_dict(self) -> dict:
        """Convert sketch to a JSON-serializable dictionary."""
        return {
            "strokes": [
                {
                    "points": s.points.tolist(),
                    "closed": s.closed,
                }
                for s in self.strokes
            ],
            "source_size": self.source_size,
        }

    @classmethod
    def from_dict(cls, data: dict) -> "Sketch":
        """Create a Sketch from a dictionary (e.g., loaded from JSON)."""
        strokes = [
            Stroke(
                points=np.array(s["points"]),
                closed=s.get("closed", False),
            )
            for s in data.get("strokes", [])
        ]
        return cls(
            strokes=strokes,
            source_size=tuple(data["source_size"]) if data.get("source_size") else None,
        )
