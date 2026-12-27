"""Simulated AI inference: OAK-D-shaped results from ordinary RGB frames.

The real robot runs its models on the OAK-D Lite's own accelerator and
publishes ``datatypes/DetectionArray`` messages (pixel boxes, named keypoints
and scalars; see :mod:`pib3.backends.detection_messages`). Webots gives us only
RGB pixels — so this module runs equivalent (or newer) models on the host
CPU/GPU and emits **the same message shape**.

Because the shape is identical, simulated results flow through the same
:class:`~pib3.backends.camera.AIDetectionReceiver` and come out as the same
typed ``Detection`` / ``HandLandmarks`` / ``PoseKeypoints`` objects. Code
written against ``robot.ai`` runs unchanged against ``sim.ai``.

The topologies match by construction, which is why this works at all:

===================  ==============================  ============================
pib3 type            Convention                      Simulated with
===================  ==============================  ============================
``PoseKeypoints``    17 COCO keypoints               ultralytics ``*-pose``
``HandLandmarks``    21 MediaPipe hand landmarks     ``mediapipe`` HandLandmarker
``Detection``        box + class name                ultralytics detect/seg
===================  ==============================  ============================

Both backends are optional dependencies, imported lazily::

    pip install ultralytics      # detection, pose, segmentation
    pip install mediapipe        # hand landmarks (model: 8 MB, downloaded once)

The robot's other models (faces, emotion, head pose, QR codes) have no
simulated equivalent; ``set_model`` says so and ``"recognition"`` (Webots
ground truth) needs no model at all.

.. note::
   Running MediaPipe *here* is not a contradiction of the course guidance to
   avoid it on the Raspberry Pi. On the Pi it duplicated work the OAK-D does
   in silicon; on a laptop it is the closest available stand-in for exactly
   that silicon.
"""

import logging
import os
import sys
import time
from pathlib import Path
from typing import Any, Dict, List, Optional

import numpy as np

from .._download import CACHE_DIR, download
from ..types import AIModel, resolve_model_name
from .detection_messages import (
    COCO_KEYPOINT_NAMES,
    HAND_KEYPOINT_NAMES,
    make_detection,
)

logger = logging.getLogger(__name__)


# ==================== RLE ENCODING ====================


def rle_encode(mask: np.ndarray) -> Dict[str, Any]:
    """
    Run-length encode a segmentation mask.

    Inverse of :func:`~pib3.backends.robot.rle_decode`, producing the same
    ``{"runs", "values", "shape"}`` dict the robot's on-board encoder emits,
    so simulated masks decode with the identical helper.

    Args:
        mask: 2-D array of per-pixel class/instance values.

    Returns:
        Dict with ``runs`` (run lengths), ``values`` (value per run) and
        ``shape`` ``[height, width]``.
    """
    flat = np.asarray(mask).ravel()
    if flat.size == 0:
        return {"runs": [], "values": [], "shape": list(np.shape(mask))}

    # Boundaries where the value changes; run lengths are the gaps between.
    change = np.flatnonzero(np.diff(flat)) + 1
    starts = np.concatenate(([0], change))
    ends = np.concatenate((change, [flat.size]))
    return {
        "runs": (ends - starts).astype(int).tolist(),
        "values": flat[starts].astype(int).tolist(),
        "shape": [int(mask.shape[0]), int(mask.shape[1])],
    }


# ==================== MODEL NAME MAPPING ====================

#: Maps the robot's model ids onto weights available off the shelf. Where no
#: host-side equivalent of the OAK-D blob exists, the closest current model is
#: substituted — that is the point of "or more up to date". Deprecated names
#: (``yolov6n``, ``yolo11n``, ``pose`` …) are resolved through
#: :data:`pib3.types.DEPRECATED_MODEL_ALIASES` first, as on the robot.
SIM_MODEL_ALIASES: Dict[str, str] = {
    # Detection — the robot runs the same YOLO26 sizes (its own RVC2 builds).
    AIModel.YOLO26S.value: "yolo26s.pt",
    AIModel.YOLO26N.value: "yolo26n.pt",
    AIModel.YOLO26M.value: "yolo26m.pt",      # laptop only
    # Pose — both sides are YOLO26 with 17 COCO keypoints.
    AIModel.POSE_YOLO.value: "yolo26s-pose.pt",
    AIModel.POSE_YOLO26N.value: "yolo26n-pose.pt",
    AIModel.POSE_YOLO26M.value: "yolo26m-pose.pt",   # laptop only
    # Hand — handled by MediaPipe, not ultralytics (see MediaPipeHands).
    AIModel.HAND.value: "hand",
    "hand_tracking": "hand",
    "hand_tracking_mp": "hand",
    # Simulation only: the robot has no segmentation model.
    "segmentation": "yolo26n-seg.pt",
}

#: Model ids with no simulated equivalent: the robot's face, emotion, head
#: pose and QR models, and names of models the robot no longer has.
UNSUPPORTED_IN_SIM = (
    {m.value for m in AIModel} - set(SIM_MODEL_ALIASES)
) | {"gaze", "lines", "person", "facemesh_crop", "facial_landmarks_68_crop"}


def simulated_models() -> Dict[str, str]:
    """Model ids the simulation can run, mapped to their task."""
    return {
        AIModel.YOLO26S.value: "object_detection",
        AIModel.YOLO26N.value: "object_detection",
        AIModel.YOLO26M.value: "object_detection",
        AIModel.POSE_YOLO.value: "pose_estimation",
        AIModel.POSE_YOLO26N.value: "pose_estimation",
        AIModel.POSE_YOLO26M.value: "pose_estimation",
        AIModel.HAND.value: "hand_tracking",
        "segmentation": "instance_segmentation",   # simulation only
    }


#: Environment variable naming a folder with weights files (``yolo26s.pt``
#: ...), for computers without internet access.
WEIGHTS_DIR_VARIABLE = "PIB3_WEIGHTS_DIR"


def resolve_weights(weights: str) -> str:
    """Where to load a weights file from, preferring a local copy.

    Looks in ``$PIB3_WEIGHTS_DIR``, then next to the running script, then in
    the working directory. Without a local copy the name is returned
    unchanged, and ultralytics downloads the file on first use (which needs
    internet).
    """
    if os.path.isabs(weights) or os.sep in weights:
        return weights
    folders = [os.environ.get(WEIGHTS_DIR_VARIABLE)]
    if sys.argv and sys.argv[0]:
        folders.append(str(Path(sys.argv[0]).resolve().parent))
    folders.append(os.getcwd())
    for folder in filter(None, folders):
        candidate = Path(folder) / weights
        if candidate.is_file():
            return str(candidate)
    return weights


# ==================== RUNNERS ====================


class SimInference:
    """Base class: turn one BGR frame into the robot's detections."""

    def infer(self, bgr: np.ndarray) -> List[dict]:
        """Run the model; return ``Detection`` dicts in pixels of ``bgr``."""
        raise NotImplementedError

    def close(self) -> None:
        """Release any held resources."""


class _UltralyticsBase(SimInference):
    """Shared loading and box conversion for ultralytics models."""

    # conf 0.5 is the threshold of the robot's YOLO archives, so a scene shows
    # the same boxes in Webots as at a station.
    def __init__(self, weights: str, conf: float = 0.5):
        try:
            from ultralytics import YOLO
        except ImportError as exc:
            raise ImportError(
                "ultralytics is required for simulated detection/pose/"
                "segmentation. Install it with:  pip install ultralytics\n"
                "Alternatively use sim.ai.set_model('recognition') for "
                "Webots ground truth, which needs no model at all."
            ) from exc
        self._net = YOLO(resolve_weights(weights))
        self._conf = conf
        self.weights = weights
        # nms=False picks YOLO26's end-to-end (NMS-free) head, the one its
        # benchmarks and ONNX exports use; ultralytics otherwise runs its
        # one-to-many head plus NMS. Only passed when that head exists, since
        # older models log a warning for it.
        try:
            head = self._net.model.model[-1]
        except (AttributeError, IndexError, TypeError):
            head = None
        self._extra = (
            {"nms": False} if getattr(head, "one2one_cv2", None) is not None else {}
        )

    def _predict(self, bgr: np.ndarray):
        return self._net(bgr, conf=self._conf, verbose=False, **self._extra)

    @staticmethod
    def _detection(
        box, names: dict, keypoints=(), mask_rle=None, keypoint_scores=None
    ) -> dict:
        """One ultralytics box -> the robot's ``Detection`` dict (pixels)."""
        x1, y1, x2, y2 = (float(v) for v in box.xyxy[0].tolist())
        return make_detection(
            label=str(names.get(int(box.cls[0]), "")),
            score=float(box.conf[0]),
            box=(x1, y1, x2, y2),
            keypoints=keypoints,
            mask_rle=mask_rle,
            keypoint_scores=keypoint_scores,
        )


class UltralyticsDetector(_UltralyticsBase):
    """Object detection — one ``Detection`` per box."""

    def infer(self, bgr: np.ndarray) -> List[dict]:
        detections = []
        for res in self._predict(bgr):
            names = getattr(res, "names", {}) or {}
            for box in getattr(res, "boxes", None) or []:
                detections.append(self._detection(box, names))
        return detections


class UltralyticsSegmenter(_UltralyticsBase):
    """Instance segmentation — boxes plus a ``mask_rle`` per object.

    The robot has no segmentation model, so ``mask_rle`` is an extension of
    the simulation's detections.
    """

    def infer(self, bgr: np.ndarray) -> List[dict]:
        detections = []
        for res in self._predict(bgr):
            names = getattr(res, "names", {}) or {}
            boxes = getattr(res, "boxes", None) or []
            masks = getattr(res, "masks", None)
            mask_data = masks.data if masks is not None else None

            for i, box in enumerate(boxes):
                mask_rle = None
                if mask_data is not None and i < len(mask_data):
                    binary = (mask_data[i].cpu().numpy() > 0.5).astype(np.uint8)
                    mask_rle = rle_encode(binary)
                detections.append(self._detection(box, names, mask_rle=mask_rle))
        return detections


class UltralyticsPose(_UltralyticsBase):
    """Body pose — a person box with the 17 COCO keypoints, named as the robot's."""

    def infer(self, bgr: np.ndarray) -> List[dict]:
        detections = []
        for res in self._predict(bgr):
            names = getattr(res, "names", {}) or {}
            boxes = getattr(res, "boxes", None) or []
            kps = getattr(res, "keypoints", None)
            if kps is None:
                continue

            xy = kps.xy.cpu().numpy()                      # (n, 17, 2) pixels
            conf = kps.conf.cpu().numpy() if kps.conf is not None else None
            for i in range(min(len(xy), len(boxes))):
                keypoints = [
                    (name, float(x), float(y))
                    for name, (x, y) in zip(COCO_KEYPOINT_NAMES, xy[i])
                ]
                scores = None if conf is None else conf[i].tolist()
                detections.append(
                    self._detection(boxes[i], names, keypoints, keypoint_scores=scores)
                )
        return detections


class MediaPipeHands(SimInference):
    """Hand landmarks — 21 points, matching pib3's HAND_* index constants.

    The OAK-D runs a MediaPipe-derived hand model on-device, so using
    MediaPipe on the host reproduces the same landmark topology rather than
    approximating it.
    """

    def __init__(self, max_hands: int = 2, min_confidence: float = 0.5):
        try:
            import mediapipe as mp
            from mediapipe.tasks import python as tasks
            from mediapipe.tasks.python import vision
        except ImportError as exc:
            raise ImportError(
                "mediapipe is required for simulated hand landmarks. "
                "Install it with:  pip install mediapipe\n"
                "(Laptop only — on the Raspberry Pi use the OAK-D's "
                "on-device hand model instead.)"
            ) from exc
        self._mp = mp
        # The bytes, not the path: MediaPipe cannot open a path with umlauts
        # on Windows.
        model = Path(_hand_model_file()).read_bytes()
        self._hands = vision.HandLandmarker.create_from_options(vision.HandLandmarkerOptions(
            base_options=tasks.BaseOptions(model_asset_buffer=model),
            running_mode=vision.RunningMode.VIDEO,       # follows a hand between images
            num_hands=max_hands,
            min_hand_detection_confidence=min_confidence,
            min_hand_presence_confidence=min_confidence,
            min_tracking_confidence=min_confidence,
        ))
        self._time_ms = 0

    def infer(self, bgr: np.ndarray) -> List[dict]:
        height, width = bgr.shape[:2]
        # MediaPipe wants RGB; OpenCV/Webots give BGR.
        image = self._mp.Image(image_format=self._mp.ImageFormat.SRGB,
                               data=np.ascontiguousarray(bgr[:, :, ::-1]))
        # Each image needs a later time than the one before.
        self._time_ms = max(self._time_ms + 1, time.monotonic_ns() // 1_000_000)
        result = self._hands.detect_for_video(image, self._time_ms)

        detections = []
        for i, landmarks in enumerate(result.hand_landmarks):
            points = [
                (name, lm.x * width, lm.y * height)
                for name, lm in zip(HAND_KEYPOINT_NAMES, landmarks)
            ]
            xs = [x for _, x, _ in points]
            ys = [y for _, _, y in points]
            scalars = {}
            score = 1.0
            if i < len(result.handedness) and result.handedness[i]:
                top = result.handedness[i][0]
                # As the robot's ``handedness``: the probability that it is
                # the person's right hand. (MediaPipe's old mp.solutions API
                # had it the other way round, because it assumed a mirrored
                # selfie image.)
                is_right = top.category_name.lower() == "right"
                scalars["handedness"] = top.score if is_right else 1.0 - top.score
                score = float(top.score)
            scalars["landmark_score"] = score
            detections.append(make_detection(
                label="hand",
                score=score,
                box=(min(xs), min(ys), max(xs), max(ys)),
                keypoints=points,
                scalars=scalars,
            ))
        return detections

    def close(self) -> None:
        try:
            self._hands.close()
        except Exception:
            pass


#: The hand model and where MediaPipe offers it.
HAND_MODEL_FILE = "hand_landmarker.task"
HAND_MODEL_URL = ("https://storage.googleapis.com/mediapipe-models/hand_landmarker/"
                  f"hand_landmarker/float16/1/{HAND_MODEL_FILE}")


def _hand_model_file() -> str:
    """MediaPipe's hand model: a local copy, or downloaded once and kept.

    Local copies are looked for like weights, see :func:`resolve_weights`.

    Raises:
        RuntimeError: if it is not there and cannot be downloaded.
    """
    found = resolve_weights(HAND_MODEL_FILE)
    if os.path.isfile(found):
        return found
    kept = CACHE_DIR / "models" / HAND_MODEL_FILE
    if not kept.exists():
        logger.warning("Downloading MediaPipe's hand model (once, 8 MB).")
        try:
            download(HAND_MODEL_URL, kept)
        except (OSError, ValueError) as exc:
            raise RuntimeError(
                f"The hand model is missing and cannot be downloaded ({exc}). Without "
                f"internet, put {HAND_MODEL_FILE} next to your program; it is at "
                f"{HAND_MODEL_URL}"
            ) from exc
    return str(kept)


# ==================== FACTORY ====================


def inference_ms(
    model_name: str, image: Optional[np.ndarray] = None, repeats: int = 3
) -> float:
    """Milliseconds one frame takes with this model on this computer.

    Loads the model, runs it once to warm up, then times ``repeats`` frames
    of ``image`` (default: a grey 640x360 frame, the size of the Webots and
    webcam images after scaling) and returns the median. Use it to choose a
    model size for a laptop before starting it with ``sim.ai.set_model``.
    """
    frame = image if image is not None else np.full((360, 640, 3), 114, np.uint8)
    runner = build_runner(model_name)
    try:
        runner.infer(frame)
        times = []
        for _ in range(max(1, repeats)):
            started = time.perf_counter()
            runner.infer(frame)
            times.append((time.perf_counter() - started) * 1000.0)
    finally:
        runner.close()
    return sorted(times)[len(times) // 2]


def build_runner(model_name: str, **kwargs) -> SimInference:
    """
    Create the simulated-inference runner for a robot model id.

    Args:
        model_name: An ``AIModel`` value (``AIModel.YOLO26N``,
            ``AIModel.HAND``, …), ``"segmentation"`` (simulation only) or a
            direct weights filename (``"yolo26s-pose.pt"``). Deprecated names
            are remapped with a DeprecationWarning.
        **kwargs: Forwarded to the runner (e.g. ``conf=0.4``).

    Returns:
        A :class:`SimInference` whose ``infer()`` yields robot-shaped results.

    Raises:
        ValueError: for models with no simulated equivalent (faces, emotion,
            head pose, QR codes).
        ImportError: if the needed optional backend is not installed.
    """
    name = resolve_model_name(model_name, stacklevel=2)

    if name in UNSUPPORTED_IN_SIM:
        raise ValueError(
            f"{name!r} has no simulated equivalent. Use the real OAK-D "
            f"station for it, or pick another model."
        )

    weights = SIM_MODEL_ALIASES.get(name, name)

    if weights == "hand":
        return MediaPipeHands(**kwargs)
    if "-pose" in weights:
        return UltralyticsPose(weights, **kwargs)
    if "-seg" in weights or weights.startswith("FastSAM"):
        return UltralyticsSegmenter(weights, **kwargs)
    return UltralyticsDetector(weights, **kwargs)
