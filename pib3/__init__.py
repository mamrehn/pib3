"""
pib3 - Inverse kinematics and trajectory generation for the PIB robot.

This package provides tools to:
1. Convert images to 2D drawing strokes
2. Generate robot trajectories using inverse kinematics
3. Execute trajectories on Webots simulation or real robot

Quick Start:
    >>> from pib3 import Robot, Joint
    >>>
    >>> # Connect and control the robot (uses Tinkerforge direct control by default)
    >>> with Robot(host="172.26.34.149") as robot:
    ...     robot.set_joint(Joint.ELBOW_LEFT, 50.0)
    ...     angle = robot.get_joint(Joint.ELBOW_LEFT)
    >>>
    >>> # Bring the fingertip to a place: 35 cm in front, 20 cm to the left
    >>> with Robot(host="172.26.34.149") as robot:
    ...     robot.move_hand("left", [-350, -200, 400], speed=30)
    >>>
    >>> # Generate and run a drawing trajectory
    >>> import pib3
    >>> trajectory = pib3.generate_trajectory("drawing.png")
    >>> with Robot(host="172.26.34.149") as robot:
    ...     robot.run_trajectory(trajectory)
    >>>
    >>> # AI detection via subsystem API:
    >>> from pib3 import Robot, AIModel
    >>> with Robot(host="...") as robot:
    ...     robot.ai.set_model(AIModel.HAND)
    ...     for hand in robot.ai.get_hand_landmarks():
    ...         print(f"{hand.handedness}: {hand.finger_angles.index:.0f}°")
"""

from pathlib import Path
from typing import TYPE_CHECKING, Callable, Dict, Optional, Union

if TYPE_CHECKING:
    import numpy as np
    import PIL.Image

# Core types
from .types import (
    DEPRECATED_MODEL_ALIASES, LAPTOP_ONLY_MODELS, LEFT_HAND_JOINTS, RIGHT_HAND_JOINTS,
    AIModel, HandPose, ImuType, Joint, Sketch, Stroke,
)

# Emergency stop
from .safety import EmergencyStopError, DEFAULT_STOP_KEYS

# Configuration
from .config import PaperConfig, IKConfig, ImageConfig, TrajectoryConfig, LowLatencyConfig, RobotConfig

# Core functions
from .image import image_to_sketch
from .kinematics import IKSolution, forward_kinematics, solve_ik
from .trajectory import Trajectory, sketch_to_trajectory, verify_ik

# Backends
from .backends import (
    RobotBackend,
    WebotsBackend,
    RealRobotBackend,
    # Camera/AI types
    Detection,
    HandLandmarks,
    FingerAngles,
    PoseKeypoints,
    BoundingBox,
    Keypoint,
    Handedness,
    CameraFrame,
    CameraFrameReceiver,
    AIDetectionReceiver,
    parse_detection_message,
    COCO_LABELS,
    # Audio enums
    AudioOutput,
    AudioInput,
    # Audio device management
    AudioDevice,
    list_audio_devices,
    # TTS
    PiperTTS,
    # Audio utilities
    load_audio_file,
    save_audio_file,
    AudioStreamReceiver,
    # Low-latency motor control helpers
    build_motor_mapping,
    PIB_SERVO_CHANNELS,
    # The robot's ROS side
    ServiceError,
    Subscription,
)

# Convenience aliases
Webots = WebotsBackend
Robot = RealRobotBackend


__version__ = "0.3.1"

__all__ = [
    # Version
    "__version__",
    # Types
    "Joint",
    "Stroke",
    "Sketch",
    "Trajectory",
    "AIModel",
    "DEPRECATED_MODEL_ALIASES",
    "LAPTOP_ONLY_MODELS",
    "ImuType",
    # Emergency stop
    "EmergencyStopError",
    "DEFAULT_STOP_KEYS",
    # Config
    "PaperConfig",
    "IKConfig",
    "ImageConfig",
    "TrajectoryConfig",
    "LowLatencyConfig",
    "RobotConfig",
    # Functions
    "image_to_sketch",
    "sketch_to_trajectory",
    "generate_trajectory",
    "solve_ik",
    "forward_kinematics",
    "IKSolution",
    "verify_ik",
    # Backends
    "RobotBackend",
    "WebotsBackend",
    "RealRobotBackend",
    # Camera/AI types
    "Detection",
    "HandLandmarks",
    "FingerAngles",
    "PoseKeypoints",
    "BoundingBox",
    "Keypoint",
    "Handedness",
    "CameraFrame",
    "CameraFrameReceiver",
    "AIDetectionReceiver",
    "parse_detection_message",
    "COCO_LABELS",
    # Audio enums
    "AudioOutput",
    "AudioInput",
    # Aliases
    "Webots",
    "Robot",
    # Hand poses
    "HandPose",
    "LEFT_HAND_JOINTS",
    "RIGHT_HAND_JOINTS",
    # Audio device management
    "AudioDevice",
    "list_audio_devices",
    # TTS
    "PiperTTS",
    # Audio utilities
    "load_audio_file",
    "save_audio_file",
    "AudioStreamReceiver",
    # Low-latency motor control helpers
    "build_motor_mapping",
    "PIB_SERVO_CHANNELS",
    # The robot's ROS side
    "ServiceError",
    "Subscription",
]


def generate_trajectory(
    image: Union[str, Path, "np.ndarray", "PIL.Image.Image"],
    output_path: Optional[Union[str, Path]] = None,
    config: Optional[TrajectoryConfig] = None,
    initial_q: Optional[Union["np.ndarray", Dict[str, float], Trajectory]] = None,
    progress_callback: Optional[Callable[[int, int, bool], None]] = None,
) -> Trajectory:
    """
    Turn a picture into the movement of an arm that draws it.

    The same as :func:`~pib3.image_to_sketch` and then
    :func:`~pib3.sketch_to_trajectory`.

    Args:
        image: The picture: path of a file, numpy array (RGB) or PIL Image.
        output_path: Also save the movement in this file (JSON).
        config: Paper, arm, pen and picture settings. None: the defaults.
        initial_q: Where the arm is before, so that it begins close to there:
            the trajectory drawn before, or a dict of joint angles in radians
            (``robot.get_joints(unit="rad")`` of the real robot). None: the most
            comfortable pose.
        progress_callback: Called after each computed arm pose with
            ``(done, total, reached)``.

    Returns:
        The movement, for ``robot.run_trajectory()``. ``metadata["paper_config"]``
        says where the paper has to lie, in meters from the middle of the torso.

    Raises:
        FileNotFoundError: if the picture does not exist.
        ValueError: if there is nothing to draw or a setting is invalid.
        RuntimeError: if the arm reaches no point of the drawing.

    Examples:
        >>> import pib3
        >>> trajectory = pib3.generate_trajectory("my_drawing.png")
        >>> trajectory.to_json("output.json")

        >>> # A larger sheet
        >>> from pib3 import PaperConfig, TrajectoryConfig
        >>> config = TrajectoryConfig(paper=PaperConfig(size=0.20))
        >>> trajectory = pib3.generate_trajectory("drawing.png", config=config)

        >>> # One picture after the other
        >>> first = pib3.generate_trajectory("image1.png")
        >>> second = pib3.generate_trajectory("image2.png", initial_q=first)
    """
    if config is None:
        config = TrajectoryConfig()

    # Step 1: Image to sketch
    sketch = image_to_sketch(image, config.image)

    # Step 2: Sketch to trajectory
    trajectory = sketch_to_trajectory(
        sketch, config, initial_q=initial_q, progress_callback=progress_callback
    )

    # Optional: Save to file
    if output_path is not None:
        trajectory.to_json(output_path)

    return trajectory
