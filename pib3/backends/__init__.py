"""Robot control backends for pib3 package."""

from .base import RobotBackend
from .webots import WebotsBackend
from .robot import RealRobotBackend, rle_decode, build_motor_mapping, PIB_SERVO_CHANNELS
from .rosbridge import RosConnection, ServiceError, Subscription
from .camera import (
    # Dataclasses
    BoundingBox,
    Detection,
    Keypoint,
    FingerAngles,
    HandLandmarks,
    PoseKeypoints,
    AIModelInfo,
    CameraFrame,
    # Enums
    Handedness,
    # Receivers
    CameraFrameReceiver,
    AIDetectionReceiver,
    AISubsystem,
    # Utilities
    parse_detection_message,
    # Constants
    COCO_LABELS,
)
from .detection_messages import (
    COCO_KEYPOINT_NAMES,
    HAND_KEYPOINT_NAMES,
    detection_topic,
    make_detection,
    make_detection_array,
)
from .webots_camera import (
    WebotsCameraSubsystem,
    WebotsAISubsystem,
    RECOGNITION_MODEL,
)
from .sim_ai import (
    rle_encode,
    build_runner,
    SimInference,
    SIM_MODEL_ALIASES,
)
from .audio import (
    # Unified audio system - enums
    AudioOutput,
    AudioInput,
    # Device management
    AudioDevice,
    list_audio_devices,
    list_audio_input_devices,
    list_audio_output_devices,
    get_default_audio_input_device,
    get_default_audio_output_device,
    # Playback
    LocalAudioPlayer,
    RobotAudioPlayer,
    # Recording
    LocalAudioRecorder,
    RobotAudioRecorder,
    AudioStreamReceiver,
    # TTS
    PiperTTS,
    # Utilities
    load_audio_file,
    save_audio_file,
    resample_audio,
    DEFAULT_SAMPLE_RATE,
    ROBOT_PLAYBACK_SAMPLE_RATE,
    ROBOT_MIC_SAMPLE_RATE,
)

__all__ = [
    "RobotBackend",
    "WebotsBackend",
    "RealRobotBackend",
    "rle_decode",
    # Low-latency motor control helpers
    "build_motor_mapping",
    "PIB_SERVO_CHANNELS",
    # The robot's ROS side
    "RosConnection",
    "ServiceError",
    "Subscription",
    # Camera/AI dataclasses
    "BoundingBox",
    "Detection",
    "Keypoint",
    "FingerAngles",
    "HandLandmarks",
    "PoseKeypoints",
    "AIModelInfo",
    "CameraFrame",
    # Camera/AI enums
    "Handedness",
    # Camera/AI receivers
    "CameraFrameReceiver",
    "AIDetectionReceiver",
    "AISubsystem",
    # Camera/AI utilities
    "parse_detection_message",
    "COCO_LABELS",
    "COCO_KEYPOINT_NAMES",
    "HAND_KEYPOINT_NAMES",
    "detection_topic",
    "make_detection",
    "make_detection_array",
    # Simulated perception (Webots)
    "WebotsCameraSubsystem",
    "WebotsAISubsystem",
    "RECOGNITION_MODEL",
    "rle_encode",
    "build_runner",
    "SimInference",
    "SIM_MODEL_ALIASES",
    # Unified audio system - enums
    "AudioOutput",
    "AudioInput",
    # Device management
    "AudioDevice",
    "list_audio_devices",
    "list_audio_input_devices",
    "list_audio_output_devices",
    "get_default_audio_input_device",
    "get_default_audio_output_device",
    # Playback
    "LocalAudioPlayer",
    "RobotAudioPlayer",
    # Recording
    "LocalAudioRecorder",
    "RobotAudioRecorder",
    "AudioStreamReceiver",
    # TTS
    "PiperTTS",
    # Utilities
    "load_audio_file",
    "save_audio_file",
    "resample_audio",
    "DEFAULT_SAMPLE_RATE",
    "ROBOT_PLAYBACK_SAMPLE_RATE",
    "ROBOT_MIC_SAMPLE_RATE",
]
