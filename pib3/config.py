"""Configuration dataclasses for pib3 package."""

import os
from dataclasses import dataclass, field
from typing import Dict, Literal, Optional, Sequence, Union

#: The robot's address if neither the program nor ``PIB3_HOST`` names one.
DEFAULT_HOST = "172.26.34.149"


def default_host() -> str:
    """The robot's address for programs that do not name one.

    That is the environment variable ``PIB3_HOST``, so that the same script
    runs with every robot, or else :data:`DEFAULT_HOST`.
    """
    return os.environ.get("PIB3_HOST", "").strip() or DEFAULT_HOST


@dataclass
class PaperConfig:
    """Configuration for the drawing surface (paper), in the robot TORSO frame.

    Coordinates are in meters in the torso frame — the frame the DH ``base`` is
    defined in, and the frame IK targets use. Any field left as ``None`` is
    auto-placed by ``sketch_to_trajectory`` around a reachable anchor (so the
    paper centre is reachable by construction); override these on hardware to
    match the real drawing surface.

    Attributes:
        start_x: Paper near-edge X (torso frame, m). None → auto from anchor.
        size: Paper width/height in meters (assumes square paper).
        height_z: Drawing-plane Z (torso frame, m). None → auto from anchor.
        center_y: Paper center Y (torso frame, m). None → auto from anchor.
        drawing_scale: Scale factor for drawing within paper bounds (0.0-1.0).
        lift_height: Pen-up distance in meters when moving between strokes.
    """
    start_x: Optional[float] = None
    size: float = 0.10
    height_z: Optional[float] = None
    center_y: Optional[float] = None
    drawing_scale: float = 0.8
    lift_height: float = 0.03


@dataclass
class IKConfig:
    """Configuration for the inverse kinematics solver.

    The solver is roboticstoolbox ``ikine_LM`` (Levenberg-Marquardt). Only
    ``max_iterations``, ``slimit`` and ``tolerance`` affect it.

    Attributes:
        max_iterations: Max iterations per IK search attempt (ikine_LM ilimit).
        slimit: Number of search attempts with random restarts per point
            (ikine_LM slimit). Higher values find solutions for more poses at
            the cost of more compute on hard/unreachable targets.
        tolerance: Position tolerance in meters.
        arm: Which arm to use for drawing ("left" or "right").
        grip_style: Drawing grip style:
            - "index_finger": Use extended index finger as drawing tool (default).
            - "pencil_grip": Clenched fist holding a pencil, tip near pinky base.
    """
    max_iterations: int = 300
    slimit: int = 100
    tolerance: float = 0.002
    arm: str = "left"
    grip_style: Literal["index_finger", "pencil_grip"] = "index_finger"


@dataclass
class ImageConfig:
    """Configuration for image-to-sketch conversion.

    Attributes:
        threshold: Black/white threshold (0-255).
        auto_foreground: Automatically detect minority pixels as foreground.
        simplify_tolerance: Douglas-Peucker simplification tolerance in pixels.
        min_contour_length: Minimum contour length in pixels.
        min_contour_points: Minimum vertices after simplification.
        margin: Margin/padding in normalized coordinates (0.0-1.0).
        optimize_path_order: Use TSP optimization to minimize pen-up travel.
    """
    threshold: int = 128
    auto_foreground: bool = True
    simplify_tolerance: float = 2.0
    min_contour_length: int = 10
    min_contour_points: int = 3
    margin: float = 0.05
    optimize_path_order: bool = True


@dataclass
class TrajectoryConfig:
    """Full configuration for trajectory generation.

    Combines paper, IK, and image settings with additional parameters.

    Attributes:
        paper: Paper/drawing surface configuration.
        ik: Inverse kinematics solver configuration.
        image: Image processing configuration.
        point_density: Interpolation density for smooth motion.
    """
    paper: PaperConfig = field(default_factory=PaperConfig)
    ik: IKConfig = field(default_factory=IKConfig)
    image: ImageConfig = field(default_factory=ImageConfig)
    point_density: float = 0.01


@dataclass
class LowLatencyConfig:
    """Configuration for low-latency direct Tinkerforge motor control.

    Bypasses ROS/rosbridge for motor commands, sending directly to
    Tinkerforge servo bricklets for reduced latency (~5-20ms vs ~100-200ms).

    This is the default motor control mode. The robot's own motor table says
    which servo hangs on which bricklet. Use ``motor_mode="ros"`` in the
    Robot constructor to use ROS-based motor control instead.

    Attributes:
        enabled: Enable low-latency mode for motor commands (default: True).
        tinkerforge_host: Tinkerforge brick daemon host (usually robot IP).
        tinkerforge_port: Tinkerforge brick daemon port (default: 4223).
        motor_mapping: Dict mapping motor names to (bricklet_uid, channel) tuples.
            If None, uses auto-discovery (recommended).
        sync_to_ros: If True, update local position cache after setting.
            This ensures get_joint() returns correct values after low-latency sets.
            Note: Does NOT publish to ROS topics (that would cause double commands).
        command_timeout: How long to wait for a servo bricklet's answer, in
            seconds. Commands themselves need no answer.
        use_robot_motor_config: Read the robot's own motor table from pib-api
            (``http://<host>:<api_port>/motor``) on connect. It gives the exact
            bricklet UID and pin of every motor, plus the ``invert`` flags and
            rotation ranges set in Cerebra, so direct control moves every joint
            exactly like the ROS path does. Falls back to bricklet
            auto-discovery when pib-api is unreachable.
        api_port: Port of pib-api on the robot.
    """
    enabled: bool = True
    tinkerforge_host: Optional[str] = None  # Defaults to RobotConfig.host
    tinkerforge_port: int = 4223
    motor_mapping: Optional[Dict[str, tuple]] = None
    sync_to_ros: bool = True  # Default to True - keeps local cache updated
    command_timeout: float = 1.0
    use_robot_motor_config: bool = True
    api_port: int = 5000


@dataclass
class RobotConfig:
    """Configuration for real robot connection.

    Use it with ``Robot.from_config(config)``.

    Attributes:
        host: Address of the robot. Default: the environment variable
            ``PIB3_HOST``, or 172.26.34.149 if that is not set.
        port: Rosbridge websocket port.
        timeout: Connection timeout in seconds.
        low_latency: Advanced Tinkerforge motor control settings.
            Motor commands use Tinkerforge by default (enabled=True).
            Set enabled=False to use ROS for motor control instead.
        estop_keys: Keys that trigger the emergency stop: True (Space, Esc,
            Numpad-0, Pause), False, or a list of key names.
        stop_button: Whether to show the on-screen STOP button: True, False,
            or "auto" (only if the keys cannot work on this computer).
        ai_owner: Name under which this program starts AI models on the
            robot. None: a name made from this computer and program.
    """
    host: str = field(default_factory=default_host)
    port: int = 9090
    timeout: float = 5.0
    low_latency: LowLatencyConfig = field(default_factory=LowLatencyConfig)
    estop_keys: Union[bool, str, Sequence[str]] = True
    stop_button: Union[bool, str] = True
    ai_owner: Optional[str] = None
