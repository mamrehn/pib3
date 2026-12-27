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
    """Where the sheet of paper lies, and how the picture fills it.

    Meters from the middle of pib's torso (the frame of the pib SDK):
    x counts **backwards**, so in front of pib it is negative; y counts to
    pib's right; z counts up. The torso's middle is 0.355 m above the bottom of
    pib's base.

    Anything left at ``None`` gets a place where the arm draws well at that
    height. ``trajectory.metadata["paper_config"]`` tells where that is: put
    the real sheet there, or set the values to where yours lies.

    Attributes:
        start_x: x of the edge that is far from pib, where the top of the
            picture is.
        size: Width and height of the (square) paper.
        height_z: z of the paper. None: 0.2, that is 0.555 above the bottom of
            pib's base.
        center_y: y of the paper's middle.
        drawing_scale: Share of the paper that the picture fills (0.0-1.0).
        lift_height: How high the pen is lifted between strokes.
        rotation: Turns the picture on the paper, in degrees counter-clockwise.
            With 0, pib sees it upright; with 180, somebody who faces pib does.
    """
    start_x: Optional[float] = None
    size: float = 0.10
    height_z: Optional[float] = None
    center_y: Optional[float] = None
    drawing_scale: float = 0.8
    lift_height: float = 0.03
    rotation: float = 0.0


@dataclass
class IKConfig:
    """Which arm draws, and with what.

    Attributes:
        max_iterations: No longer used (since 0.4 the solver needs no tuning).
        slimit: No longer used.
        tolerance: How far from its place a point still counts as reached, in
            meters.
        arm: Which arm to use for drawing ("left" or "right").
        grip_style: What touches the paper:
            - "index_finger": the tip of the stretched index finger (default).
            - "pencil_grip": a pencil in the fist, which stands out below the
              little finger.
        pen_length: How far the pen's tip stands out, in meters: below the
            little finger (None: 0.05), or beyond the tip of the index finger
            if a pen is fixed to it (None: no pen).
    """
    max_iterations: int = 300
    slimit: int = 100
    tolerance: float = 0.002
    arm: str = "left"
    grip_style: Literal["index_finger", "pencil_grip"] = "index_finger"
    pen_length: Optional[float] = None


@dataclass
class ImageConfig:
    """How a picture becomes strokes.

    Lengths in pixels are those of the picture as it is given.

    Attributes:
        threshold: What counts as drawn. "auto" (default): whatever is clearly
            darker than the paper around it, also in a photo that is darker at
            one side or shows the table around the sheet. Or a brightness from 0 (black) to 255 (white): all that
            is darker.
        auto_foreground: Also find light lines on a dark ground, as on a
            blackboard. False: only dark lines count.
        trace: What becomes a stroke:
            - "auto" (default): the middle of lines, the outline of filled
              shapes.
            - "centerline": the middle of everything.
            - "outline": the outline of everything, also of lines; pib then
              draws each line twice, along both edges.
        simplify_tolerance: How far a stroke may be from the drawn line, in
            pixels. Larger values give fewer points.
        min_contour_length: Leave out what is smaller, in pixels around it:
            specks of dust and noise.
        min_contour_points: Leave out outlines with fewer corners.
        margin: Empty border around the picture, as a share of the paper.
        optimize_path_order: Draw what is near next, so that the pen travels
            less in the air.
        crop: Let the drawing fill the paper, whatever empty space the picture
            has around it.
    """
    threshold: Union[int, Literal["auto"]] = "auto"
    auto_foreground: bool = True
    simplify_tolerance: float = 1.0
    min_contour_length: int = 10
    min_contour_points: int = 3
    margin: float = 0.05
    optimize_path_order: bool = True
    trace: Literal["auto", "centerline", "outline"] = "auto"
    crop: bool = False


@dataclass
class TrajectoryConfig:
    """How a picture becomes a movement of the arm.

    Attributes:
        paper: Where the paper lies.
        ik: Which arm draws, and with what.
        image: What counts as a line in the picture.
        point_density: Distance between two points of a stroke, as a share of
            the picture: 0.01 is about 1 mm on a sheet of 10 cm. Smaller values
            draw slower and finer.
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
