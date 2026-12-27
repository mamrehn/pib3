"""Real robot backend via rosbridge for pib3 package."""

import base64
import getpass
import hashlib
import json
import logging
import math
import socket
import threading
import time
import uuid
import urllib.parse
import urllib.request
from dataclasses import replace
from typing import (
    TYPE_CHECKING, Any, Callable, Dict, FrozenSet, Iterable, List, Optional, Sequence, Set, Tuple, Union,
)

import numpy as np

from .._threads import wait as wait_for
from .base import JointsType, RobotBackend, UnitType
from .hints import Report, hint
from .audio import (
    DEFAULT_SAMPLE_RATE, ROBOT_VOICE, AudioInput, AudioOutput, RobotAudioPlayer, RobotAudioRecorder,
)
from .rosbridge import RosConnection, ServiceError, Subscription, check_port
from ..config import DEFAULT_HOST, LowLatencyConfig, RobotConfig, default_host
from ..kinematics import joints_mirrored_in
from ..safety import (
    ESTOP_TOPIC, ESTOP_TOPIC_TYPE, estop_message, estop_sender, parse_estop_message,
)
from ..types import DEFAULT_MOTOR_SETTINGS, ImuType, AIModel, resolve_model_name
from .detection_messages import detection_topic

if TYPE_CHECKING:
    from tinkerforge.bricklet_servo_v2 import BrickletServoV2

    from .camera import AISubsystem, CameraSubsystem

logger = logging.getLogger(__name__)

# Type alias for Tinkerforge motor mapping: motor_name -> (bricklet_uid, channel)
TinkerforgeMotorMapping = Dict[str, Tuple[str, int]]


# Standard PIB servo channel assignments (same wiring for all robots).
# Maps motor names to (bricklet_number, channel) tuples.
# Bricklet UIDs differ per robot, but bricklet/channel assignments are consistent.
#
# Reference UIDs (from webapp / experts):
#   Servo Bricklet 1: 2cPP  -> Right arm + hand
#   Servo Bricklet 2: 2cPm  -> Shoulders (horizontal + vertical), head
#   Servo Bricklet 3: 2cPQ  -> Left arm + hand
PIB_SERVO_CHANNELS = {
    # Servo Bricklet 1 - Right arm + hand
    "upper_arm_right_rotation": (1, 9),
    "elbow_right": (1, 8),
    "lower_arm_right_rotation": (1, 7),
    "wrist_right": (1, 6),
    "thumb_right_opposition": (1, 0),
    "thumb_right_stretch": (1, 1),
    "index_right_stretch": (1, 2),
    "middle_right_stretch": (1, 3),
    "ring_right_stretch": (1, 4),
    "pinky_right_stretch": (1, 5),

    # Servo Bricklet 2 - Shoulders, head
    "shoulder_horizontal_right": (2, 0),
    "shoulder_vertical_right": (2, 1),
    "turn_head_motor": (2, 4),
    "tilt_forward_motor": (2, 5),
    "shoulder_horizontal_left": (2, 8),
    "shoulder_vertical_left": (2, 9),

    # Servo Bricklet 3 - Left arm + hand
    "upper_arm_left_rotation": (3, 9),
    "elbow_left": (3, 8),
    "lower_arm_left_rotation": (3, 7),
    "wrist_left": (3, 6),
    "thumb_left_opposition": (3, 0),
    "thumb_left_stretch": (3, 1),
    "index_left_stretch": (3, 2),
    "middle_left_stretch": (3, 3),
    "ring_left_stretch": (3, 4),
    "pinky_left_stretch": (3, 5),
}

# Known servo bricklet UIDs from the webapp (experts' reference).
# Used to validate auto-discovery ordering.
# Maps bricklet role number -> expected UID.
KNOWN_SERVO_UIDS = {
    1: "2cPP",  # Right arm + hand
    2: "2cPm",  # Shoulders (horizontal + vertical), head
    3: "2cPQ",  # Left arm + hand
}


def build_motor_mapping(
    servo1_uid: str,
    servo2_uid: str,
    servo3_uid: str,
) -> TinkerforgeMotorMapping:
    """
    Build motor mapping from servo bricklet UIDs.

    Uses the standard PIB wiring (:data:`PIB_SERVO_CHANNELS`) where:
    - servo1: Right arm + right hand
    - servo2: Shoulders (horizontal + vertical), head
    - servo3: Left arm + left hand

    Args:
        servo1_uid: UID of servo bricklet for right arm + hand.
        servo2_uid: UID of servo bricklet for shoulders + head.
        servo3_uid: UID of servo bricklet for left arm + hand.

    Returns:
        Complete motor mapping dict for LowLatencyConfig.

    Examples:
        >>> uids = robot.discover_servo_bricklets()
        >>> # Determine which UID is which by testing
        >>> mapping = build_motor_mapping(
        ...     servo1_uid=uids[0],  # Right arm
        ...     servo2_uid=uids[1],  # Shoulders + head
        ...     servo3_uid=uids[2],  # Left arm
        ... )
        >>> robot.configure_motor_mapping(mapping)
    """
    uids = {1: servo1_uid, 2: servo2_uid, 3: servo3_uid}
    return {
        motor: (uids[bricklet], channel)
        for motor, (bricklet, channel) in PIB_SERVO_CHANNELS.items()
    }


# Motor pins as stored in the robot's database: (bricklet_uid, pin, invert).
MotorPins = List[Tuple[str, int, bool]]


#: Fields of the robot's motor settings: ROS name -> name in pib-api's JSON.
_MOTOR_SETTING_KEYS = {
    "turned_on": "turnedOn",
    "visible": "visible",
    "invert": "invert",
    "velocity": "velocity",
    "acceleration": "acceleration",
    "deceleration": "deceleration",
    "pulse_width_min": "pulseWidthMin",
    "pulse_width_max": "pulseWidthMax",
    "period": "period",
    "rotation_range_min": "rotationRangeMin",
    "rotation_range_max": "rotationRangeMax",
}

#: controller.kind of motors that hang on a Tinkerforge servo bricklet.
_SERVO_BRICKLET_KIND = "tinkerforge_bricklet"


def _motor_settings_from_api(motor: Dict[str, Any]) -> Dict[str, Any]:
    """The motor settings in one of pib-api's answers, with their ROS names."""
    return {
        name: motor[key] for name, key in _MOTOR_SETTING_KEYS.items()
        if motor.get(key) is not None
    }


def parse_robot_motor_config(data: Any) -> Dict[str, Dict[str, Any]]:
    """Parse pib-api's ``GET /motor`` answer into pib3's motor table.

    Robots answer in one of two layouts. Since pib-backend's change of
    September 2026 a motor names its controller::

        {"name", "invert", "rotationRangeMin", "rotationRangeMax", "channel",
         "controller": {"kind": "tinkerforge_bricklet", "address": "<UID>"}}

    and the robot clamps a position to the rotation range before it inverts
    it. Before that, a motor listed
    ``"brickletPins": [{"pin", "invert", "bricklet"}]`` (``bricklet`` is the
    UID, or null if not set yet) and the robot inverted first.

    Returns:
        ``{motor_name: {...}}`` with

        - ``"pins"``: ``[(bricklet_uid, channel, pin_invert)]``
        - ``"invert"``, ``"range"``: ``(min_centideg, max_centideg)``
        - ``"clamp_first"``: which of the two orders above applies
        - ``"direct"``: False if the motor hangs on a controller that is not
          a Tinkerforge bricklet; pib3 then moves it through ROS
        - ``"settings"``: the motor's settings under their ROS names

        Malformed entries are skipped, not fatal: this table only refines the
        defaults.
    """
    motors = data.get("motors") if isinstance(data, dict) else None
    table: Dict[str, Dict[str, Any]] = {}
    for motor in motors or []:
        if not isinstance(motor, dict) or not isinstance(motor.get("name"), str):
            continue
        pins: MotorPins = []
        controller = motor.get("controller")
        clamp_first = "controller" in motor
        direct = True
        if isinstance(controller, dict):
            direct = controller.get("kind", _SERVO_BRICKLET_KIND) == _SERVO_BRICKLET_KIND
            uid, channel = controller.get("address"), motor.get("channel")
            if direct and isinstance(uid, str) and uid and isinstance(channel, int):
                pins.append((uid, channel, False))
        for pin in motor.get("brickletPins") or []:
            if not isinstance(pin, dict):
                continue
            uid, channel = pin.get("bricklet"), pin.get("pin")
            if isinstance(uid, str) and uid and isinstance(channel, int):
                pins.append((uid, channel, bool(pin.get("invert", False))))
        try:
            lo = int(motor.get("rotationRangeMin", -9000))
            hi = int(motor.get("rotationRangeMax", 9000))
        except (TypeError, ValueError):
            lo, hi = -9000, 9000
        table[motor["name"]] = {
            "pins": pins,
            "invert": bool(motor.get("invert", False)),
            "range": (min(lo, hi), max(lo, hi)),
            "clamp_first": clamp_first,
            "direct": direct,
            "settings": _motor_settings_from_api(motor),
        }
    return table


def joint_trajectory_message(
    joint_names: Sequence[str],
    positions_centideg: Sequence[float],
    velocity_centideg: Optional[float] = None,
) -> dict:
    """Build an ``ApplyJointTrajectory`` request the pib backend understands.

    The backend's ``motor_control`` node zips ``joint_names`` with
    **one point per joint** and reads ``point.positions[0]`` of each. A single
    point carrying all positions, the standard ROS layout, moves only the
    first joint and silently drops the rest.
    """
    velocities = [float(velocity_centideg)] if velocity_centideg is not None else []
    return {
        'joint_trajectory': {
            'header': {'stamp': {'sec': 0, 'nanosec': 0}, 'frame_id': ''},
            'joint_names': list(joint_names),
            'points': [
                {
                    'positions': [float(p)],
                    'velocities': list(velocities),
                    'accelerations': [],
                    'effort': [],
                    'time_from_start': {'sec': 0, 'nanosec': 0},
                }
                for p in positions_centideg
            ],
        }
    }

def ramp_time(distance: float, velocity: float, acceleration: float,
              deceleration: float) -> float:
    """Seconds a servo bricklet needs for a move, from standstill to standstill.

    All arguments in the same angle unit; 0 means "no limit", as it does for
    the bricklet.
    """
    distance = abs(distance)
    if not distance or not velocity:
        return 0.0
    speed_up = velocity ** 2 / (2.0 * acceleration) if acceleration else 0.0
    slow_down = velocity ** 2 / (2.0 * deceleration) if deceleration else 0.0
    if distance >= speed_up + slow_down:
        ramps = sum(velocity / a for a in (acceleration, deceleration) if a)
        return ramps + (distance - speed_up - slow_down) / velocity
    # Too short to reach the full speed.
    inverse = sum(1.0 / a for a in (acceleration, deceleration) if a)
    return math.sqrt(2.0 * distance * inverse)


def _default_ai_owner() -> str:
    """``pib3-<user>@<computer>-<machine>``: who asks the robot to run AI models.

    ``<machine>`` is a short hash of the network card's address, so virtual
    machines cloned from one image (same user, same computer name) still get
    different names. It is left out when Python cannot read the address,
    because its stand-in is random per run and the name must stay stable.
    """
    try:
        user = getpass.getuser()
    except Exception:
        user = "user"
    owner = f"pib3-{user}@{socket.gethostname() or 'computer'}"
    node = uuid.getnode()
    if not node & (1 << 40):   # the multicast bit marks a random stand-in
        owner += "-" + hashlib.sha1(str(node).encode()).hexdigest()[:6]
    return owner


class RealRobotBackend(RobotBackend):
    """
    Control the real pib over the network.

    Motor commands go straight to the robot's servo bricklets, everything
    else (camera, AI, sound) through its ROS system. Both connections are
    made by :meth:`connect`; nothing has to be configured.

    ``joint_limits_robot.yaml`` says what 0 and 100 percent mean for each
    joint; ``python -m pib3.tools.calibrate_joints`` measures it.

    Examples:
        >>> from pib3 import Robot, Joint
        >>> with Robot(host="172.26.34.149") as robot:
        ...     # Motor commands go directly to Tinkerforge (default)
        ...     robot.set_joint(Joint.ELBOW_LEFT, 50.0)
        ...     angle = robot.get_joint(Joint.ELBOW_LEFT)
        ...
        ...     # Save and restore pose
        ...     saved_pose = robot.get_joints()
        ...     robot.set_joints(saved_pose)

        >>> # Use ROS for motor control instead:
        >>> with Robot(host="172.26.34.149", motor_mode="ros") as robot:
        ...     robot.set_joint(Joint.ELBOW_LEFT, 50.0)
    """

    # Use robot-specific joint limits (requires calibration for percentage mode)
    JOINT_LIMITS_FILE = "joint_limits_robot.yaml"
    MOTOR_FRAME = "robot"

    # Default timeout for waiting for joint data from ROS (seconds)
    DEFAULT_GET_JOINTS_TIMEOUT = 5.0

    # Default Tinkerforge motion configuration (units: 0.01°/s, 0.01°/s², 0.01°/s²).
    # 15000 ≈ 150°/s, which is ~2/3 of the slower MG996R/DS3225MG servos and
    # gives smooth, non-jerky motion. Full-throttle (0 = no limit) is neither
    # safe for fingers nor kind to the gearboxes.
    DEFAULT_MOTION_VELOCITY = 15000
    DEFAULT_MOTION_ACCELERATION = 15000
    DEFAULT_MOTION_DECELERATION = 15000

    # The same values in deg/s and deg/s^2, as used by set_joints(speed=...).
    # Every command applies its speed explicitly (see RobotBackend.DEFAULT_SPEED).
    DEFAULT_SPEED = DEFAULT_MOTION_VELOCITY / 100.0
    DEFAULT_ACCELERATION = DEFAULT_MOTION_ACCELERATION / 100.0

    # The real robot arms the emergency stop with the first motion command:
    # keys, Ctrl+C and the on-screen STOP button, which shows it is armed.
    ESTOP_KEYS_DEFAULT = True
    ESTOP_BUTTON_DEFAULT = True

    #: The rest pose in the robot's own database, shown under "Poses" in
    #: Cerebra. pib moves there by itself when its motors get power.
    REST_POSE_NAME = "Startup/Resting"

    # Speed (deg/s) for go_home(). The real robot powers on with un-driven
    # servos — the arms hang loose — so homing can swing every joint through
    # its full range at once, from a pose the caller has not seen. This is
    # deliberately *very* slow: 10 deg/s is 1/15th of DEFAULT_MOTION_VELOCITY,
    # so the worst case (90 deg to zero on any joint) takes ~9 s — slow enough
    # to watch, react to, and step away from. Pass an explicit speed= to
    # override when you know the starting pose.
    DEFAULT_HOME_SPEED = 10.0

    def __init__(
        self,
        host: Optional[str] = None,
        port: int = 9090,
        timeout: float = 5.0,
        motor_mode: str = "direct",
        estop_keys: Union[bool, str, Sequence[str]] = True,
        stop_button: Union[bool, str] = True,
        ai_owner: Optional[str] = None,
        low_latency: Optional[LowLatencyConfig] = None,
    ):
        """
        Initialize real robot backend.

        Args:
            host: Address of the robot: its IP address or its name. Without
                it, the environment variable ``PIB3_HOST`` counts, so that the
                same script runs with every robot.
            port: Rosbridge websocket port.
            timeout: Connection timeout in seconds.
            motor_mode: ``"direct"`` (default) sends motor commands straight
                to the servo bricklets, which takes about 5-20 ms. ``"ros"``
                sends them through ROS (about 100-200 ms); the robot moves
                with the speed set in Cerebra then, and an emergency stop
                cannot freeze a move that is already running. Camera, AI and
                sound use ROS in both modes.
            estop_keys: Emergency-stop keys, armed by the program's first
                motion command. True (default) = Space, Esc, Numpad-0 and
                Pause; a key name or list for your own; False for none.
                Ctrl+C always stops the robot.
            stop_button: Show the on-screen STOP button while the stop is
                armed. True (default): it opens with the first motion command
                and is the visible sign that the stop is armed; ``"auto"``:
                only when the keys cannot work on this computer (macOS
                without permission, Wayland, no pynput); False: never.
            ai_owner: Name this client uses when it starts AI models. A model
                runs as long as any owner holds it, so two clients with the
                same name share (and stop) each other's models. Default:
                ``pib3-<user>@<computer>-<machine>``, stable across runs, so
                that the next run's ``robot.ai.set_model`` releases a model a
                crashed script left running.
            low_latency: Details of the direct mode (ports, a motor mapping of
                your own, ...). ``motor_mode`` decides whether it is used.
        """
        if motor_mode not in ("direct", "ros"):
            raise ValueError(f'motor_mode must be "direct" or "ros", got {motor_mode!r}')
        if stop_button not in (True, False, "auto"):
            raise ValueError(f'stop_button must be True, False or "auto", got {stop_button!r}')
        super().__init__()
        self._estop_keys_setting = estop_keys
        self._estop_button_setting = stop_button
        self.host = host or default_host()
        self._host_is_default = self.host == DEFAULT_HOST and not host
        self.port = port
        self.timeout = timeout
        self.ai_owner = ai_owner or _default_ai_owner()
        self._estop_sender = uuid.uuid4().hex     # in this object's stop messages
        self._ros: Optional[RosConnection] = None
        # Joint positions received from robot via /joint_trajectory topic
        self._joint_positions: Dict[str, float] = {}
        self._joint_positions_lock = threading.Lock()
        # When a joint that moves through ROS should have arrived, as
        # time.monotonic(): the robot reports targets, not positions.
        self._ros_arrival: Dict[str, float] = {}
        self._position_service_missing = False
        # Motor settings received from robot via /motor_settings topic
        self._motor_settings: Dict[str, Dict] = {}
        self._motor_settings_lock = threading.Lock()
        # Whether the motors have power; None until the robot has said it.
        self._motors_powered: Optional[bool] = None

        # Unified audio system
        self._robot_audio_player: Optional[RobotAudioPlayer] = None
        self._robot_audio_recorder: Optional[RobotAudioRecorder] = None
        # Speech service calls the robot has not answered yet.
        self._robot_speech: Set[object] = set()

        # Tinkerforge direct motor control. A copy: pib3 changes the settings
        # at runtime, and the caller may use theirs for a second robot.
        self._low_latency_config = replace(
            low_latency or LowLatencyConfig(), enabled=(motor_mode == "direct"))
        self._tinkerforge_conn: Any = None         # tinkerforge's IPConnection
        self._tinkerforge_servos: Dict[str, "BrickletServoV2"] = {}
        self._tinkerforge_motor_map: TinkerforgeMotorMapping = {}
        self._discovered_servo_uids: List[str] = []
        # Cache enabled state to avoid redundant USB calls: {(uid, channel): bool}
        self._servo_enabled_cache: Dict[Tuple[str, int], bool] = {}
        # What this program last sent to each channel it used: (velocity,
        # acceleration, deceleration), when (time.monotonic()), and the target.
        self._motion_config_cache: Dict[Tuple[str, int], Tuple[int, int, int]] = {}
        self._motion_config_time: Dict[Tuple[str, int], float] = {}
        self._channel_target: Dict[Tuple[str, int], int] = {}
        # Callback-based position reached tracking
        # Reverse map: (bricklet_uid, channel) -> motor_name
        self._tinkerforge_reverse_map: Dict[Tuple[str, int], str] = {}
        # Events signalled by CALLBACK_POSITION_REACHED: motor_name -> Event
        self._position_reached_events: Dict[str, threading.Event] = {}
        # From the robot's own motor table (pib-api), see _apply_robot_motor_config:
        # the table itself (None: not asked yet, {}: no answer), every pin of
        # a motor with its invert flag, the motor's invert flag, its rotation
        # range in centidegrees (the backend clamps to it too) and whether
        # the robot clamps before it inverts.
        self._motor_table: Optional[Dict[str, Dict[str, Any]]] = None
        self._rest_pose: Optional[Dict[str, float]] = None    # radians, see _home_pose
        self._mirrored_joints: Optional[FrozenSet[str]] = None    # see _mirrored_arm_joints
        self._motor_pins: Dict[str, MotorPins] = {}
        self._motor_invert: Dict[str, bool] = {}
        self._motor_range_cd: Dict[str, Tuple[int, int]] = {}
        self._motor_clamp_first: Dict[str, bool] = {}
        # Ramp (acceleration, deceleration) each channel should run with;
        # configure_*() change it, the emergency stop briefly overrides it.
        self._motion_accel = self.DEFAULT_MOTION_ACCELERATION
        self._motion_decel = self.DEFAULT_MOTION_DECELERATION
        self._channel_ramp: Dict[Tuple[str, int], Tuple[int, int]] = {}

        # Subsystems (lazy-initialized)
        self._ai_subsystem: Optional["AISubsystem"] = None
        self._camera_subsystem: Optional["CameraSubsystem"] = None

    # ==================== SUBSYSTEM PROPERTIES ====================

    @property
    def ai(self) -> "AISubsystem":
        """
        AI inference subsystem for object detection, hand tracking, and pose estimation.

        Examples:
            >>> robot.ai.set_model(AIModel.HAND)
            >>> for hand in robot.ai.get_hand_landmarks():
            ...     print(f"{hand.handedness}: {hand.finger_angles.index:.0f}°")
            >>> print(f"FPS: {robot.ai.fps:.1f}")
        """
        if self._ai_subsystem is None:
            from .camera import AISubsystem
            self._ai_subsystem = AISubsystem(self)
        return self._ai_subsystem

    @property
    def camera(self) -> "CameraSubsystem":
        """
        RGB camera subsystem for raw frame access.

        Examples:
            >>> frame = robot.camera.get_frame()
            >>> if frame:
            ...     img = frame.to_numpy()  # Requires OpenCV
        """
        if self._camera_subsystem is None:
            from .camera import CameraSubsystem
            self._camera_subsystem = CameraSubsystem(self)
        return self._camera_subsystem

    @property
    def ros(self) -> RosConnection:
        """
        The rosbridge connection, for topics and services pib3 has no method for.

        Examples:
            >>> robot.ros.call("/get_joint_position", {"joint_name": "elbow_left"})
            >>> sub = robot.ros.subscribe("/doa_angle", "std_msgs/msg/Int32", print)
            >>> sub.unsubscribe()

        Raises:
            ConnectionError: if the robot is not connected.
        """
        return self._require_ros()

    def _require_ros(self) -> RosConnection:
        """The rosbridge connection, or a ConnectionError that says what to do."""
        if self._ros is None:
            raise ConnectionError(
                "Not connected to robot. Use 'with Robot(host=...) as robot:' "
                "or call robot.connect() first."
            )
        if not self._ros.is_connected:
            raise ConnectionError(
                f"The connection to the robot ({self.host}) is interrupted. pib3 "
                f"reconnects by itself as soon as the robot answers again."
            )
        return self._ros

    def _ensure_connected(self, action: str) -> None:
        """Raise if the program never connected.

        A lost connection comes back by itself: commands return False until
        then, and the log says so once.
        """
        if self._ros is None:
            self._require_ros()

    @property
    def _client(self) -> Any:
        """The ``roslibpy.Ros`` object, for code written before :attr:`ros`."""
        return self._ros.client if self._ros is not None else None

    @classmethod
    def from_config(cls, config: RobotConfig) -> "RealRobotBackend":
        """Create backend from RobotConfig. The config itself is not changed."""
        return cls(
            host=config.host,
            port=config.port,
            timeout=config.timeout,
            motor_mode="direct" if config.low_latency.enabled else "ros",
            estop_keys=config.estop_keys,
            stop_button=config.stop_button,
            ai_owner=config.ai_owner,
            low_latency=config.low_latency,
        )

    def _to_backend_format(self, radians: np.ndarray) -> np.ndarray:
        """Convert radians to centidegrees."""
        return np.round(np.degrees(radians) * 100).astype(int)

    def _from_backend_format(self, centidegrees: np.ndarray) -> np.ndarray:
        """Convert centidegrees to radians."""
        return np.radians(np.asarray(centidegrees) / 100.0)

    def _radians_to_centidegrees(self, radians: float) -> int:
        """Convert single value from radians to centidegrees."""
        return round(math.degrees(radians) * 100)

    def _centidegrees_to_radians(self, centidegrees: float) -> float:
        """Convert single value from centidegrees to radians."""
        return math.radians(centidegrees / 100.0)

    def connect(self) -> None:
        """Connect to the robot: rosbridge, and in direct mode the servo bricklets.

        Does nothing if the robot is connected already.

        Raises:
            ConnectionError: if the robot cannot be reached, saying why.
        """
        if self._ros is not None:
            if self.is_connected:
                return
            self.disconnect()                    # clear what a lost connection left

        ros = RosConnection(self.host, self.port)
        try:
            ros.open(self.timeout)
        except ConnectionError as exc:
            if not self._host_is_default:
                raise
            raise ConnectionError(
                f"{exc} This is only pib3's default address: name your robot "
                f"with Robot(host=...), or set the environment variable PIB3_HOST."
            ) from exc
        self._ros = ros
        try:
            # queue_size=None: these handlers are quick, so they may run on
            # the network thread.
            # Robot publishes current positions when motors move
            ros.subscribe('/joint_trajectory', 'trajectory_msgs/msg/JointTrajectory',
                          self._on_joint_trajectory, queue_size=None)
            ros.subscribe('/motor_settings', 'datatypes/msg/MotorSettings',
                          self._on_motor_settings, queue_size=None)
            # Once per second, if the robot can switch the motor current.
            ros.subscribe('/solid_state_relay_state', 'datatypes/msg/SolidStateRelayState',
                          self._on_motor_power, queue_size=None)
            # Robot-wide emergency stop: every pib3 program on this robot, and
            # the teacher's tool (pib3-estop), publishes and listens here.
            ros.subscribe(ESTOP_TOPIC, ESTOP_TOPIC_TYPE,
                          self._on_remote_estop, queue_size=None)
            ros.advertise(ESTOP_TOPIC, ESTOP_TOPIC_TYPE)
            if self._low_latency_config.enabled:
                self._connect_tinkerforge()
        except BaseException:
            self.disconnect()
            raise
        self._activate_safety()

    def _on_remote_estop(self, message: dict) -> None:
        """Latch when another program on this robot, or the teacher, stopped it.

        A program that never moved the robot latches but does not freeze:
        the sender has frozen the servos already.
        """
        source = parse_estop_message(message)
        if source is None or self._stopped:
            return
        # The robot sends back what this program published itself. That may
        # arrive after a quick resume(), and must not stop it again.
        if estop_sender(message) == self._estop_sender:
            return
        # Runs on the network thread; the freeze talks to hardware.
        threading.Thread(
            target=self._trigger_stop,
            kwargs={"reason": f"stop from {source}", "broadcast": False,
                    "freeze": self._estop_armed},
            name="pib3-estop-remote", daemon=True,
        ).start()

    def _broadcast_stop(self, reason: str) -> None:
        """Latch the stop in every other pib3 program connected to this robot.

        Two groups drive the two arms of one pib at the same time. A freeze
        alone would be undone by the other group's next command.
        """
        ros = self._ros
        if ros is None or not ros.is_connected:
            return
        ros.publish(ESTOP_TOPIC, ESTOP_TOPIC_TYPE,
                    estop_message(f"{socket.gethostname()}: {reason}", self._estop_sender))

    def _stop_button_title(self) -> str:
        return self.host

    def _on_motor_settings(self, message: dict) -> None:
        """Callback for motor settings updates from /motor_settings topic."""
        motor_name = message.get('motor_name')
        if motor_name:
            with self._motor_settings_lock:
                self._motor_settings[motor_name] = message

    def _on_motor_power(self, message: dict) -> None:
        """Callback for the state of the motor current's switch (1 Hz)."""
        self._motors_powered = bool(message.get('turned_on'))
        if self._estop_armed:                    # the program has moved the robot
            self._check_motor_power()

    def _check_motor_power(self) -> None:
        if self._motors_powered is False:
            hint("motor-current",
                 "The motors have no power, so no joint moves. Switch on \"Motor "
                 "current\" in Cerebra (bar at the right). Keep clear: pib moves "
                 "into its start pose then.")

    @property
    def motors_powered(self) -> Optional[bool]:
        """Whether the motors have power: the switch "Motor current" in Cerebra.

        The robot reports it once per second. None if it has not done so yet,
        or if this robot has no such switch.

        Examples:
            >>> if robot.motors_powered is False:
            ...     print("Please switch on the motor current in Cerebra.")
        """
        return self._motors_powered

    def diagnose(self) -> str:
        """Print a snapshot of everything that usually goes wrong, and return it.

        For the moment when something "just doesn't work": the network, the
        motors and their power, the emergency stop, the camera, the AI models
        and the microphone. It takes a few seconds, moves nothing and never
        raises.

        Examples:
            >>> with pib3.Robot(host="172.26.34.149") as robot:
            ...     robot.diagnose()
        """
        report = Report(f"pib3 diagnose — robot at {self.host}")
        row, ros = report.row, self._ros
        if ros is None or not ros.is_connected:
            row("connected", False, "robot.connect(), or: with pib3.Robot(host=...) as robot:"
                if ros is None else "the connection was lost; pib3 tries to get it back")
            return report.show()
        row("connected", True)

        def ask(service: str, timeout: float = 3.0) -> dict:
            try:
                return ros.call(service, timeout=timeout)
            except (ServiceError, ConnectionError):
                return {}

        try:
            started = time.monotonic()
            check_port(self.host, self.port, 2.0, "rosbridge")
            delay = 1000 * (time.monotonic() - started)
            row("network delay", f"{delay:.0f} ms",
                "slow: go closer to the access point or use a cable" if delay > 50 else "")
        except ConnectionError as exc:
            row("network delay", exc)

        direct = self.low_latency_available
        row("motor commands", "direct, to the servo bricklets" if direct else "through ROS",
            "the bricklets were not reached; the log of connect() says why"
            if self._low_latency_config.enabled and not direct else "")
        deadline = time.monotonic() + 1.5        # reported once per second
        while self._motors_powered is None and time.monotonic() < deadline:
            time.sleep(0.05)
        row("motor current", {True: "on", False: "OFF", None: "unknown"}[self._motors_powered],
            "switch on \"Motor current\" in Cerebra" if self._motors_powered is False else
            "" if self._motors_powered else "this robot does not report it; look in Cerebra")
        row("emergency stop", f"ACTIVE ({self.stop_reason})" if self.stopped else "not active",
            "make the robot safe, then robot.resume()" if self.stopped else "")
        turned = self._mirrored_arm_joints()
        row("directions of the arms", "unknown: the robot does not tell its rest pose" if not self._stored_rest_pose()
            else f"converted for {', '.join(sorted(turned))}" if turned else "as in pib3's arm model")

        image = ask('/get_camera_image').get('image_base64')
        row("camera", f"sends images ({len(image) * 3 // 4 // 1024} kB each)" if image
            else "NO IMAGE", "" if image else
            "is its USB cable plugged in? Then restart the robot")
        models = self._models_of(ask('/list_models'))
        running = [name for name, model in models.items() if model.get('active')]
        row("AI models running", ", ".join(running) or "none",
            "" if running else "robot.ai.set_model(AIModel.YOLO26S) starts one")
        if self._ai_subsystem is not None and self._ai_subsystem.model:
            row("this program's model",
                f"{self._ai_subsystem.model}, {self._ai_subsystem.fps:.1f} results/s")
        rate = ask('/get_mic_configuration').get('sample_rate')
        row("microphone", f"{rate} Hz" if rate else "not available")
        return report.show()

    def _on_joint_trajectory(self, message: dict) -> None:
        """Callback for position updates from /joint_trajectory topic.

        The robot publishes the new target of every motor it moves, as
        trajectory_msgs/msg/JointTrajectory with one joint. Several joints
        have one point each, as in :func:`joint_trajectory_message`, or share
        one point, as usual in ROS.
        """
        joint_names = message.get('joint_names', [])
        points = message.get('points', [])

        if joint_names and points:
            try:
                positions = points[0].get('positions', [])
                if len(positions) == 1:
                    positions = [point['positions'][0] for point in points]
                with self._joint_positions_lock:
                    for i, name in enumerate(joint_names):
                        if i < len(positions):
                            # Convert centidegrees to radians
                            centidegrees = float(positions[i])
                            self._joint_positions[name] = self._centidegrees_to_radians(centidegrees)
            except (ValueError, IndexError, KeyError, TypeError):
                pass

    # ==================== LOW-LATENCY TINKERFORGE METHODS ====================

    def _connect_tinkerforge(self) -> None:
        """Connect to the servo bricklets and find out which motor hangs where.

        If that fails, the motors stay reachable through ROS: the reason is
        logged and :attr:`low_latency_available` is False.
        """
        try:
            from tinkerforge.ip_connection import IPConnection
        except ImportError:
            logger.warning(
                "tinkerforge package not installed. Falling back to ROS for motor control. "
                "Install with: pip install tinkerforge"
            )
            return

        config = self._low_latency_config
        host = config.tinkerforge_host or self.host
        try:
            check_port(host, config.tinkerforge_port, self.timeout, "the servo bricklets")
            connection = IPConnection()
            connection.connect(host, config.tinkerforge_port)
            connection.set_timeout(config.command_timeout)
            self._tinkerforge_conn = connection
            logger.info("Connected to Tinkerforge daemon at %s:%s", host, config.tinkerforge_port)

            table = self._robot_motor_table() if config.use_robot_motor_config else {}
            if table:
                self._apply_robot_motor_config(table, use_pins=not config.motor_mapping)
            if config.motor_mapping:
                # Use explicitly provided mapping
                self._tinkerforge_motor_map = {
                    getattr(name, "value", name): (uid, channel)
                    for name, (uid, channel) in config.motor_mapping.items()
                }
                self._motor_pins = {}
                self._init_servo_bricklets()
            elif self._motor_pins:
                # Exact mapping from the robot's own database.
                self._init_servo_bricklets()
            else:
                # Auto-discover servo bricklets and build mapping
                self._auto_discover_servos()
        except Exception as exc:
            self._disconnect_tinkerforge()
            logger.warning(
                "No direct access to the servos: %s\n"
                "Falling back to ROS for motor control. The joints then move at the "
                "speed set in Cerebra, and an emergency stop cannot freeze a move "
                "that is already running.", exc,
            )

    def _api_get(self, path: str, timeout: float = 1.5) -> Any:
        """Read one of pib-api's JSON answers. Raises if the robot has none."""
        url = f"http://{self.host}:{self._low_latency_config.api_port}/{path}"
        with urllib.request.urlopen(url, timeout=timeout) as response:
            return json.loads(response.read().decode("utf-8"))

    def _fetch_robot_motor_config(self, timeout: float = 1.5) -> Optional[Dict[str, Dict[str, Any]]]:
        """Read the robot's motor table from pib-api, or None if unreachable."""
        try:
            data = self._api_get("motor", timeout)
        except Exception as exc:
            logger.info(
                "pib-api not reachable at %s:%s (%s); using bricklet auto-discovery "
                "and no per-motor invert/range settings.",
                self.host, self._low_latency_config.api_port, exc,
            )
            return None
        table = parse_robot_motor_config(data)
        return table or None

    def _robot_motor_table(self) -> Dict[str, Dict[str, Any]]:
        """The robot's motor table, read once per connection; {} without pib-api."""
        if self._motor_table is None:
            self._motor_table = self._fetch_robot_motor_config() or {}
        return self._motor_table

    def _stored_rest_pose(self) -> Dict[str, float]:
        """The rest pose of this robot (radians), read once per connection; {} if it has none."""
        if self._rest_pose is None and self.is_connected:
            self._rest_pose = self._fetch_rest_pose()
        return self._rest_pose or {}

    def _home_pose(self) -> Dict[str, float]:
        """The rest pose of this robot, as its owner set it in Cerebra."""
        pose = self._stored_rest_pose()
        if not pose and self.is_connected:
            hint("rest-pose",
                 "This robot does not tell its rest pose, so go_home() moves every joint "
                 "to 0 degrees. pib may stretch both arms out sideways then: keep clear. "
                 "Is the robot up to date, and port "
                 f"{self._low_latency_config.api_port} (pib-api) reachable?")
        return dict(pose) or super()._home_pose()

    def _mirrored_arm_joints(self) -> FrozenSet[str]:
        """Shoulder joints that this robot counts the other way than the arm model.

        Robots differ in that. The rest pose, in which the arms hang, shows it.
        """
        if self._mirrored_joints is None and self.is_connected:
            pose = self._stored_rest_pose()
            self._mirrored_joints = joints_mirrored_in(pose)
            if not pose:
                hint("arm-directions",
                     "This robot does not tell its rest pose, so pib3 cannot check which way "
                     "its shoulders turn. Watch the first movement of an arm: if it goes the "
                     "wrong way, press the emergency stop.")
            elif self._mirrored_joints:
                logger.info("This robot counts %s the other way round than pib3's arm model; "
                            "pib3 converts that.", " and ".join(sorted(self._mirrored_joints)))
        return self._mirrored_joints or frozenset()

    def _fetch_rest_pose(self) -> Dict[str, float]:
        """Read the rest pose (radians) from pib-api, or {} if there is none."""
        try:
            poses = {pose["name"]: pose["poseId"] for pose in self._api_get("pose")["poses"]}
            pose_id = urllib.parse.quote(str(poses[self.REST_POSE_NAME]), safe="")
            positions = self._api_get(f"pose/{pose_id}/motor-positions")["motorPositions"]
            pose = {
                p["motorName"]: math.radians(float(p["position"]) / 100.0)
                for p in positions if p["motorName"] in self.MOTOR_NAMES
            }
        except Exception as exc:
            logger.debug("No rest pose from pib-api: %s", exc)
            return {}
        return pose

    def _apply_robot_motor_config(self, table: Dict[str, Dict[str, Any]],
                                  use_pins: bool = True) -> None:
        """Adopt invert flags, rotation ranges and (if complete) the pin map.

        The pin map is used only when every motor that hangs on a bricklet
        names its UID; a half-filled database is worse than auto-discovery.
        """
        self._motor_invert = {n: m["invert"] for n, m in table.items()}
        self._motor_range_cd = {n: m["range"] for n, m in table.items()}
        self._motor_clamp_first = {n: m.get("clamp_first", False) for n, m in table.items()}
        inverted = sorted(n for n, inv in self._motor_invert.items() if inv)
        if inverted:
            logger.info("Robot motor table: inverted motors %s", ", ".join(inverted))
        if not use_pins:
            return
        names = self._bricklet_motors(table)
        missing = [n for n in names if not table.get(n, {}).get("pins")]
        if missing or not names:
            logger.info(
                "Robot motor table has no bricklet UID for %d motors (%s...); "
                "using auto-discovery for the pin map.", len(missing), (missing or ["-"])[0],
            )
            return
        self._motor_pins = {name: list(table[name]["pins"]) for name in names}
        self._tinkerforge_motor_map = {
            name: (pins[0][0], pins[0][1]) for name, pins in self._motor_pins.items()
        }
        self._discovered_servo_uids = sorted({uid for pins in self._motor_pins.values()
                                              for uid, _, _ in pins})
        logger.info("Motor map taken from the robot's own database (pib-api).")

    def _bricklet_motors(self, table: Dict[str, Dict[str, Any]]) -> List[str]:
        """pib's motors without those the robot drives by another controller."""
        others = [n for n in self.MOTOR_NAMES if not table.get(n, {}).get("direct", True)]
        if others:
            logger.info("Not on a servo bricklet, moved through ROS: %s", ", ".join(others))
        return [n for n in self.MOTOR_NAMES if n not in others]

    def _pins(self, motor_name: str) -> MotorPins:
        """All (uid, channel, pin_invert) a motor drives; empty if unmapped."""
        pins = self._motor_pins.get(motor_name)
        if pins:
            return pins
        mapped = self._tinkerforge_motor_map.get(motor_name)
        return [(mapped[0], mapped[1], False)] if mapped else []

    def _enumerate_servos(self, timeout: float, expected: Optional[int] = None
                          ) -> List[Tuple[str, str]]:
        """``(uid, position)`` of every servo bricklet that answers in time.

        Returns early once ``expected`` bricklets have answered.
        """
        connection = self._tinkerforge_conn
        found: Dict[str, str] = {}
        complete = threading.Event()

        def on_enumerate(uid, connected_uid, position, hardware_version,
                         firmware_version, device_identifier, enumeration_type):
            if device_identifier != 2157 or uid in found:    # 2157: Servo Bricklet 2.0
                return
            found[uid] = position
            logger.info("Discovered Servo Bricklet V2: UID=%s, position=%s", uid, position)
            if expected is not None and len(found) >= expected:
                complete.set()

        connection.register_callback(connection.CALLBACK_ENUMERATE, on_enumerate)
        connection.enumerate()
        complete.wait(timeout)
        return list(found.items())

    def _auto_discover_servos(self) -> None:
        """Auto-discover servo bricklets and build the full motor mapping.

        Enumerates Tinkerforge Servo Bricklet V2 devices, sorts them by
        physical stack position, and assigns them to bricklet roles.

        Empirically verified position order (lowest to highest):
        - position[0] -> servo2 (shoulders + head)
        - position[1] -> servo3 (left arm + hand)
        - position[2] -> servo1 (right arm + hand)
        """
        if self._tinkerforge_conn is None:
            return

        discovered = self._enumerate_servos(timeout=1.0, expected=3)
        if len(discovered) != 3:
            self._discovered_servo_uids = [uid for uid, _ in discovered]
            logger.warning(
                "Expected 3 Servo Bricklets, found %d. Falling back to ROS for motor "
                "control; an emergency stop cannot freeze a running move then. "
                "Set LowLatencyConfig.motor_mapping for another wiring.", len(discovered),
            )
            return

        discovered.sort(key=lambda found: found[1])
        roles = {2: discovered[0][0], 3: discovered[1][0], 1: discovered[2][0]}
        if set(roles.values()) == set(KNOWN_SERVO_UIDS.values()) and roles != KNOWN_SERVO_UIDS:
            logger.warning(
                "The servo bricklets' positions (%s) contradict the known wiring of "
                "this robot (%s); using the known wiring.", roles, KNOWN_SERVO_UIDS,
            )
            roles = dict(KNOWN_SERVO_UIDS)

        self._discovered_servo_uids = [roles[1], roles[2], roles[3]]
        logger.info(
            "Auto-mapped servo bricklets: right arm=%s, shoulders/head=%s, left arm=%s",
            roles[1], roles[2], roles[3],
        )
        on_bricklets = set(self._bricklet_motors(self._motor_table or {}))
        self._tinkerforge_motor_map = {
            name: pin for name, pin in build_motor_mapping(roles[1], roles[2], roles[3]).items()
            if name in on_bricklets
        }
        self._init_servo_bricklets()

    def discover_servo_bricklets(self, timeout: float = 1.0) -> List[str]:
        """
        Ask the robot which servo bricklets are connected.

        Only needed for a robot with a wiring of its own whose motor table
        pib3 cannot read; see :func:`build_motor_mapping`.

        Args:
            timeout: How long to wait for answers (seconds).

        Returns:
            The UIDs of all Servo Bricklets 2.0, in the order of their place
            in the stack.

        Examples:
            >>> robot.discover_servo_bricklets()
            ['2cPP', '2cPm', '2cPQ']
        """
        if self._tinkerforge_conn is None:
            self._connect_tinkerforge()       # with motor_mode="ros", motors keep moving through ROS

        if self._tinkerforge_conn is None:
            logger.warning("Cannot discover bricklets: Tinkerforge not connected")
            return []
        found = sorted(self._enumerate_servos(timeout), key=lambda servo: servo[1])
        return [uid for uid, _position in found]

    @property
    def discovered_servo_uids(self) -> List[str]:
        """The servo bricklets found when connecting."""
        return list(self._discovered_servo_uids)

    def _init_servo_bricklets(self) -> None:
        """Initialize servo bricklet objects from the motor mapping.

        This changes nothing on the bricklets that a motion depends on:
        another program may be moving the robot right now. Speed and ramp of
        a channel are set with its first command.
        """
        if self._tinkerforge_conn is None:
            return

        try:
            from tinkerforge.bricklet_servo_v2 import BrickletServoV2
        except ImportError:
            return

        # Get unique bricklet UIDs from the mapping
        unique_uids = set()
        for motor_name in self._tinkerforge_motor_map:
            for uid, _channel, _inv in self._pins(motor_name):
                unique_uids.add(uid)

        # Create servo bricklet objects
        for uid in unique_uids:
            try:
                servo = BrickletServoV2(uid, self._tinkerforge_conn)
                self._tinkerforge_servos[uid] = servo
                logger.debug(f"Initialized Servo Bricklet V2: {uid}")
            except Exception as e:
                logger.error(f"Failed to initialize Servo Bricklet {uid}: {e}")

        # Build reverse map and register position-reached callbacks
        self._tinkerforge_reverse_map.clear()
        self._position_reached_events.clear()
        for motor_name in self._tinkerforge_motor_map:
            for uid, channel, _inv in self._pins(motor_name):
                self._tinkerforge_reverse_map[(uid, channel)] = motor_name
            self._position_reached_events[motor_name] = threading.Event()

        for uid, servo in self._tinkerforge_servos.items():
            self._register_position_reached_callback(uid, servo)

        self._servo_enabled_cache.clear()
        self._motion_config_cache.clear()
        self._motion_config_time.clear()
        self._channel_target.clear()

    def _register_position_reached_callback(self, uid: str, servo) -> None:
        """Register CALLBACK_POSITION_REACHED on a servo bricklet.

        Uses the Tinkerforge callback mechanism instead of polling to detect
        when a servo channel has reached its target position.

        Args:
            uid: Bricklet UID (used to resolve motor name via reverse map).
            servo: BrickletServoV2 instance.
        """
        from tinkerforge.bricklet_servo_v2 import BrickletServoV2

        def on_position_reached(servo_channel, position):
            motor_name = self._tinkerforge_reverse_map.get((uid, servo_channel))
            if motor_name is not None:
                event = self._position_reached_events.get(motor_name)
                if event is not None:
                    event.set()
                    logger.debug(
                        f"Position reached callback: {motor_name} "
                        f"at {position} centideg (channel={servo_channel})"
                    )

        servo.register_callback(
            BrickletServoV2.CALLBACK_POSITION_REACHED,
            on_position_reached,
        )

        # Enable the callback for each channel mapped to this bricklet
        for (mapped_uid, channel), motor_name in self._tinkerforge_reverse_map.items():
            if mapped_uid == uid:
                try:
                    servo.set_position_reached_callback_configuration(channel, True)
                    logger.debug(
                        f"Enabled position-reached callback for {motor_name} "
                        f"(bricklet={uid}, channel={channel})"
                    )
                except Exception as e:
                    logger.error(
                        f"Failed to enable position-reached callback for "
                        f"{motor_name}: {e}"
                    )

    def _disconnect_tinkerforge(self) -> None:
        """Disconnect from Tinkerforge brick daemon."""
        connection, self._tinkerforge_conn = self._tinkerforge_conn, None
        if connection is not None:
            try:
                connection.disconnect()
            except Exception:
                pass
        self._tinkerforge_servos.clear()
        self._tinkerforge_motor_map.clear()
        self._servo_enabled_cache.clear()
        self._motion_config_cache.clear()
        self._motion_config_time.clear()
        self._channel_target.clear()
        self._tinkerforge_reverse_map.clear()
        self._position_reached_events.clear()
        self._motor_pins.clear()
        self._channel_ramp.clear()

    def _restore_motion_config(self, patience: float = 0.3) -> None:
        """Give the servos this program used their speed from Cerebra back.

        The robot's own programs do not name a speed with every move. After a
        ``go_home()`` at 10 deg/s they would all stay that slow until the
        robot restarts. Joints that still move, or that another program has
        moved since, keep what they have: nothing may speed up now.

        Args:
            patience: How long to wait for joints on their last degree (s).
        """
        table = self._motor_table or {}
        used: Dict[str, Dict[int, Tuple[int, int, int]]] = {}
        for name in self._tinkerforge_motor_map:
            settings = table.get(name, {}).get("settings") or {}
            wanted = tuple(settings.get(k) for k in ("velocity", "acceleration", "deceleration"))
            if None in wanted:
                continue
            for uid, channel, _inv in self._pins(name):
                if (uid, channel) in self._motion_config_cache and uid in self._tinkerforge_servos:
                    used.setdefault(uid, {})[channel] = wanted

        deadline = time.monotonic() + patience
        while used:
            for uid, channels in list(used.items()):
                servo = self._tinkerforge_servos[uid]
                try:
                    status = servo.get_status()
                    for channel, wanted in list(channels.items()):
                        target = self._channel_target.get((uid, channel))
                        if (status.current_velocity[channel] == 0
                                and target in (None, status.current_position[channel])):
                            servo.set_motion_configuration(channel, *wanted)
                            del channels[channel]
                except Exception as exc:
                    logger.debug("The speed of servo bricklet %s was not restored: %s", uid, exc)
                    channels.clear()
                if not channels:
                    del used[uid]
            if not used or time.monotonic() >= deadline:
                return
            time.sleep(0.02)

    @property
    def low_latency_available(self) -> bool:
        """Whether motor commands go to the servo bricklets directly.

        False in ROS mode, and in direct mode if the bricklets were not
        reached when connecting; commands go through ROS then.
        """
        return (
            self._low_latency_config.enabled
            and self._tinkerforge_conn is not None
            and bool(self._tinkerforge_motor_map)
            and bool(self._tinkerforge_servos)
        )

    @property
    def low_latency_enabled(self) -> bool:
        """Whether direct motor control is wanted; can be changed at any time.

        :attr:`low_latency_available` says whether it works.

        Raises:
            RuntimeError: on ``= True`` if direct control cannot be enabled;
                it stays off then.
        """
        return self._low_latency_config.enabled

    @low_latency_enabled.setter
    def low_latency_enabled(self, value: bool) -> None:
        """Enable or disable low-latency mode at runtime.

        Enabling connects to the servo bricklets if that has not happened or
        has failed before, and needs a connected robot.

        Raises:
            RuntimeError: if direct control cannot be enabled, so that nobody
                ends up with an "enabled" flag pointing at nothing.
        """
        if not value:
            self._low_latency_config.enabled = False
            return
        if not self.is_connected:
            raise RuntimeError(
                "Cannot enable low-latency mode: not connected to robot. "
                "Call connect() (or use the Robot() context manager) first."
            )
        self._low_latency_config.enabled = True
        if not self.low_latency_available:
            if self._tinkerforge_conn is None:
                self._connect_tinkerforge()
            if not self.low_latency_available:
                self._low_latency_config.enabled = False
                raise RuntimeError(
                    "Failed to enable low-latency mode: Tinkerforge daemon "
                    "reachable? servo bricklets discovered? The log says why."
                )

    @property
    def low_latency_sync_to_ros(self) -> bool:
        """Whether :meth:`get_joint` knows about positions set directly when it
        asks ROS afterwards. Nothing is published: ROS would move the motor a
        second time."""
        return self._low_latency_config.sync_to_ros

    @low_latency_sync_to_ros.setter
    def low_latency_sync_to_ros(self, value: bool) -> None:
        """Set whether to update local position cache after direct control.

        When True, the local position cache is updated after low-latency motor
        commands, ensuring get_joint() returns correct values. This does NOT
        publish to ROS topics (that would cause double motor commands).
        """
        self._low_latency_config.sync_to_ros = value

    def configure_motor_mapping(
        self,
        mapping: TinkerforgeMotorMapping,
        reinitialize: bool = True,
    ) -> None:
        """
        Say which servo hangs on which pin of which bricklet.

        pib3 reads this from the robot when it connects. Use this method for
        a robot whose wiring differs from what its motor table says.

        Args:
            mapping: Motor name -> ``(bricklet_uid, channel)``. Motors you do
                not name keep their pin.
            reinitialize: Use the new mapping at once (default).

        Examples:
            >>> robot.configure_motor_mapping({
            ...     "elbow_left": ("2cPQ", 8),
            ...     "wrist_left": ("2cPQ", 6),
            ... })
        """
        for motor, (uid, channel) in mapping.items():
            name = getattr(motor, "value", motor)
            self._tinkerforge_motor_map[name] = (uid, channel)
            # An explicit mapping replaces what the robot's database said.
            self._motor_pins.pop(name, None)

        if reinitialize and self._tinkerforge_conn is not None:
            self._init_servo_bricklets()

    def configure_servo_channel(
        self,
        motor_name: str,
        pulse_width_min: int = 700,
        pulse_width_max: int = 2500,
        velocity: int = 9000,
        acceleration: int = 9000,
        deceleration: int = 9000,
        period: int = 19500,
        degree_min: int = -9000,
        degree_max: int = 9000,
    ) -> bool:
        """
        Configure Tinkerforge servo channel settings for a motor.

        This configures the PWM pulse width range and motion parameters
        for a specific motor (all of its pins).

        Warning:
            Pulse widths, period and angle range stay changed for every
            program and for Cerebra until the robot restarts (speed and ramp
            get their old values back when this program disconnects). A pulse
            width the servo is not made for can drive it against its stop.
            pib uses 700-2500 µs for arm motors and 750-2500 µs for fingers.

        Args:
            motor_name: Name of the motor to configure.
            pulse_width_min: Minimum PWM pulse width in microseconds (default: 700).
            pulse_width_max: Maximum PWM pulse width in microseconds (default: 2500).
            velocity: Maximum velocity in 0.01°/s (default: 9000 = 90°/s).
            acceleration: Acceleration in 0.01°/s² (default: 9000).
            deceleration: Deceleration in 0.01°/s² (default: 9000).
            period: PWM period in microseconds (default: 19500 = 19.5ms).
            degree_min: Min abstract angle in 0.01° (default: -9000 = -90°).
            degree_max: Max abstract angle in 0.01° (default: 9000 = 90°).

        Returns:
            True if configuration was successful.

        Examples:
            >>> robot.configure_servo_channel("elbow_left",
            ...     pulse_width_min=700,
            ...     pulse_width_max=2500,
            ...     velocity=9000,
            ...     acceleration=9000,
            ...     deceleration=9000
            ... )
        """
        # Any name of the Tinkerforge mapping is fine here, including custom
        # ones added with configure_motor_mapping().
        motor_name = getattr(motor_name, "value", motor_name)
        pins = self._pins(motor_name)
        if not pins:
            logger.warning(f"Motor {motor_name} not in Tinkerforge mapping")
            return False

        ok = True
        for uid, channel, _inv in pins:
            servo = self._tinkerforge_servos.get(uid)
            if servo is None:
                logger.warning(f"Servo bricklet {uid} not initialized")
                ok = False
                continue
            try:
                servo.set_period(channel, period)
                servo.set_degree(channel, degree_min, degree_max)
                servo.set_pulse_width(channel, pulse_width_min, pulse_width_max)
                self._send_motion_config(servo, uid, channel,
                                         (int(velocity), int(acceleration), int(deceleration)))
                self._channel_ramp[(uid, channel)] = (int(acceleration), int(deceleration))
                logger.debug(
                    f"Configured servo {motor_name}: pulse_width=[{pulse_width_min}, {pulse_width_max}], "
                    f"motion=[{velocity}, {acceleration}, {deceleration}], "
                    f"period={period}, degrees=[{degree_min}, {degree_max}]"
                )
            except Exception as e:
                logger.error(f"Failed to configure servo {motor_name}: {e}")
                ok = False
        return ok

    def configure_all_servo_channels(
        self,
        velocity: Optional[int] = None,
        acceleration: Optional[int] = None,
        deceleration: Optional[int] = None,
    ) -> bool:
        """
        Configure motion parameters for all mapped servo channels.

        Sets velocity, acceleration, and deceleration for all motors.
        Does NOT change degree ranges, pulse widths, or period — those are
        left at whatever the robot's firmware has configured.

        Note:
            Every motion command sets its own velocity (``speed`` or
            ``robot.default_speed``), so ``velocity`` here only lasts until
            the next command. Acceleration and deceleration stay.

        Args:
            velocity: Maximum velocity in 0.01°/s.
                None (default) → ``DEFAULT_MOTION_VELOCITY`` (15000 ≈ 150°/s).
            acceleration: Acceleration in 0.01°/s².
                None → ``DEFAULT_MOTION_ACCELERATION`` (15000).
                Pass 0 to disable ramping.
            deceleration: Deceleration in 0.01°/s².
                None → ``DEFAULT_MOTION_DECELERATION`` (15000).
                Pass 0 to disable ramping.

        Returns:
            True if all channels were configured successfully.
        """
        if velocity is None:
            velocity = self.DEFAULT_MOTION_VELOCITY
        if acceleration is None:
            acceleration = self.DEFAULT_MOTION_ACCELERATION
        if deceleration is None:
            deceleration = self.DEFAULT_MOTION_DECELERATION
        self._motion_accel = int(acceleration)
        self._motion_decel = int(deceleration)

        all_success = True
        for motor_name in self._tinkerforge_motor_map:
            for uid, channel, _inv in self._pins(motor_name):
                servo = self._tinkerforge_servos.get(uid)
                if servo is None:
                    logger.warning(f"Servo bricklet {uid} not initialized")
                    all_success = False
                    continue
                try:
                    self._send_motion_config(servo, uid, channel,
                                             (int(velocity), int(acceleration), int(deceleration)))
                    self._channel_ramp[(uid, channel)] = (int(acceleration), int(deceleration))
                    logger.debug(
                        f"Configured motion for {motor_name}: "
                        f"velocity={velocity}, accel={acceleration}, decel={deceleration}"
                    )
                except Exception as e:
                    logger.error(f"Failed to configure motion for {motor_name}: {e}")
                    all_success = False
        return all_success

    def _logical_to_raw(self, motor_name: str, position_centidegrees: int) -> int:
        """Apply the motor's invert flag and rotation range, like the robot does.

        The robot's ``Motor.set_position`` clamps to the rotation range and
        then inverts; before September 2026 it inverted first (see
        :func:`parse_robot_motor_config`). Pin-level invert is applied per pin.
        """
        position = int(position_centidegrees)
        invert = bool(self._motor_invert.get(motor_name))
        clamp_first = self._motor_clamp_first.get(motor_name, False)
        if invert and not clamp_first:
            position = -position
        bounds = self._motor_range_cd.get(motor_name)
        if bounds is not None:
            lo, hi = bounds
            if position < lo or position > hi:
                hint(
                    f"robot-range-{motor_name}",
                    f"{motor_name}: the robot's own motor settings (Cerebra) "
                    f"limit it to {lo / 100:g} .. {hi / 100:g} deg, so "
                    f"{position / 100:g} deg was clamped. The ROS path does the same.",
                )
                position = min(max(position, lo), hi)
        return -position if invert and clamp_first else position

    #: After this many seconds pib3 no longer relies on the speed it set for
    #: a servo: another program may have changed it since.
    MOTION_CONFIG_LIFETIME = 1.0

    def _ensure_motion_config(self, servo, uid: str, channel: int,
                              velocity: Optional[int]) -> None:
        """Bring the channel's (velocity, acceleration, deceleration) up to date.

        A stream of commands at one speed sends it once a second only.
        """
        key = (uid, channel)
        sent = self._motion_config_cache.get(key)
        current = (sent is not None and time.monotonic() - self._motion_config_time.get(key, 0.0)
                   < self.MOTION_CONFIG_LIFETIME)
        if velocity is None:
            velocity = sent[0] if current else servo.get_motion_configuration(channel).velocity
        wanted = (abs(int(velocity)),
                  *self._channel_ramp.get(key, (self._motion_accel, self._motion_decel)))
        if not current or wanted != sent:
            self._send_motion_config(servo, uid, channel, wanted)

    def _send_motion_config(self, servo, uid: str, channel: int,
                            config: Tuple[int, int, int]) -> None:
        """Set (velocity, acceleration, deceleration) of one channel."""
        servo.set_motion_configuration(channel, *config)
        self._motion_config_cache[(uid, channel)] = config
        self._motion_config_time[(uid, channel)] = time.monotonic()

    def _set_motor_direct(
        self,
        motor_name: str,
        position_centidegrees: int,
        velocity_centideg: Optional[int] = None,
    ) -> bool:
        """
        Set motor position directly via Tinkerforge (low-latency mode).

        Applies the robot's invert flags and rotation range (see
        ``LowLatencyConfig.use_robot_motor_config``) and drives every pin of
        the motor.

        Args:
            motor_name: Name of the motor.
            position_centidegrees: Target position in centidegrees (1/100 degree).
            velocity_centideg: Optional velocity in centidegrees/second.

        Returns:
            True if command was sent successfully.
        """
        pins = self._pins(motor_name)
        if not pins:
            logger.debug(
                f"Motor {motor_name} not in Tinkerforge mapping, falling back to ROS"
            )
            return False
        if self._stopped:
            # Last line of defence; callers check the latch under the lock.
            return False

        raw = self._logical_to_raw(motor_name, position_centidegrees)
        try:
            for uid, channel, pin_invert in pins:
                servo = self._tinkerforge_servos.get(uid)
                if servo is None:
                    logger.warning(f"Servo bricklet {uid} not initialized")
                    return False

                # Enable the channel once (cached; redundant USB traffic is
                # significant at high command rates).
                cache_key = (uid, channel)
                if not self._servo_enabled_cache.get(cache_key, False):
                    servo.set_enable(channel, True)
                    self._servo_enabled_cache[cache_key] = True

                self._ensure_motion_config(servo, uid, channel, velocity_centideg)

                # Event clearing is handled by _verify_positions (not here) to
                # avoid a race with a stale callback from a previous command.
                target = -raw if pin_invert else raw
                servo.set_position(channel, target)
                self._channel_target[cache_key] = target

            logger.debug(
                f"Direct motor set: {motor_name} -> {position_centidegrees} centideg "
                f"(raw={raw}, pins={pins})"
            )
            return True

        except Exception as e:
            logger.error(f"Failed to set motor {motor_name} directly: {e}")
            return False

    def _read_positions_direct(self, motor_names: Iterable[str]) -> Dict[str, int]:
        """
        Read motor positions directly from the servo bricklets.

        One request per bricklet returns all of its ten channels, so reading
        every joint costs three round trips, not 26.

        Note:
            pib's hobby servos report nothing back. These are the positions of
            the bricklets' own motion ramps: where each servo is being *told*
            to be right now. A blocked or overloaded joint therefore still
            reads as "arrived".

        Returns:
            Positions in centidegrees (1/100 degree) in pib3's convention
            (invert flags undone). Motors without a bricklet, or whose
            bricklet does not answer, are missing.
        """
        by_bricklet: Dict[str, List[Tuple[str, int, bool]]] = {}
        for name in motor_names:
            pins = self._pins(name)
            if pins:
                uid, channel, pin_invert = pins[0]
                inverted = pin_invert != bool(self._motor_invert.get(name))
                by_bricklet.setdefault(uid, []).append((name, channel, inverted))

        positions: Dict[str, int] = {}
        for uid, motors in by_bricklet.items():
            servo = self._tinkerforge_servos.get(uid)
            if servo is None:
                continue
            try:
                ramp = servo.get_status().current_position
            except Exception as exc:
                logger.error("Servo bricklet %s did not answer: %s", uid, exc)
                continue
            for name, channel, inverted in motors:
                positions[name] = -ramp[channel] if inverted else ramp[channel]
        return positions

    #: ROS service that moves motors.
    _MOVE_SERVICE = '/apply_joint_trajectory'

    #: In ROS mode, ask where a joint is before its first move if at most
    #: this many move. Otherwise assume the longest way: asking for all 26
    #: takes longer than it saves.
    _ASK_BEFORE_MOVE = 3

    def _halt_motion(self) -> None:
        """Freeze every servo channel at its current ramp position.

        Deceleration goes to 0 first; otherwise the bricklet brakes along its
        normal ramp, which at 150 deg/s and 150 deg/s^2 means 75 deg of
        overshoot and a move back. The setters need no round trip, so only
        one read per bricklet is waited for.
        """
        while not self._command_lock.acquire(timeout=0.02):
            # A command that waits for the robot's ROS answer holds the lock.
            if self._ros is not None:
                self._ros.cancel_calls(self._MOVE_SERVICE, "emergency stop")
        try:
            channels: Dict[str, List[int]] = {}
            for name in list(self._tinkerforge_motor_map):
                for uid, channel, _inv in self._pins(name):
                    known = channels.setdefault(uid, [])
                    if uid in self._tinkerforge_servos and channel not in known:
                        known.append(channel)

            # Pass 1: no braking ramp (setters only, no round trips).
            for uid, used in channels.items():
                servo = self._tinkerforge_servos.get(uid)
                for channel in used:
                    velocity, accel, _ = self._motion_config_cache.get(
                        (uid, channel), (self.DEFAULT_MOTION_VELOCITY, self._motion_accel, 0))
                    try:
                        # The next command sees the difference and restores the ramp.
                        self._send_motion_config(servo, uid, channel, (velocity, accel, 0))
                    except Exception as exc:
                        logger.debug("Emergency stop: ramp of %s/%d: %s", uid, channel, exc)

            # Pass 2: target := where the ramp is right now.
            failed = []
            for uid, used in channels.items():
                servo = self._tinkerforge_servos.get(uid)
                try:
                    ramp = servo.get_status().current_position
                    for channel in used:
                        servo.set_position(channel, ramp[channel])
                        self._channel_target[(uid, channel)] = ramp[channel]
                except Exception as exc:
                    failed.append(f"{uid} ({exc})")
        finally:
            self._command_lock.release()

        if failed:
            logger.error(
                "Emergency stop: servo bricklet %s could not be frozen; its joints may "
                "still finish their move. Switch the robot off if that is dangerous.",
                ", ".join(failed),
            )
        elif not channels and self.is_connected:
            hint(
                "estop-ros-mode",
                "Emergency stop without direct servo access (motor_mode=\"ros\" "
                "or Tinkerforge unreachable): pib3 sends no further commands, "
                "but a move that is already running finishes. Use the default "
                "motor_mode=\"direct\" for a real stop, or the teacher tool "
                "python -m pib3.tools.estop --host <robot>.",
            )

    def disconnect(self) -> None:
        """
        Close connection to robot. Safe to call more than once.

        Speech and sounds started with ``block=False`` are handed over to the
        robot first, which plays them on its own.
        """
        try:
            self._finish_audio()
        finally:                      # also after Ctrl+C
            self._disconnect()

    def _finish_audio(self, timeout: float = 5.0) -> None:
        super()._finish_audio(timeout)
        if self._robot_audio_player is not None:
            self._robot_audio_player.close()

    def _drop_audio(self) -> None:
        super()._drop_audio()
        # Not stop_audio(): the robot's queue also holds what others play.
        player, self._robot_audio_player = self._robot_audio_player, None
        if player is not None:
            player.cancel()

    def _disconnect(self) -> None:
        self._deactivate_safety()

        # Stop subsystems
        for subsystem in (self._ai_subsystem, self._camera_subsystem):
            if subsystem is not None:
                try:
                    subsystem.stop()
                except Exception as exc:
                    logger.debug("Stopping %s: %s", type(subsystem).__name__, exc)
        self._ai_subsystem = None
        self._camera_subsystem = None
        # They belong to this connection; the next one gets new ones.
        self._robot_audio_player = None
        self._robot_audio_recorder = None

        # Disconnect Tinkerforge first (under the command lock, so an
        # emergency freeze running on another thread finishes first).
        with self._command_lock:
            self._restore_motion_config()
            self._disconnect_tinkerforge()
            self._motor_table = None
            self._rest_pose = None
            self._mirrored_joints = None
            self._motor_invert = {}
            self._motor_range_cd = {}
            self._motor_clamp_first = {}

        ros, self._ros = self._ros, None
        if ros is not None:
            ros.close()

        with self._joint_positions_lock:
            self._joint_positions.clear()
        self._ros_arrival.clear()
        self._position_service_missing = False
        self._motors_powered = None
        with self._motor_settings_lock:
            self._motor_settings.clear()

    @property
    def is_connected(self) -> bool:
        """Check if connected to robot."""
        return self._ros is not None and self._ros.is_connected

    def set_motor_settings(
        self,
        motors: JointsType,
        use_defaults: bool = False,
        timeout: float = 5.0,
        **settings: Any,
    ) -> bool:
        """
        Change motor settings (velocity, range, ...) of one or more motors.

        The robot stores them, so they stay after a restart and apply to
        every program and to Cerebra. Settings you do not name keep their
        value: the robot accepts only complete sets, so pib3 reads the
        current one first and changes the named ones in it.

        Note:
            In direct mode (the default) every pib3 command sets its own
            speed, so ``velocity`` here has no effect on it; use
            ``robot.default_speed`` or ``speed=`` instead.

        Args:
            motors: Motor(s) to configure: a Joint or motor name
                ("elbow_left"), a group ("left_arm", "right_hand", "head", see
                ``MOTOR_GROUPS``), or a list of these.
            use_defaults: Start from pib's default settings instead of the
                motor's current ones. This overwrites everything you do not
                name, including the pulse widths.
            timeout: Service call timeout in seconds.
            **settings: Motor settings to apply. Available options:
                - turned_on (bool): Enable/disable motor
                - visible (bool): Motor visibility
                - invert (bool): Invert motor direction
                - velocity (int): Motor velocity in 0.01 deg/s (default: 16000)
                - acceleration (int): Acceleration (default: 10000)
                - deceleration (int): Deceleration (default: 5000)
                - pulse_width_min (int): Min PWM pulse width (default: 700)
                - pulse_width_max (int): Max PWM pulse width (default: 2500)
                - period (int): PWM period (default: 19500)
                - rotation_range_min (int): Min angle in centidegrees (default: -9000)
                - rotation_range_max (int): Max angle in centidegrees (default: 9000)

        Returns:
            True if the robot applied the settings to all motors. False, with
            the reason in the log, if it refused or if pib3 could not read a
            motor's current settings.

        Raises:
            TypeError: for a setting that does not exist.
            ValueError: for an unknown motor.

        Examples:
            >>> # Set velocity for single motor
            >>> robot.set_motor_settings(Joint.ELBOW_LEFT, velocity=8000)

            >>> # Set velocity for entire arm
            >>> robot.set_motor_settings("left_arm", velocity=8000, acceleration=5000)

            >>> # Apply default settings to all hand motors
            >>> robot.set_motor_settings("left_hand", use_defaults=True)

            >>> # Multiple motors
            >>> robot.set_motor_settings(["elbow_left", "wrist_left"], velocity=10000)
        """
        ros = self.ros
        names = self._resolve_joint_names(motors)
        changes: Dict[str, Union[bool, int]] = {}
        for key, value in settings.items():
            default = DEFAULT_MOTOR_SETTINGS.get(key)
            if default is None:
                raise TypeError(
                    f"Unknown motor setting {key!r}. Available: "
                    f"{', '.join(DEFAULT_MOTOR_SETTINGS)}."
                )
            changes[key] = bool(value) if isinstance(default, bool) else int(value)
        if not changes and not use_defaults:
            logger.warning("No settings provided to set_motor_settings()")
            return True

        all_success = True
        for name in names:
            current = dict(DEFAULT_MOTOR_SETTINGS) if use_defaults else self._current_motor_settings(name)
            complete = {**(current or {}), **changes}
            missing = [key for key in DEFAULT_MOTOR_SETTINGS if key not in complete]
            if missing:
                # A field left out would arrive as 0: motor off, no range.
                logger.error(
                    "Settings of %s not changed: the robot needs all of them, and pib3 "
                    "cannot read the current ones (%s missing). Name them all, or pass "
                    "use_defaults=True for pib's defaults.", name, ", ".join(missing),
                )
                all_success = False
                continue
            try:
                reply = ros.call('/apply_motor_settings',
                                 {"motor_settings": {"motor_name": name, **complete}},
                                 timeout=timeout)
            except (ServiceError, ConnectionError) as exc:
                logger.error("Failed to apply motor settings for %s: %s", name, exc)
                all_success = False
                continue
            if not (reply.get("settings_applied") or reply.get("settings_persisted")):
                logger.warning("The robot did not apply the motor settings for %s: %s", name, reply)
                all_success = False
        return all_success

    def _current_motor_settings(self, name: str) -> Optional[Dict[str, Any]]:
        """A motor's settings as the robot has them, or None if it does not say."""
        try:
            fresh = _motor_settings_from_api(self._api_get(f"motor/{name}/settings"))
            if fresh:
                return fresh
        except Exception as exc:
            logger.debug("pib-api has no settings of %s: %s", name, exc)
        known = self.get_motor_settings(name).get(name)
        return {k: v for k, v in known.items() if k in _MOTOR_SETTING_KEYS} if known else None

    def get_motor_settings(
        self,
        motors: Optional[JointsType] = None,
        use_defaults: bool = False,
    ) -> Dict[str, Dict]:
        """
        Get motor settings for one or more motors.

        They come from the robot's motor table (pib-api), updated by every
        change the robot has announced since.

        Args:
            motors: Motor(s) to query: a Joint or motor name ("elbow_left"), a
                group ("left_arm", "right_hand", "head", see
                ``MOTOR_GROUPS``), a list of these, or None for all.
            use_defaults: If True, return DEFAULT_MOTOR_SETTINGS for motors
                         the robot told nothing about.

        Returns:
            Dict mapping motor names to their settings dicts: turned_on,
            visible, invert, velocity, acceleration, deceleration,
            pulse_width_min, pulse_width_max, period, rotation_range_min,
            rotation_range_max. Motors without known settings are missing.

        Examples:
            >>> # Get all settings
            >>> settings = robot.get_motor_settings()

            >>> # Get settings for specific motor
            >>> settings = robot.get_motor_settings(Joint.ELBOW_LEFT)

            >>> # Get settings for arm group, with defaults for missing motors
            >>> settings = robot.get_motor_settings("left_arm", use_defaults=True)
        """
        known: Dict[str, Dict] = {}
        if self.is_connected:
            known = {name: {"motor_name": name, **motor["settings"]}
                     for name, motor in self._robot_motor_table().items() if motor["settings"]}
        with self._motor_settings_lock:
            known.update({name: dict(message) for name, message in self._motor_settings.items()})
        if motors is None:
            return known
        result = {}
        for name in self._resolve_joint_names(motors):
            if name in known:
                result[name] = known[name]
            elif use_defaults:
                result[name] = {"motor_name": name, **DEFAULT_MOTOR_SETTINGS}
        return result

    def _get_joint_radians(
        self,
        motor_name: str,
        timeout: Optional[float] = None,
    ) -> Optional[float]:
        """Current position of a single joint in radians, see :meth:`_get_joints_radians`."""
        return self._get_joints_radians([motor_name], timeout).get(motor_name)

    def _get_joints_radians(
        self,
        motor_names: Optional[List[str]] = None,
        timeout: Optional[float] = None,
    ) -> Dict[str, float]:
        """
        Get current positions of multiple joints in radians.

        In direct mode the positions come from the servo bricklets. Motors
        without a bricklet, and all motors in ROS mode, report their last
        target: the robot does not publish anything else.

        Args:
            motor_names: List of motor names to query. If None, returns all
                        available positions.
            timeout: Max time to wait for the robot's answer (seconds).
                    If None, uses DEFAULT_GET_JOINTS_TIMEOUT (5.0s).
                    Direct reads do not wait.

        Returns:
            Dict mapping motor names to positions in radians.
            May contain fewer joints than requested if timeout expires.
        """
        wanted = list(motor_names) if motor_names is not None else list(self.MOTOR_NAMES)
        result: Dict[str, float] = {}
        if self.low_latency_available:
            if motor_names is None:
                wanted += [n for n in self._tinkerforge_motor_map if n not in wanted]
            for name, centidegrees in self._read_positions_direct(wanted).items():
                result[name] = self._centidegrees_to_radians(centidegrees)
            # Update local cache for consistency
            if self._low_latency_config.sync_to_ros:
                with self._joint_positions_lock:
                    self._joint_positions.update(result)

        missing = [name for name in wanted if name not in result]
        if missing:
            if timeout is None:
                timeout = self.DEFAULT_GET_JOINTS_TIMEOUT
            # "All joints" means what the robot can say, so one that says
            # nothing must not cost the full waiting time.
            result.update(self._read_positions_ros(
                missing, timeout, need_all=motor_names is not None))
        return result

    def _read_positions_ros(self, names: Sequence[str], timeout: float,
                            need_all: bool) -> Dict[str, float]:
        """Last targets of motors in radians, as the robot's motor node knows them."""
        deadline = time.monotonic() + timeout
        known = self._ask_positions_ros(names, timeout)
        # Without the service, the joint is known once the robot has moved it.
        while len(known) < len(names) and (need_all or not known):
            if time.monotonic() >= deadline or not self.is_connected:
                break
            time.sleep(0.02)
            with self._joint_positions_lock:
                known.update({n: self._joint_positions[n] for n in names
                              if n in self._joint_positions})
        return known

    def _ask_positions_ros(self, names: Sequence[str], timeout: float) -> Dict[str, float]:
        """The last targets that are known or that ``/get_joint_position`` tells."""
        deadline = time.monotonic() + timeout
        with self._joint_positions_lock:
            known = {n: self._joint_positions[n] for n in names if n in self._joint_positions}
        for name in names:
            remaining = deadline - time.monotonic()
            if (name in known or self._position_service_missing
                    or not self.is_connected or remaining <= 0):
                continue
            try:
                reply = self._ros.call('/get_joint_position', {'joint_name': name},
                                       timeout=min(remaining, 2.0))
            except (ServiceError, ConnectionError) as exc:
                # Older robots do not have it; do not ask again for each joint.
                logger.debug("get_joint_position: %s", exc)
                self._position_service_missing = True
                break
            if reply.get('successful'):
                # The robot does not undo the invert flag here.
                sign = -1 if self._robot_motor_table().get(name, {}).get("invert") else 1
                known[name] = self._centidegrees_to_radians(sign * float(reply.get('position', 0)))
                with self._joint_positions_lock:
                    self._joint_positions.setdefault(name, known[name])
        return known

    def _verify_positions(
        self,
        target_positions: Dict[str, float],
        unit: UnitType,
        timeout: float,
        tolerance: float,
    ) -> bool:
        """Verify joints reached target positions.

        Joints on a servo bricklet report their arrival themselves
        (CALLBACK_POSITION_REACHED). Joints moved through ROS report only
        their target, so pib3 waits as long as the robot's ramp takes.
        """
        deadline = time.monotonic() + timeout
        direct = self._tinkerforge_motor_map if self.low_latency_available else {}
        for name, target in target_positions.items():
            if name in direct:
                arrived = self._wait_for_bricklet(name, target, unit, deadline, tolerance)
            else:
                arrived = self._wait_for_ramp(name, target, unit, deadline, tolerance)
            if not arrived:
                return False
        return not self._stopped

    def _wait_for_bricklet(self, name: str, target: float, unit: UnitType,
                           deadline: float, tolerance: float) -> bool:
        """Wait until a joint's servo bricklet says that it has arrived."""
        event = self._position_reached_events.get(name)

        def within_tolerance() -> bool:
            position = self.get_joint(name, unit=unit)
            return position is not None and abs(position - target) <= tolerance

        # Events are cleared HERE (not in _set_motor_direct) to avoid a race
        # where a stale callback from a previous command sets the event
        # between clear() and set_position(). By now all set_position() calls
        # have been sent and stale callbacks have long been delivered.
        if event is not None:
            event.clear()
        # The joint may be there already; then no callback comes.
        while not within_tolerance():
            while event is None or not event.is_set():
                # Wait in short slices so the emergency stop ends the wait at once.
                remaining = deadline - time.monotonic()
                if self._stopped:
                    return False
                if remaining <= 0:
                    return within_tolerance()
                if event is None:
                    self._stop_event.wait(min(0.05, remaining))
                    break
                event.wait(timeout=min(0.05, remaining))
            else:
                return True
        return not self._stopped

    def _wait_for_ramp(self, name: str, target: float, unit: UnitType,
                       deadline: float, tolerance: float) -> bool:
        """Wait until a joint that moves through ROS should have arrived."""
        arrival = self._ros_arrival.get(name, 0.0)
        if self._stopped or wait_for(self._stop_event, min(arrival, deadline) - time.monotonic()):
            return False
        remaining = max(0.0, deadline - time.monotonic())
        position = self.get_joint(name, unit=unit, timeout=min(1.0, remaining))
        return (arrival <= deadline and position is not None
                and abs(position - target) <= tolerance)

    def _auto_timeout(self, names: Sequence[str], speed: Optional[float]) -> float:
        """As in the base class, but the robot's own speed counts in ROS mode."""
        now = time.monotonic()
        slowest = max((self._ros_arrival.get(name, now) for name in names), default=now)
        return max(super()._auto_timeout(names, speed), slowest - now + 1.0)

    # Velocity sent along with ROS commands (centidegrees per second). The
    # robot's motor_control node currently ignores it; it uses the speed
    # stored in the robot's motor settings (Cerebra). Kept for forward
    # compatibility.
    DEFAULT_VELOCITY_CENTIDEG = 10000  # 100 degrees/sec

    def _set_joints_impl(
        self,
        positions_radians: Dict[str, float],
        velocity_centideg: Optional[float] = None,
        low_latency: Optional[bool] = None,
    ) -> bool:
        """
        Set joint positions via apply_joint_trajectory service or direct Tinkerforge.

        When low_latency mode is enabled and available, sends commands directly
        to Tinkerforge servo bricklets, bypassing the ROS/rosbridge stack for
        reduced latency (~5-20ms vs ~100-200ms).

        Args:
            positions_radians: Dict mapping motor names to positions in radians.
            velocity_centideg: Velocity in centidegrees/sec. If None, the
                channel keeps its current velocity (low-latency mode) or
                DEFAULT_VELOCITY_CENTIDEG is sent (ROS mode).
            low_latency: Override low_latency setting for this call.
                - None: Use configured default (LowLatencyConfig.enabled)
                - True: Force low-latency mode (if available)
                - False: Force ROS mode

        Returns:
            True if all joints were set successfully.

        Note:
            In ROS mode the robot ignores the velocity; joints move with the
            speed configured on the robot (Cerebra motor settings).
        """
        if not self.is_connected:
            return False

        # For ROS commands, always need a velocity value
        ros_velocity = velocity_centideg if velocity_centideg is not None else self.DEFAULT_VELOCITY_CENTIDEG
        tf_velocity = int(velocity_centideg) if velocity_centideg is not None else None

        motors_via_ros = dict(positions_radians)
        if self.low_latency_available and low_latency is not False:
            for joint_name, position in positions_radians.items():
                centidegrees = self._radians_to_centidegrees(position)
                if self._set_motor_direct(joint_name, centidegrees, velocity_centideg=tf_velocity):
                    del motors_via_ros[joint_name]
                    if self._low_latency_config.sync_to_ros:
                        self._sync_position_to_ros(joint_name, centidegrees, ros_velocity)

        self._check_motor_power()

        # ROS moves the motors that have no servo bricklet. After an emergency
        # stop a direct command fails too; it must not take the detour.
        if self._stopped:
            return False
        return self._set_joints_via_ros(motors_via_ros, ros_velocity)

    def _set_joints_via_ros(
        self,
        positions_radians: Dict[str, float],
        velocity_centideg: Optional[float] = None,
    ) -> bool:
        """
        Set joint positions via one ROS ``apply_joint_trajectory`` call.

        All joints go into one request in the backend's
        one-point-per-joint layout (see :func:`joint_trajectory_message`).
        That replaces one service call per joint: ``go_home()`` used to make
        26 round trips of 100-200 ms each, and the joints started one after
        another.

        Args:
            positions_radians: Dict mapping motor names to positions in radians.
            velocity_centideg: Velocity in centidegrees/sec. The robot ignores
                it and uses the speed set in Cerebra.

        Returns:
            True if the robot reported success.
        """
        if not positions_radians:
            return True
        if self._ros is None:
            return False
        if velocity_centideg not in (None, self.DEFAULT_MOTION_VELOCITY,
                                     self.DEFAULT_VELOCITY_CENTIDEG):
            hint(
                "ros-speed",
                "Without direct servo access the robot moves at the speed set in "
                "Cerebra; speed= and robot.default_speed have no effect.",
            )
        names = list(positions_radians)
        positions_cd = [self._radians_to_centidegrees(positions_radians[n]) for n in names]
        logger.debug("ROS apply_joint_trajectory: %s", dict(zip(names, positions_cd)))
        # How far each joint has to go, before the robot reports the new target.
        if len(names) <= self._ASK_BEFORE_MOVE:
            self._ask_positions_ros(names, timeout=1.0)
        travel = {name: self._ros_travel_time(name, target)
                  for name, target in zip(names, positions_cd)}
        try:
            result = self._ros.call(
                self._MOVE_SERVICE,
                joint_trajectory_message(names, positions_cd, velocity_centideg),
                timeout=self.timeout,
            )
        except (ServiceError, ConnectionError) as exc:
            if not self._stopped:
                logger.warning("The robot did not move: %s", exc)
            return False
        now = time.monotonic()
        for name in names:
            # A move that still runs may first have to finish or turn round.
            self._ros_arrival[name] = max(now, self._ros_arrival.get(name, now)) + travel[name]
        return bool(result.get('successful', False))

    def _ros_travel_time(self, name: str, target_centideg: float) -> float:
        """Seconds the robot's own ramp takes from the last target to a new one."""
        with self._joint_positions_lock:
            last = self._joint_positions.get(name)
        settings = {**DEFAULT_MOTOR_SETTINGS, **self.get_motor_settings(name).get(name, {})}
        if last is None:
            low, high = settings["rotation_range_min"], settings["rotation_range_max"]
            distance = float(high - low)
        else:
            distance = target_centideg - self._radians_to_centidegrees(last)
        return ramp_time(distance, settings["velocity"], settings["acceleration"],
                         settings["deceleration"])

    def _sync_position_to_ros(
        self,
        motor_name: str,
        centidegrees: int,
        velocity_centideg: float,
    ) -> None:
        """
        Update internal position cache after direct motor set.

        NOTE: We do NOT publish to /joint_trajectory topic because that topic
        is bidirectional - publishing would trigger a second motor command
        through the ROS node, causing the motor to move twice.

        Instead, we just update our local position cache so get_joint() returns
        the correct value after a low-latency set.
        """
        radians = self._centidegrees_to_radians(centidegrees)
        with self._joint_positions_lock:
            self._joint_positions[motor_name] = radians

        logger.debug(f"Updated local cache for {motor_name}: {centidegrees} centideg")

    def _execute_waypoints(
        self,
        joint_names: List[str],
        waypoints: np.ndarray,
        rate_hz: float,
        progress_callback: Optional[Callable[[int, int], None]],
    ) -> bool:
        """Execute waypoints on real robot.

        Uses low-latency Tinkerforge path when available for reduced latency.
        Falls back to ROS service calls for motors not in the Tinkerforge mapping.
        Waypoints go out on a fixed schedule, so the time a command takes does
        not stretch the playback.
        """
        period = 1.0 / rate_hz
        total = len(waypoints)
        fail_count = 0
        # Every waypoint runs at the default speed, whatever an earlier call
        # (e.g. the slow go_home) left on the channels.
        speed = self.default_speed
        velocity = self._centidegrees_per_second(speed)
        next_tick = time.monotonic()

        for i, point in enumerate(waypoints):
            # Waypoints are already in centidegrees from _to_backend_format
            targets = {name: self._centidegrees_to_radians(float(centideg))
                       for name, centideg in zip(joint_names, point)}

            with self._command_lock:
                if self._stopped:
                    logger.warning("Trajectory aborted at waypoint %d/%d (emergency stop)", i, total)
                    return False
                if not self.is_connected:
                    # Going on later would jump to wherever the plan is then.
                    logger.error("Trajectory aborted at waypoint %d/%d: the connection to "
                                 "the robot is gone.", i, total)
                    return False
                if not self._set_joints_impl(targets, velocity_centideg=velocity) and not self._stopped:
                    fail_count += 1

            if progress_callback:
                progress_callback(i + 1, total)

            next_tick += period
            delay = next_tick - time.monotonic()
            if delay <= 0:
                next_tick = time.monotonic()
            elif wait_for(self._stop_event, delay):
                logger.warning("Trajectory aborted after waypoint %d/%d (emergency stop)", i + 1, total)
                return False

        if fail_count > 0:
            logger.error("Trajectory execution: %d/%d waypoints failed", fail_count, total)
        # Succeed only if every waypoint was dispatched successfully. A
        # partial run should surface as a failure so callers don't silently
        # get a half-executed trajectory.
        return fail_count == 0

    # ==================== CAMERA METHODS ====================

    def subscribe_camera_image(
        self,
        callback: Callable[[bytes], None],
    ) -> Subscription:
        """
        Subscribe to the camera image stream from the OAK-D Lite.

        The camera node publishes JPEG frames as base64 text on
        ``/camera_topic`` (``std_msgs/String``); the callback receives the
        decoded JPEG bytes. The node only encodes frames while something is
        subscribed. The frame is 1280x720 (16:9) unless
        :meth:`set_camera_preview_size` changed it.

        Args:
            callback: Called with raw JPEG bytes for each frame. If it needs
                longer than a frame lasts, it gets the newest frame next and
                misses those in between.

        Returns:
            Subscription (call .unsubscribe() when done to stop streaming).

        Examples:
            >>> def on_frame(jpeg_bytes):
            ...     with open("frame.jpg", "wb") as f:
            ...         f.write(jpeg_bytes)
            >>> sub = robot.subscribe_camera_image(on_frame)
            >>> # ... later ...
            >>> sub.unsubscribe()
        """
        return self._subscribe_jpeg('/camera_topic', callback)

    def _subscribe_jpeg(self, topic: str, callback: Callable[[bytes], None]) -> Subscription:
        """Subscribe to a topic with base64 JPEG text; only the newest image counts."""
        def forward(message: dict) -> None:
            encoded = message.get('data')
            if encoded:
                callback(base64.b64decode(encoded))

        return self.ros.subscribe(topic, 'std_msgs/msg/String', forward, queue_size=1)

    def set_camera_config(
        self,
        fps: Optional[float] = None,
        quality: Optional[int] = None,
        resolution: Optional[Tuple[int, int]] = None,
    ) -> None:
        """
        Configure camera settings.

        Each setting goes to its own topic of the camera node
        (``quality_factor_topic``, ``timer_period_topic``, ``size_topic``).

        Note: Changing resolution restarts the camera pipeline, so the stream
        is briefly interrupted. Keep it 16:9 (for example 1280x720 or
        640x360): the AI models read the same frame, and the camera refuses
        to feed them one of another aspect. Quality and frame rate do not
        restart the pipeline.

        Args:
            fps: Frames per second (e.g., 10). Converted to a timer period.
            quality: JPEG quality 1-100 (e.g., 80).
            resolution: (width, height) tuple (e.g., (1280, 720)).
        """
        if fps is not None and fps <= 0:      # before anything is sent
            raise ValueError(f"fps must be positive, got {fps}")
        if quality is not None:
            self.set_camera_quality(quality)
        if resolution is not None:
            width, height = resolution
            self.set_camera_preview_size(width, height)
        if fps is not None:
            self.set_camera_timer_period(1.0 / float(fps))

    # ==================== DEPTH & FRAME SERVICES ====================

    def _call_or_warn(self, service: str, request: Optional[dict] = None,
                      timeout: float = 5.0) -> Optional[dict]:
        """A service's answer, or None and a warning that says why there is none.

        Raises:
            ConnectionError: if the robot is not connected.
        """
        try:
            return self.ros.call(service, request, timeout=timeout)
        except ServiceError as exc:
            logger.warning("%s", exc)
            return None

    def get_camera_image(self, timeout: float = 5.0) -> Optional[bytes]:
        """
        Fetch a single JPEG frame via the ``get_camera_image`` service.

        A one-shot alternative to :meth:`subscribe_camera_image` when you want
        one frame and do not want to hold a subscription open.

        Returns:
            JPEG bytes, or None if the camera is unavailable.
        """
        reply = self._call_or_warn('/get_camera_image', timeout=timeout) or {}
        encoded = reply.get('image_base64')
        return base64.b64decode(encoded) if encoded else None

    def get_depth_frame(self, timeout: float = 5.0) -> Optional["np.ndarray"]:
        """
        Fetch the current metric depth frame via the ``get_depth_frame`` service.

        This is the only source of *metric* depth. The ``stereo_depth`` topic
        carries a colourised JPEG for display, not millimetres -- see
        :meth:`subscribe_depth_visualization`.

        Depth is the camera's resting state: it is computed while no AI model
        runs and is gone while one does (the stereo cameras and a model share
        the camera's cores). Stop the models (``robot.ai.stop()``) to get it
        back, which takes a few seconds.

        Returns:
            A ``(height, width)`` uint16 array of millimetres, where 0 marks an
            invalid or unknown pixel, or None if the robot has no depth right
            now (a model is running, or the camera has no stereo pair).
        """
        reply = self._call_or_warn('/get_depth_frame', timeout=timeout) or {}
        width = int(reply.get('width', 0))
        height = int(reply.get('height', 0))
        encoded = reply.get('depth_base64')
        if not width or not height or not encoded:
            return None

        depth = np.frombuffer(base64.b64decode(encoded), dtype='<u2')
        if depth.size != width * height:
            logger.warning(
                "Depth frame size mismatch: got %d samples, expected %d (%dx%d)",
                depth.size, width * height, width, height,
            )
            return None
        return depth.reshape((height, width))

    def get_distance_at_px(
        self,
        x: int,
        y: int,
        timeout: float = 5.0,
    ) -> Optional[float]:
        """
        Distance in millimetres at one pixel of the cached depth frame.

        Args:
            x: Column in the depth frame.
            y: Row in the depth frame.

        Depth is only available while no AI model runs (see
        :meth:`get_depth_frame`).

        Returns:
            Distance in mm, or None when the backend reports 0.0 -- which
            means invalid, out of bounds, or no cached depth frame. The
            backend does not distinguish these cases.
        """
        reply = self._call_or_warn(
            '/get_distance_at_px', {'x': int(x), 'y': int(y)}, timeout) or {}
        distance = float(reply.get('distance_mm', 0.0))
        return distance if distance > 0.0 else None

    def subscribe_depth_visualization(
        self,
        callback: Callable[[bytes], None],
    ) -> Subscription:
        """
        Subscribe to the colourised depth preview on ``stereo_depth``.

        The payload is a JET-colormapped JPEG for display. It is *not* metric
        depth -- use :meth:`get_depth_frame` or :meth:`get_distance_at_px` for
        millimetres. The camera only colourises and publishes depth while
        something subscribes here; the depth the services read exists
        regardless, as long as no AI model runs.

        Args:
            callback: Called with JPEG bytes for each depth frame.

        Returns:
            Subscription (call .unsubscribe() when done).
        """
        return self._subscribe_jpeg('/stereo_depth', callback)

    def subscribe_face_center(
        self,
        callback: Callable[[Tuple[float, float]], None],
    ) -> Subscription:
        """
        Subscribe to Haar-cascade face tracking on ``face_center``.

        The callback receives ``(x, y)`` pixel offsets of the largest face
        from the image centre, with **y pointing up** (positive means the face
        is above centre). Useful for driving head servos directly.

        ``(0.0, 0.0)`` is published when no face is found -- the backend uses
        the same value for "no face" and "face exactly centred", so treat it
        as "no target" rather than a precise reading.

        Face detection only runs while this topic has a subscriber.

        Returns:
            Subscription (call .unsubscribe() when done).
        """
        def forward(message: dict) -> None:
            data = message.get('data', [])
            if len(data) >= 2:
                callback((float(data[0]), float(data[1])))

        return self.ros.subscribe(
            '/face_center', 'std_msgs/msg/Float32MultiArray', forward, queue_size=1)

    # ==================== AI MODEL METHODS ====================
    #
    # The camera node runs the models of pib-backend's model store. A client
    # asks for a model with /start_model and names itself as ``owner``; the
    # model runs while any owner holds it. Results arrive as DetectionArray
    # messages on detections/<topic>, one topic per model. Most code uses
    # ``robot.ai`` (AISubsystem), which wraps all of this.

    @property
    def ai_owner(self) -> str:
        """Name this client uses for ``/start_model`` and ``/stop_model``."""
        return self._ai_owner

    @ai_owner.setter
    def ai_owner(self, owner: str) -> None:
        owner = (owner or "").strip()
        if not owner:
            raise ValueError("ai_owner must not be empty")
        self._ai_owner = owner

    def get_available_ai_models(self, timeout: float = 5.0) -> Dict[str, dict]:
        """
        List the models in the robot's model store (``/list_models``).

        Args:
            timeout: Max time to wait for response in seconds.

        Returns:
            Dict mapping model id to its info::

                {"yolo26s_coco_512x288": {"task": "object_detection",
                                          "licence": "AGPL-3.0; ...",
                                          "shaves": 4,
                                          "size_bytes": 20170712,
                                          "available": True,
                                          "active": False},
                 ...}

            ``available`` says the model's file is in the store; only those
            can be started. Empty if the service does not answer.
        """
        return self._models_of(self._call_or_warn('/list_models', timeout=timeout) or {})

    @staticmethod
    def _models_of(reply: dict) -> Dict[str, dict]:
        """An answer of ``/list_models`` as a dict from model id to the rest."""
        return {
            model['model_id']: {k: v for k, v in model.items() if k != 'model_id'}
            for model in reply.get('models', [])
        }

    def resolve_ai_model_name(self, model: Union[AIModel, str]) -> str:
        """
        Normalise a model argument to the model id the robot lists.

        Names pib3 used before the model store are remapped via
        :data:`pib3.types.DEPRECATED_MODEL_ALIASES` with a DeprecationWarning,
        so old scripts keep working.
        """
        return resolve_model_name(model, stacklevel=3)

    #: Seconds between looks at ``/list_models`` while a start is in doubt.
    _MODEL_POLL_INTERVAL = 0.5

    def _call_model_service(
        self, name: str, request: dict, timeout: float
    ) -> Tuple[bool, str, bool]:
        """Call /start_model or /stop_model.

        The camera answers only after it has rebuilt its pipeline and seen a
        result, which takes several seconds.

        Returns:
            ``(success, message, answered)``. ``answered`` is False if no
            answer came: the robot may still have done what was asked. Callers
            then check what it reports.
        """
        try:
            reply = self.ros.call(name, request, timeout=timeout)
        except ServiceError as exc:
            return False, str(exc), exc.answered
        return bool(reply.get('success', False)), str(reply.get('message', '')), True

    def _wait_until_model_active(self, model_id: str, timeout: float) -> bool:
        """Whether ``/list_models`` reports the model running within ``timeout``."""
        deadline = time.monotonic() + max(0.0, timeout)
        while True:
            try:
                models = self._models_of(self.ros.call('/list_models', timeout=3.0))
                if models.get(model_id, {}).get('active'):
                    return True
            except (ServiceError, ConnectionError) as exc:
                # A short dropout: pib3 reconnects while this waits.
                logger.debug("Looking for %s: %s", model_id, exc)
            if time.monotonic() >= deadline:
                return False
            time.sleep(self._MODEL_POLL_INTERVAL)

    def start_ai_model(
        self,
        model: Union[AIModel, str],
        shaves: int = 0,
        timeout: float = 90.0,
    ) -> Tuple[bool, str]:
        """
        Ask the robot to run a model (``/start_model``), as :attr:`ai_owner`.

        The model runs while any owner holds it. The call returns after the
        camera pipeline has been rebuilt for it and delivers frames again,
        which takes a few seconds; if another owner already runs the model it
        returns at once. Several models can run together while their
        ``shaves`` fit into the camera's 16.

        Args:
            model: AIModel enum value or model id.
            shaves: Cores to use; 0 takes the number the model was compiled
                for (anything else is refused).
            timeout: Seconds to wait for the answer.

        Returns:
            ``(success, message)``. The message says why a start failed, for
            example "Unknown model" or "Model is unavailable".

        If no answer comes in time, the robot is asked what it runs: a model
        it reports running counts as started.

        Examples:
            >>> ok, msg = robot.start_ai_model(AIModel.HAND)
            >>> if not ok:
            ...     print(msg)
        """
        model_id = self.resolve_ai_model_name(model)
        started = time.monotonic()
        ok, message, answered = self._call_model_service(
            '/start_model',
            {'model_id': model_id, 'shaves': int(shaves), 'owner': self._ai_owner},
            timeout,
        )
        if not answered:
            remaining = timeout - (time.monotonic() - started)
            if self._wait_until_model_active(model_id, remaining):
                return True, f"{model_id} is running (the start call itself got no answer)"
        return ok, message

    def stop_ai_model(
        self,
        model: Union[AIModel, str],
        timeout: float = 90.0,
    ) -> Tuple[bool, str]:
        """
        Release :attr:`ai_owner`'s hold on a model (``/stop_model``).

        The model stops once no owner holds it; that rebuilds the camera
        pipeline, which takes a few seconds.

        Returns:
            ``(success, message)``. A call that gets no answer (see
            :meth:`start_ai_model`) is reported as failed although the robot
            may still stop the model; the camera's ``/models_status`` shows it.
        """
        ok, message, _ = self._call_model_service(
            '/stop_model',
            {'model_id': self.resolve_ai_model_name(model), 'owner': self._ai_owner},
            timeout,
        )
        return ok, message

    def set_ai_model(
        self,
        model: Union[AIModel, str],
        timeout: float = 90.0,
    ) -> bool:
        """
        Run this model and none of the others this client started.

        Same as ``robot.ai.set_model(model)``; see
        :meth:`pib3.backends.camera.AISubsystem.set_model`.

        Examples:
            >>> from pib3 import Robot, AIModel
            >>> with Robot(host="...") as robot:
            ...     robot.set_ai_model(AIModel.HAND)
            ...     robot.set_ai_model(AIModel.YOLO26S)
        """
        return self.ai.set_model(model, timeout)

    def subscribe_ai_detections(
        self,
        model: Union[AIModel, str],
        callback: Callable[[dict], None],
    ) -> Subscription:
        """
        Subscribe to a model's results (``datatypes/DetectionArray``).

        The model must be running (:meth:`start_ai_model`); until then its
        topic stays silent. For typed results, feed an AIDetectionReceiver:

            >>> from pib3 import AIDetectionReceiver
            >>> receiver = AIDetectionReceiver()
            >>> sub = robot.subscribe_ai_detections(AIModel.YOLO26S, receiver.on_detection)
            >>> time.sleep(5)
            >>> sub.unsubscribe()
            >>> for det in receiver.get_detections():
            ...     print(f"{det.label}: {det.confidence:.2f}")
            >>> print(f"FPS: {receiver.fps:.1f}")

        Args:
            model: AIModel enum value or model id.
            callback: Called with each message as a dict: ``header``,
                ``model_id``, ``frame_width``, ``frame_height`` and
                ``detections``, each with ``label``, ``score``, a pixel box
                (``x_min`` ... ``y_max``), ``keypoint_names`` with
                ``keypoint_x``/``keypoint_y``/``keypoint_z`` (pixels; z in
                mm, 0 = none), ``keypoint_score`` (0..1 per keypoint, empty
                when the model reports none) and ``scalar_names`` with
                ``scalar_values``.
                See :mod:`pib3.backends.detection_messages`.

        Returns:
            Subscription (call .unsubscribe() when done).
        """
        return self.ros.subscribe(
            '/' + detection_topic(self.resolve_ai_model_name(model)),
            'datatypes/msg/DetectionArray', callback)

    def get_ai_detections(
        self,
        model: Union[AIModel, str],
        timeout: float = 5.0,
    ) -> Optional[dict]:
        """
        Fetch a model's latest DetectionArray once (``/get_detections``).

        A one-shot alternative to :meth:`subscribe_ai_detections`.

        Returns:
            The message as a dict (see :meth:`subscribe_ai_detections`), or
            None if the service does not answer. ``frame_width`` is 0 while
            the camera has no frame yet.
        """
        reply = self._call_or_warn(
            '/get_detections', {'model_id': self.resolve_ai_model_name(model)}, timeout) or {}
        return reply.get('detections')

    def subscribe_ai_status(
        self,
        callback: Callable[[dict], None],
    ) -> Subscription:
        """
        Subscribe to the models' status on ``/models_status`` (about 1 Hz).

        The callback receives ``{"header": ..., "models": [...]}``; each model
        has ``model_id``, ``state`` (``idle``, ``starting``, ``running`` or
        ``failed``), ``message`` (why it failed), ``active``, ``fps`` (results
        per second, averaged over at least ten seconds) and ``shaves``.

        Returns:
            Subscription (call .unsubscribe() when done).
        """
        return self.ros.subscribe('/models_status', 'datatypes/msg/ModelStatusArray', callback)

    # ==================== CAMERA CONTROL TOPICS ====================

    def set_camera_quality(self, quality: int) -> None:
        """
        Set JPEG quality factor (1-100) via ``quality_factor_topic``.

        A single-purpose alternative to :meth:`set_camera_config` that takes
        effect without touching resolution.
        """
        self.ros.publish('/quality_factor_topic', 'std_msgs/msg/Int32',
                         {'data': max(1, min(100, int(quality)))})

    def set_camera_preview_size(self, width: int, height: int) -> None:
        """
        Set the published frame size via ``size_topic``.

        Unlike the quality factor, this restarts the camera pipeline. Keep the
        size 16:9: the AI models read the same frame and the camera refuses to
        feed them one of another aspect.
        """
        width, height = int(width), int(height)
        if width <= 0 or height <= 0:
            raise ValueError(f"The frame size must be positive, got {width}x{height}")
        if abs(width * 9 - height * 16) > 16 * 9:
            hint(
                "camera-aspect",
                f"{width}x{height} is not 16:9, so the robot's camera will refuse to run "
                f"AI models. Use for example 1280x720 or 640x360 if you need them.",
            )
        self.ros.publish('/size_topic', 'std_msgs/msg/Int32MultiArray', {
            'layout': {'dim': [], 'data_offset': 0},
            'data': [width, height],
        })

    def set_camera_timer_period(self, period: float) -> None:
        """
        Set the camera's publish interval in seconds via ``timer_period_topic``.

        Smaller values publish faster at the cost of CPU on the robot.
        """
        period = float(period)
        if not 0 < period < math.inf:
            raise ValueError(f"The period must be a positive number of seconds, got {period}")
        self.ros.publish('/timer_period_topic', 'std_msgs/msg/Float64', {'data': period})

    # ==================== AUDIO METHODS ====================

    def subscribe_audio_stream(
        self,
        callback: Callable[[List[int]], None],
    ) -> Subscription:
        """
        Subscribe to audio stream from robot's microphone array.

        Receives raw PCM audio data captured from the microphone.
        The callback receives int16 samples that can be played back
        or processed.

        Audio Format:
            - Sample rate: 16000 Hz (16kHz)
            - Channels: 1 (Mono)
            - Bit depth: 16-bit signed integers
            - Chunk size: ~1024 samples per message

        Args:
            callback: Called with list of int16 audio samples for each chunk.

        Returns:
            Subscription (call .unsubscribe() when done to stop streaming).

        Examples:
            >>> import numpy as np
            >>> audio_buffer = []
            >>> def on_audio(samples):
            ...     audio_buffer.extend(samples)
            ...     print(f"Received {len(samples)} samples")
            >>> sub = robot.subscribe_audio_stream(on_audio)
            >>> # ... record for some time ...
            >>> sub.unsubscribe()
            >>> # Convert to numpy array for processing
            >>> audio_data = np.array(audio_buffer, dtype=np.int16)
        """
        def forward(message: dict) -> None:
            data = message.get('data')
            if data:
                callback(data)

        # Sound must not have holes, so there is room for a minute of it.
        return self.ros.subscribe(
            '/audio_stream', 'std_msgs/msg/Int16MultiArray', forward, queue_size=1024)

    def play_audio_from_speech(
        self,
        text: str,
        language: str = "en",
        wait: bool = True,
        timeout: Optional[float] = None,
        voice: str = "",
    ) -> bool:
        """
        Let the robot speak with its own voice.

        :meth:`speak` does the same and more: it keeps several texts in order
        and falls back to Piper if the robot has no voice.

        Args:
            text: Text to speak.
            language: Language code (e.g., "en" for English, "de" for German).
            wait: If True, wait until the robot has finished speaking. If
                False, only until it has turned the text into sound.
            timeout: Max time to wait for the robot (seconds). None (default)
                allows for the length of the text.
            voice: One of the robot's voices: ``"F1"`` to ``"F5"`` (female) or
                ``"M1"`` to ``"M5"`` (male). Default: the robot's choice, F1.

        Returns:
            True if the robot has spoken the text (``wait=True``) or will.

        Examples:
            >>> robot.play_audio_from_speech("Hello, I am PIB!")
            >>> robot.play_audio_from_speech("Hallo!", language="de")
            >>> robot.play_audio_from_speech("Hallo!", language="de", voice="M1")
        """
        self._require_ros()
        return bool(self._speak_on_robot(text, language, wait, timeout, voice))

    #: Seconds the robot may take for a text: to answer at all, and per letter
    #: (it says about 14 letters a second and needs time to prepare them).
    SPEECH_BASE_TIMEOUT = 30.0
    SPEECH_TIMEOUT_PER_CHAR = 0.15

    def _speak_on_robot(self, text: str, language: str, wait: bool,
                        timeout: Optional[float] = None,
                        voice: str = "") -> Optional[bool]:
        """Speak through ``/play_audio_from_speech``.

        Returns:
            True if the robot did it, False if it cannot, None if it did not
            answer in time: then it may be speaking all the same.
        """
        if timeout is None:
            timeout = self.SPEECH_BASE_TIMEOUT + self.SPEECH_TIMEOUT_PER_CHAR * len(text)
        call = object()
        self._robot_speech.add(call)
        try:
            reply = self.ros.call('/play_audio_from_speech', {
                'speech': text, 'gender': voice, 'language': language, 'join': wait,
            }, timeout=timeout)
        except (ServiceError, ConnectionError) as exc:
            logger.warning("The robot did not speak: %s", exc)
            return False if getattr(exc, "answered", True) else None
        finally:
            self._robot_speech.discard(call)
        return bool(reply.get('success', True))

    def play_audio_from_file(
        self,
        filepath: str,
        wait: bool = True,
        timeout: Optional[float] = None,
    ) -> bool:
        """
        Play a WAV file that is already on the robot.

        To play a file of this computer, use :meth:`play_file`; nothing can be
        uploaded to the robot this way.

        Args:
            filepath: Absolute path to the WAV file on the robot's filesystem.
            wait: If True, wait for playback to finish.
                 If False, return immediately while audio plays.
            timeout: Max time to wait for the robot (seconds). None (default):
                10 minutes with ``wait=True``, because the robot answers after
                it has played the file, else 10 seconds.

        Returns:
            True if the robot answered. It does so even if it finds no such
            file; only its own log says that.

        Examples:
            >>> # Play a pre-installed sound effect
            >>> robot.play_audio_from_file("/home/pib/sounds/startup.wav")
            >>> # Play without waiting
            >>> robot.play_audio_from_file("/home/pib/sounds/notification.wav", wait=False)
        """
        if timeout is None:
            timeout = 600.0 if wait else 10.0
        reply = self._call_or_warn(
            '/play_audio_from_file', {'filepath': str(filepath), 'join': wait}, timeout)
        return reply is not None and bool(reply.get('success', True))

    def get_mic_configuration(self, timeout: float = 5.0) -> Optional[dict]:
        """
        Query the robot's microphone configuration.

        The ``/audio_stream`` topic carries no sample rate, and the streamer
        falls back to the device's default rate when its requested rate is
        refused -- so this service is the only reliable way to know what rate
        the incoming PCM actually is.

        Returns:
            ``{"mic_channels", "chunk_size", "audio_format", "sample_rate"}``,
            or None if ros_audio_io is not running on the robot.
        """
        return self._recorder().get_mic_configuration(timeout=timeout)

    def subscribe_doa_angle(
        self,
        callback: Callable[[int], None],
    ) -> Subscription:
        """
        Subscribe to microphone direction-of-arrival on ``doa_angle``.

        The callback receives the estimated sound direction in degrees, as
        reported by the ReSpeaker Mic Array's own tuning interface. Useful for
        turning the head toward whoever is speaking.

        Requires a ReSpeaker Mic Array v2.0; the backend's doa_publisher logs
        an error and publishes nothing if the USB device is absent. It
        publishes on a timer (``DOA_PUBLISH_INTERVAL``, default every 2 s),
        so updates are coarse.

        Returns:
            Subscription (call .unsubscribe() when done).
        """
        return self.ros.subscribe(
            '/doa_angle', 'std_msgs/msg/Int32',
            lambda message: callback(int(message.get('data', 0))), queue_size=1)

    # ==================== IMU METHODS ====================

    def subscribe_imu_raw(
        self,
        callback: Callable[[dict], None],
    ) -> Subscription:
        """
        Subscribe to the camera's IMU on ``/imu`` (``sensor_msgs/Imu``).

        The camera node streams the BMI270 at 100 Hz whenever it runs; there
        is nothing to switch on. One message carries ``linear_acceleration``
        (m/s²) and ``angular_velocity`` (rad/s) in lockstep, with
        ``header.frame_id == "oak_imu_frame"``. Axes follow ROS (REP-103):
        x forward, y left, z up, so a robot at rest reads about +9.8 on z.

        The BMI270 cannot fuse an orientation: ``orientation`` stays the
        identity and ``orientation_covariance[0]`` is -1.

        Args:
            callback: Called with each message as a dict.

        Returns:
            Subscription (call .unsubscribe() when done).
        """
        return self.ros.subscribe('/imu', 'sensor_msgs/msg/Imu', callback, queue_size=64)

    def subscribe_imu(
        self,
        callback: Callable[[dict], None],
        data_type: Union[str, ImuType] = "full",
    ) -> Subscription:
        """
        Subscribe to IMU data from the OAK-D Lite's BMI270 (100 Hz, ``/imu``).

        Args:
            callback: Called with a dict per sample:

                - ``"full"``: the whole ``sensor_msgs/Imu`` message:
                  ``header``, ``linear_acceleration`` and ``angular_velocity``
                  (each ``{"x", "y", "z"}``), plus the unavailable
                  ``orientation`` and the covariances.
                - ``"accelerometer"`` / ``"gyroscope"``: ``header`` and
                  ``vector`` (``{"x", "y", "z"}``) of that sensor.

            data_type: One of "full", "accelerometer", "gyroscope".
                Also accepts ImuType enum members.

        Returns:
            Subscription (call .unsubscribe() when done).

        Examples:
            >>> def on_imu(data):
            ...     accel = data['linear_acceleration']
            ...     gyro = data['angular_velocity']
            ...     print(f"Accel: z={accel['z']:.2f} m/s², Gyro: z={gyro['z']:.2f} rad/s")
            >>> sub = robot.subscribe_imu(on_imu, data_type=ImuType.FULL)
        """
        try:
            kind = ImuType(data_type)
        except ValueError:
            raise ValueError(
                f"data_type must be one of: {[t.value for t in ImuType]}, got {data_type!r}"
            ) from None
        if kind is ImuType.FULL:
            return self.subscribe_imu_raw(callback)

        field_name = ('linear_acceleration' if kind is ImuType.ACCELEROMETER
                      else 'angular_velocity')

        def forward(msg: dict) -> None:
            callback({
                'header': msg.get('header', {}),
                'vector': msg.get(field_name, {}),
            })

        return self.subscribe_imu_raw(forward)

    def set_imu_frequency(self, frequency: int) -> None:
        """
        Not available: the camera node publishes the IMU at a fixed 100 Hz.

        Raises:
            NotImplementedError: always. Take every n-th sample of
                :meth:`subscribe_imu` for a lower rate.
        """
        raise NotImplementedError(
            "The camera node streams the IMU at a fixed 100 Hz; the rate "
            "cannot be set. Skip samples in your callback for a lower rate."
        )

    # ==================== UNIFIED AUDIO OVERRIDES ====================

    @property
    def default_audio_output(self) -> AudioOutput:
        """Default audio output for real robot: ROBOT."""
        return AudioOutput.ROBOT

    def _play_on_robot(
        self,
        data: np.ndarray,
        sample_rate: int = DEFAULT_SAMPLE_RATE,
        block: bool = True,
    ) -> bool:
        """Play audio on the robot's speakers via the /audio_playback topic."""
        self._ensure_connected("play_audio()")
        if self._robot_audio_player is None:
            if not self.is_connected:
                logger.warning("Cannot play audio on the robot: the connection is lost.")
                return False
            self._robot_audio_player = RobotAudioPlayer(self.ros)
        return self._robot_audio_player.play(data, sample_rate, block=block)

    def set_volume(self, percent: float) -> bool:
        """
        Set how loud the robot speaks and plays sounds.

        This is the volume of the robot's loudspeaker, for all programs, and
        it stays when this one has ended. What plays on your computer
        (``AudioOutput.LOCAL``) keeps the volume of your computer.

        Args:
            percent: 0 (silent) to 100 (as loud as it gets).

        Returns:
            True if the volume was changed. False, with the reason in the
            log, if the robot did not change it.

        Raises:
            ValueError: if ``percent`` is not a number from 0 to 100.
            ConnectionError: if the robot is not connected.

        Examples:
            >>> robot.set_volume(40)
            >>> robot.speak("Jetzt bin ich leiser.")
        """
        value = self._check_volume(percent)
        self._ensure_connected("set_volume()")
        reply = self._call_or_warn("/set_volume", {"percent": round(value)}, 5.0)
        if reply is not None and not reply.get("successful"):
            logger.warning("The robot could not change its volume.")
        return reply is not None and bool(reply.get("successful"))

    def stop_audio(self) -> None:
        """
        Silence the robot and this computer: end sounds and speech.

        Drops everything that waits to be played, also what other programs
        sent to the robot. A sound that streams from this computer can go on
        for up to five seconds, because the robot stops only between two
        messages.
        """
        super().stop_audio()
        if not self.is_connected:
            return
        # A new player when there is none: the robot may be speaking.
        player = self._robot_audio_player or RobotAudioPlayer(self.ros)
        player.stop()
        running = set(self._robot_speech)
        if running:
            threading.Thread(target=self._silence_speech, args=(player, running),
                             name="pib3 silence", daemon=True).start()

    def _silence_speech(self, player: RobotAudioPlayer, running: Set[object]) -> None:
        """Silence texts the robot is still preparing.

        It prepares a long text sentence by sentence. Clearing its queue
        does not reach the sentences that come into the queue later.
        """
        deadline = time.monotonic() + 30.0
        while any(call in self._robot_speech for call in running):
            if time.monotonic() > deadline or not self.is_connected:
                return
            time.sleep(0.1)
            player.stop()

    @property
    def default_audio_input(self) -> AudioInput:
        """Default audio input for real robot: ROBOT."""
        return AudioInput.ROBOT

    def _recorder(self) -> RobotAudioRecorder:
        """The recorder of this connection."""
        if self._robot_audio_recorder is None:
            self._robot_audio_recorder = RobotAudioRecorder(self.ros)
        return self._robot_audio_recorder

    def _record_from_robot(
        self,
        duration: float,
        sample_rate: int = DEFAULT_SAMPLE_RATE,
    ) -> Optional[np.ndarray]:
        """Record from the robot's microphone via the /audio_stream topic."""
        self._ensure_connected("record_audio()")
        try:
            return self._recorder().record(duration, sample_rate)
        except (RuntimeError, ConnectionError) as exc:
            logger.warning("No recording from the robot: %s", exc)
            return None

    def speak(
        self,
        text: str,
        output: Optional[AudioOutput] = None,
        voice: Optional[str] = None,
        block: bool = True,
        use_robot_tts: Optional[bool] = None,
        language: str = "de",
    ) -> bool:
        """
        Say a text.

        The robot speaks with its own voice (``/play_audio_from_speech``). If
        it cannot, or for ``output=AudioOutput.LOCAL``, pib3 uses Piper on
        this computer (the ``audio`` extra). Several calls speak one after
        the other.

        Args:
            text: Text to speak.
            output: Playback destination. If None, uses backend default
                (ROBOT for RealRobotBackend).
            voice: One of the robot's voices, ``"F1"`` to ``"F5"`` and
                ``"M1"`` to ``"M5"``, or a Piper voice such as
                ``"en_US-lessac-medium"``.
            block: If True, wait until the text has been spoken. If False,
                return at once and speak in the background.
            use_robot_tts: True: only the robot's own voice, on the robot.
                False: only Piper. None (default): whichever suits
                ``output`` and ``voice``, and the other one if that fails.
            language: Language of the text (e.g. "en", "de"). A Piper voice
                that you name speaks its own.

        Returns:
            True if the text was spoken; with ``block=False`` always True
            (problems go to the log).

        Raises:
            ConnectionError: if the robot shall speak and is not connected.

        Examples:
            >>> robot.speak("Hallo, ich bin pib!")
            >>> robot.speak("Hello!", language="en", voice="M1")
            >>> robot.speak("Moment bitte.", block=False)
        """
        destination = self._resolve_output(output)
        if use_robot_tts or destination is not AudioOutput.LOCAL:
            self._require_ros()
        own_voice = bool(voice and ROBOT_VOICE.fullmatch(voice))

        def on_robot() -> Optional[bool]:
            return self._speak_on_robot(text, language, wait=block,
                                        voice=voice if own_voice else "")

        def with_piper() -> Optional[bool]:
            return self._speak_with_piper(text, destination, voice, language)

        if use_robot_tts:
            ways = [on_robot]
        elif use_robot_tts is False or destination is AudioOutput.LOCAL:
            ways = [with_piper]
        elif destination is AudioOutput.ROBOT and (own_voice or not voice):
            ways = [on_robot, with_piper]
        else:
            # A Piper voice, or one recording that plays on both.
            ways = [with_piper, on_robot]

        def say() -> bool:
            for way in ways:
                spoken = way()
                # Without an answer (None) the robot may be speaking: do not
                # say it twice.
                if spoken is not False:
                    return bool(spoken)
            return False

        return self._speak_in_turn(say, text, block)


# ==================== RLE DECODER HELPER ====================

def rle_decode(rle: dict) -> np.ndarray:
    """
    Decode RLE-encoded segmentation mask to numpy array.

    Decodes the format produced by the robot's on-board ``rle_encode()``:
    a dict with 'runs' (run lengths), 'values' (pixel values per run),
    and 'shape' [height, width].

    Args:
        rle: Dict with 'runs', 'values', and 'shape' keys.

    Returns:
        Mask as numpy array of shape (height, width).

    Examples:
        >>> def on_detection(data):
        ...     if data['type'] == 'segmentation':
        ...         result = data['result']
        ...         if result.get('mode') == 'mask':
        ...             mask = rle_decode(result['mask_rle'])
        ...             print(f"Mask shape: {mask.shape}")
    """
    shape = rle.get("shape", [0, 0])
    runs = rle.get("runs", [])
    values = rle.get("values", [])

    total_pixels = int(shape[0]) * int(shape[1])
    if not runs or not values or total_pixels == 0:
        return np.zeros(shape, dtype=np.uint8)

    pixels = np.repeat(
        np.asarray(values, dtype=np.uint8),
        np.asarray(runs, dtype=np.int64),
    )

    if pixels.size < total_pixels:
        pixels = np.concatenate([
            pixels,
            np.zeros(total_pixels - pixels.size, dtype=np.uint8),
        ])
    elif pixels.size > total_pixels:
        pixels = pixels[:total_pixels]

    return pixels.reshape(shape)
