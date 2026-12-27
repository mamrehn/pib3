"""Abstract base class for robot control backends."""

import difflib
import time
import logging
import math
import threading
from abc import ABC, abstractmethod
from collections.abc import Mapping
from functools import lru_cache
from pathlib import Path
from typing import (
    TYPE_CHECKING, Callable, Dict, FrozenSet, Iterable, List, Literal, Optional, Sequence, Tuple, TypeVar, Union,
)

import numpy as np
import yaml

from .._threads import BackgroundWorker, wait
from ..kinematics import (
    ARM_JOINTS, WEBOTS_MIRRORED_JOINTS, Tool, _way_through_body, forward_kinematics, hand_tool, solve_ik,
)
from ..types import Joint, HandPose, MOTOR_GROUPS
from ..safety import (
    DEFAULT_STOP_KEYS,
    EmergencyStopError,
    KeyboardHook,
    SigintGuard,
    StopButton,
    coerce_keys,
    describe_keys,
    keyboard_hook_problem,
)
from .hints import hint
from .audio import (
    AudioData,
    AudioOutput,
    AudioInput,
    AudioDevice,
    DeviceType,
    LocalAudioPlayer,
    LocalAudioRecorder,
    PiperTTS,
    find_audio_device,
    load_audio_file,
    save_audio_file,
    to_int16,
    list_audio_devices,
    get_default_audio_input_device,
    get_default_audio_output_device,
    piper_voice,
    DEFAULT_SAMPLE_RATE,
)

if TYPE_CHECKING:
    from ..trajectory import Trajectory

logger = logging.getLogger(__name__)

# Type alias for unit parameter
UnitType = Literal["percent", "rad", "deg"]

# Type alias for motor name (accepts both str and Joint enum)
MotorNameType = Union[str, Joint]

# One joint, a group from MOTOR_GROUPS ("left_arm"), or several of these
JointsType = Union[MotorNameType, Iterable[MotorNameType]]

# Positions by joint. To a type checker, a dict with Joint keys is no dict with
# str keys, nor one with either.
PositionsType = Union[Mapping[str, float], Mapping[Joint, float], Mapping[MotorNameType, float]]

# ``with Robot(...) as robot``: robot is what was created. Editors take
# robot.camera and the like from this; not all of them know typing.Self.
_Backend = TypeVar("_Backend", bound="RobotBackend")

# Spellings people actually type. Anything else raises instead of silently
# falling back to percent, which used to turn unit="degree" into a percent
# command without any message.
_UNIT_ALIASES: Dict[str, UnitType] = {
    "percent": "percent", "%": "percent", "pct": "percent",
    "deg": "deg", "degree": "deg", "degrees": "deg", "°": "deg",
    "rad": "rad", "radian": "rad", "radians": "rad",
}


def normalize_unit(unit: str) -> UnitType:
    """Return ``"percent"``, ``"deg"`` or ``"rad"`` for any accepted spelling.

    Raises:
        ValueError: for an unknown unit, naming the accepted ones.
    """
    key = unit.strip().lower() if isinstance(unit, str) else unit
    try:
        return _UNIT_ALIASES[key]
    except (KeyError, TypeError):
        raise ValueError(
            f"Unknown unit {unit!r}. Use unit=\"percent\" (0-100), "
            f"unit=\"deg\" (degrees) or unit=\"rad\" (radians)."
        ) from None


def resolve_joint_name(name: "MotorNameType", known: Sequence[str]) -> str:
    """Map a joint argument to its motor name, or raise with a suggestion.

    Accepts the ``Joint`` enum, the motor name (``"elbow_left"``) and the enum
    member name in any case (``"ELBOW_LEFT"``, ``"turn_head"``,
    ``"index_left"``). A typo used to be reported as "joint is not
    calibrated", or it failed without any message on the ROS path.
    """
    if isinstance(name, Joint):
        return name.value
    if not isinstance(name, str):
        raise TypeError(
            f"Joint must be a Joint (e.g. Joint.ELBOW_LEFT) or a motor name "
            f"string, got {type(name).__name__}: {name!r}"
        )
    text = name.strip()
    if text in known:
        return text
    member = Joint.__members__.get(text.upper())
    if member is not None:
        return member.value
    lower = text.lower()
    if lower in known:
        return lower
    if lower in MOTOR_GROUPS:
        raise ValueError(
            f"{name!r} is a group of joints, and a single one is needed here. Calls for several "
            f"joints take groups: set_joints({{{lower!r}: 50}}), get_joints({lower!r})."
        )
    candidates = [*known, *(m.lower() for m in Joint.__members__), *MOTOR_GROUPS]
    close = difflib.get_close_matches(lower, candidates, n=1, cutoff=0.6)
    tip = f" Did you mean {close[0]!r}?" if close else ""
    raise ValueError(
        f"Unknown joint {name!r}.{tip} Use the Joint enum for autocomplete, "
        f"e.g. Joint.ELBOW_LEFT."
    )


def _check_number(what: str, value) -> float:
    """A finite real number, or a TypeError/ValueError that names ``what``."""
    if isinstance(value, bool) or not isinstance(value, (int, float, np.integer, np.floating)):
        raise TypeError(f"{what}: expected a number, got {type(value).__name__}: {value!r}")
    value = float(value)
    if not math.isfinite(value):
        raise ValueError(f"{what}: {value} is not a finite number")
    return value


@lru_cache(maxsize=None)
def load_joint_limits(filename: str) -> Dict[str, Dict[str, float]]:
    """
    Load joint limits from a YAML config file (memoized per filename).

    Args:
        filename: Name of the limits file (e.g., "joint_limits_robot.yaml").

    Returns:
        Dict mapping joint names to their min/max limits.
    """
    config_path = Path(__file__).parent.parent / "resources" / filename
    if not config_path.exists():
        logger.warning(f"Joint limits config not found: {config_path}")
        return {}

    with open(config_path, encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}

    return data.get("joints") or {}


def clear_joint_limits_cache() -> None:
    """Clear the joint limits cache. Useful after calibration."""
    load_joint_limits.cache_clear()


def get_joint_limits() -> Dict[str, Dict[str, float]]:
    """
    Get default joint limits (for backward compatibility).

    Deprecated: Use load_joint_limits() with specific filename instead.
    """
    return load_joint_limits("joint_limits_webots.yaml")


class RobotBackend(ABC):
    """
    Abstract base class for robot control backends.

    Provides a unified interface for controlling the PIB robot through
    different backends (Webots simulation, real robot).

    Position values use percentage (0-100%) by default, which maps to the
    joint's calibrated range:
    - 0% = calibrated minimum angle
    - 100% = calibrated maximum angle

    Use unit="deg" for degrees or unit="rad" for radians.

    Implementations:
        - WebotsBackend: Webots simulator
        - RealRobotBackend: Real robot via rosbridge

    Examples:
        >>> from pib3 import Joint
        >>> with backend as robot:
        ...     # Set a single joint (percentage: 0%=min, 100%=max of calibrated range)
        ...     robot.set_joint(Joint.ELBOW_LEFT, 0.0)    # 0% = min angle
        ...     robot.set_joint(Joint.ELBOW_LEFT, 50.0)   # 50% = middle of range
        ...     robot.set_joint(Joint.ELBOW_LEFT, 100.0)  # 100% = max angle
        ...
        ...     # Use degrees directly
        ...     robot.set_joint(Joint.ELBOW_LEFT, -30.0, unit="deg")  # -30 degrees
        ...     angle_deg = robot.get_joint(Joint.ELBOW_LEFT, unit="deg")
        ...
        ...     # Use radians if needed
        ...     robot.set_joint(Joint.ELBOW_LEFT, 0.5, unit="rad")
        ...     angle_rad = robot.get_joint(Joint.ELBOW_LEFT, unit="rad")
        ...
        ...     # Save and restore pose (in percentage)
        ...     saved_pose = robot.get_joints()
        ...     robot.set_joints(saved_pose)
        ...
        ...     # Fire-and-forget (don't wait for completion)
        ...     robot.set_joint(Joint.ELBOW_LEFT, 50.0, async_=True)
    """

    # Motor names available on PIB robot
    MOTOR_NAMES: List[str] = [
        "turn_head_motor", "tilt_forward_motor",
        "shoulder_vertical_left", "shoulder_horizontal_left",
        "upper_arm_left_rotation", "elbow_left",
        "lower_arm_left_rotation", "wrist_left",
        "thumb_left_opposition", "thumb_left_stretch",
        "index_left_stretch", "middle_left_stretch",
        "ring_left_stretch", "pinky_left_stretch",
        "shoulder_vertical_right", "shoulder_horizontal_right",
        "upper_arm_right_rotation", "elbow_right",
        "lower_arm_right_rotation", "wrist_right",
        "thumb_right_opposition", "thumb_right_stretch",
        "index_right_stretch", "middle_right_stretch",
        "ring_right_stretch", "pinky_right_stretch",
    ]

    # Default tolerance for verification (radians)
    DEFAULT_VERIFY_TOLERANCE = 0.05  # ~2.9 degrees
    # Default tolerance for verification (percentage of joint range)
    DEFAULT_VERIFY_TOLERANCE_PERCENT = 2.0  # 2%
    # Default tolerance for verification (degrees)
    DEFAULT_VERIFY_TOLERANCE_DEG = 3.0  # 3 degrees

    # Speed (deg/s) used by go_home() when the caller passes none. None means
    # "backend default". Homing is the one motion that starts from a *fully
    # unknown* pose, so backends whose joints can hang loose at power-on
    # override this with a conservative value (see RealRobotBackend).
    DEFAULT_HOME_SPEED: Optional[float] = None

    # Rest pose that go_home() drives to, in radians per motor; motors not
    # listed go to 0 rad. pib's arms point sideways at 0 rad, so each robot
    # needs its own values: Webots lists them here, the real robot
    # is asked for its rest pose (see _home_pose).
    HOME_POSE_RAD: Dict[str, float] = {}

    # Speed (deg/s) for every motion command that passes no ``speed``. None
    # means "backend native". A fixed default keeps a call's speed independent
    # of what ran before it (an earlier go_home() used to leave every later
    # move at the slow homing speed). Change it per object via
    # ``robot.default_speed``.
    DEFAULT_SPEED: Optional[float] = None

    # Speed (deg/s) at which run_trajectory() moves to the first waypoint
    # before it streams the rest. Without this approach the arm would still be
    # on its way to the start while the drawing is already being streamed.
    DEFAULT_APPROACH_SPEED: float = 30.0

    # Emergency-stop defaults, armed by the first motion command (see
    # _arm_safety). A program that only reads the camera never arms them.
    ESTOP_KEYS_DEFAULT: Union[bool, Sequence[str]] = False
    ESTOP_BUTTON_DEFAULT: Union[bool, str] = False
    STOP_ON_CTRL_C: bool = True

    # Stability / race-avoidance knobs for position verification and sensor reads
    STABILITY_CONSECUTIVE_READS = 2
    STABILITY_THRESHOLD_RAD = 1e-4
    VERIFY_CONSECUTIVE_READS = 2
    # Minimum delay before accepting the first "within tolerance" poll —
    # avoids returning success before the motor has begun moving.
    VERIFY_MIN_SETTLE_SECONDS = 0.05

    # Joint limits file for this backend (override in subclasses)
    # - "joint_limits_webots.yaml" for simulation (Webots)
    # - "joint_limits_robot.yaml" for real robot
    JOINT_LIMITS_FILE: str = "joint_limits_webots.yaml"

    # Whose angles this robot's motors count, as in Trajectory.coordinate_frame:
    # "webots" in the simulation, "robot" on the real one.
    MOTOR_FRAME: str = "webots"

    def __init__(self):
        # Networking (host/port) is a concern of networked backends only —
        # see RealRobotBackend. Simulation backends (WebotsBackend) have no
        # remote endpoint and must not pretend to.

        # Emergency stop: a latch, an Event so waits wake up at once, and a
        # lock that serialises "check latch + send command" against the
        # freeze, so no command slips out after stop() has frozen the motors.
        self._stopped = False
        self._stop_reason: Optional[str] = None
        self._stop_event = threading.Event()
        self._command_lock = threading.RLock()
        self._estop_token = id(self)
        self._estop_keys: Tuple[str, ...] = ()
        self._stop_button: Optional[StopButton] = None
        self._estop_keys_setting: Union[bool, Sequence[str]] = self.ESTOP_KEYS_DEFAULT
        self._estop_button_setting: Union[bool, str] = self.ESTOP_BUTTON_DEFAULT
        self._estop_keys_ok = True
        # Armed once this program sends its first motion command. Until then
        # the program is a pure observer: no keys, and Ctrl+C or a crash does
        # not freeze motors that another program may be driving.
        self._estop_armed = False
        self._default_speed: Optional[float] = self.DEFAULT_SPEED

        # Audio. Output and input: None = the backend's default.
        self._audio_output: Optional[AudioOutput] = None
        self._audio_input: Optional[AudioInput] = None
        self._local_player: Optional[LocalAudioPlayer] = None
        self._local_recorder: Optional[LocalAudioRecorder] = None
        self._tts: Dict[str, PiperTTS] = {}            # voice name -> engine
        # speak() calls run one after the other, also those with block=False.
        self._speech = BackgroundWorker("pib3 speech")
        self._local_volume = 1.0                       # what plays on this computer

        # Device selection (None = system default)
        self._output_device: Optional[AudioDevice] = None
        self._input_device: Optional[AudioDevice] = None

    def _get_joint_limits(self) -> Dict[str, Dict[str, float]]:
        """Get joint limits for this backend."""
        return load_joint_limits(self.JOINT_LIMITS_FILE)

    # --- Unit Conversion Methods ---

    def _percent_to_radians(self, motor_name: str, percent: float) -> float:
        """
        Convert percentage (0-100) to radians using calibrated joint limits.

        The percentage maps linearly to the joint's calibrated range:
        - 0% = calibrated min angle
        - 100% = calibrated max angle

        Args:
            motor_name: Name of the motor.
            percent: Position as percentage (0 = min, 100 = max).

        Returns:
            Position in radians.

        Raises:
            ValueError: If joint limits are not calibrated.
        """
        limits = self._get_joint_limits().get(motor_name)
        if limits is None:
            raise ValueError(
                f"No limits configured for joint '{motor_name}' in {self.JOINT_LIMITS_FILE}. "
                f"Run calibration or use unit='rad' or unit='deg'."
            )

        min_rad = limits.get("min")
        max_rad = limits.get("max")

        if min_rad is None or max_rad is None:
            raise ValueError(
                f"Joint '{motor_name}' is not calibrated (min={min_rad}, max={max_rad}). "
                f"Run: python -m pib3.tools.calibrate_joints --joints {motor_name}"
            )

        # Values outside 0-100% are clamped (with a hint) by set_joints.
        # Linear interpolation: 0% -> min, 100% -> max
        radians = min_rad + (percent / 100.0) * (max_rad - min_rad)
        return radians

    def _radians_to_percent(self, motor_name: str, radians: float) -> float:
        """
        Convert radians to percentage (0-100) using calibrated joint limits.

        The percentage maps linearly from the joint's calibrated range:
        - calibrated min = 0%
        - calibrated max = 100%

        Args:
            motor_name: Name of the motor.
            radians: Position in radians.

        Returns:
            Position as percentage (0 = min, 100 = max).

        Raises:
            ValueError: If joint limits are not calibrated.
        """
        limits = self._get_joint_limits().get(motor_name)
        if limits is None:
            raise ValueError(
                f"No limits configured for joint '{motor_name}' in {self.JOINT_LIMITS_FILE}. "
                f"Run calibration or use unit='rad' or unit='deg'."
            )

        min_rad = limits.get("min")
        max_rad = limits.get("max")

        if min_rad is None or max_rad is None:
            raise ValueError(
                f"Joint '{motor_name}' is not calibrated (min={min_rad}, max={max_rad}). "
                f"Run: python -m pib3.tools.calibrate_joints --joints {motor_name}"
            )

        # Avoid division by zero
        range_rad = max_rad - min_rad
        if abs(range_rad) < 1e-9:
            return 0.0

        # Linear interpolation: min -> 0%, max -> 100%
        percent = ((radians - min_rad) / range_rad) * 100.0

        return percent

    @abstractmethod
    def _to_backend_format(self, radians: np.ndarray) -> np.ndarray:
        """Convert canonical radians to backend-specific format."""
        ...

    @abstractmethod
    def _from_backend_format(self, values: np.ndarray) -> np.ndarray:
        """Convert backend-specific format to canonical radians."""
        ...

    @abstractmethod
    def connect(self) -> None:
        """
        Connect to the robot or the simulation.

        ``with`` does this, and disconnects at the end of the block, also
        after an error. Does nothing if this object is connected already.

        Raises:
            ConnectionError: if the robot cannot be reached; the message says
                what to check.
            ImportError: for Webots, if Webots did not start this program.

        Examples:
            >>> with Robot(host="172.26.34.149") as robot:
            ...     robot.set_joint(Joint.ELBOW_LEFT, 50.0)
            >>>
            >>> robot = Robot(host="172.26.34.149")    # without "with"
            >>> robot.connect()
            >>> robot.set_joint(Joint.ELBOW_LEFT, 50.0)
            >>> robot.disconnect()
        """
        ...

    @abstractmethod
    def disconnect(self) -> None:
        """
        End the connection.

        Waits up to 5 seconds for what pib is still saying or playing
        (``block=False``). Safe to call more than once.
        """
        ...

    @property
    @abstractmethod
    def is_connected(self) -> bool:
        """Whether this object is connected."""
        ...

    def __enter__(self: _Backend) -> _Backend:
        """Context manager entry - connect to backend."""
        self.connect()
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        """Context manager exit: freeze the motors if the program crashed, then disconnect.

        The servo bricklets run every move on their own. Without the freeze,
        a crash or Ctrl+C in the middle of a slow move would leave the arm
        travelling to its old target after the program had already ended.
        A normal exit (or ``sys.exit()``) lets the last commands and the last
        words finish; the emergency stop works until then.
        """
        crashed = exc_type is not None and not issubclass(exc_type, SystemExit)
        try:
            if crashed and self._estop_armed and self.is_connected:
                try:
                    self._halt_motion()
                except Exception as exc:  # never mask the user's exception
                    logger.error("Could not freeze the motors: %s", exc)
                if not self._stopped:
                    logger.warning(
                        "Your program ended with %s while the robot was "
                        "connected; pib3 froze the motors where they are.",
                        exc_type.__name__,
                    )
            if crashed:
                self._drop_audio()
        finally:
            try:
                self.disconnect()
            finally:
                self._deactivate_safety()

    #: What to write in a program that forgot to connect.
    CONNECT_EXAMPLE = "robot.connect()"

    def _ensure_connected(self, action: str) -> None:
        """Raise if the program never connected: the call could only do nothing."""
        if not self.is_connected:
            raise ConnectionError(
                f"{action} needs a connection, and connect() was not called. "
                f"Use {self.CONNECT_EXAMPLE}."
            )

    def sleep(self, seconds: float) -> bool:
        """
        Wait, like ``time.sleep()``, but in a way that suits a robot.

        In Webots the simulation goes on meanwhile; ``time.sleep()`` would
        freeze it. An emergency stop ends the wait at once.

        Args:
            seconds: How long to wait; in Webots simulated time.

        Returns:
            True after the full time; False if the emergency stop is active
            or Webots ended the simulation.

        Examples:
            >>> robot.set_joint(Joint.TURN_HEAD, 80.0)
            >>> robot.sleep(2.0)              # look there for two seconds
            >>> robot.set_joint(Joint.TURN_HEAD, 50.0)
        """
        seconds = _check_number("seconds", seconds)
        if self._stopped:
            # Stopped already: let the time pass, so that a loop does not spin.
            time.sleep(max(0.0, seconds))
            return False
        return not wait(self._stop_event, seconds)

    def _clock(self) -> float:
        """Seconds on the clock that motion runs on (Webots: simulated time)."""
        return time.monotonic()

    # --- Argument helpers ---

    def _resolve_joint_name(self, name: MotorNameType) -> str:
        """Canonical motor name for ``name``; raises with a suggestion on typos."""
        return resolve_joint_name(name, self.MOTOR_NAMES)

    def _resolve_joint_names(self, joints: JointsType) -> List[str]:
        """Motor names of a joint, of a group such as "left_arm", or of several."""
        names: List[str] = []
        for joint in [joints] if isinstance(joints, str) else joints:
            group = MOTOR_GROUPS.get(joint.strip().lower()) if isinstance(joint, str) else None
            for name in group or [self._resolve_joint_name(joint)]:
                if name not in names:
                    names.append(name)
        return names

    def _to_radians(self, name: str, value: float, unit: str) -> float:
        if unit == "percent":
            return self._percent_to_radians(name, value)
        if unit == "deg":
            return math.radians(value)
        return float(value)

    def _from_radians(self, name: str, radians: float, unit: str) -> float:
        if unit == "percent":
            return self._radians_to_percent(name, radians)
        if unit == "deg":
            return math.degrees(radians)
        return float(radians)

    @staticmethod
    def _validate_speed(speed) -> float:
        value = _check_number("speed", speed)
        if value <= 0:
            # 0 would mean "no limit" (full speed) to the servo bricklets.
            # Nobody who types speed=0 wants that.
            raise ValueError(
                f"speed must be a positive number of degrees per second "
                f"(e.g. speed=60), got {speed!r}."
            )
        return value

    @staticmethod
    def _centidegrees_per_second(speed: Optional[float]) -> Optional[int]:
        """``speed`` in the servo bricklets' unit; never 0, which means full speed to them."""
        return None if speed is None else max(1, round(speed * 100))

    @property
    def default_speed(self) -> Optional[float]:
        """Speed in deg/s for motion commands that pass no ``speed``.

        Set it once to slow down a whole program, e.g. for a first run on the
        real robot::

            robot.default_speed = 45
        """
        return self._default_speed

    @default_speed.setter
    def default_speed(self, value: Optional[float]) -> None:
        self._default_speed = None if value is None else self._validate_speed(value)

    def _resolve_speed(self, speed: Optional[float]) -> Optional[float]:
        if speed is None:
            return self._default_speed
        return self._validate_speed(speed)

    def _limits_for(self, name: str) -> Optional[Tuple[float, float]]:
        lim = self._get_joint_limits().get(name) or {}
        lo, hi = lim.get("min"), lim.get("max")
        if lo is None or hi is None:
            return None
        return (min(lo, hi), max(lo, hi))

    def _clamp_to_limits(
        self,
        positions_radians: Dict[str, float],
        requested: Optional[Dict[str, float]] = None,
        unit: str = "rad",
    ) -> Tuple[Dict[str, float], List[str]]:
        """Clamp targets into the joint limits; hint once per joint.

        A servo driven against its mechanical stop stalls, draws current and
        heats up. The Tinkerforge bricklet itself allows +-90 deg on every
        channel, so the elbow (limit -45 deg) is not protected by hardware.
        """
        out: Dict[str, float] = {}
        clamped: List[str] = []
        for name, rad in positions_radians.items():
            bounds = self._limits_for(name)
            if bounds is not None:
                lo, hi = bounds
                if rad < lo - 1e-9 or rad > hi + 1e-9:
                    clamped.append(name)
                    shown = requested.get(name, rad) if requested else rad
                    lo_u = self._from_radians(name, lo, unit)
                    hi_u = self._from_radians(name, hi, unit)
                    lo_u, hi_u = min(lo_u, hi_u), max(lo_u, hi_u)
                    sym = {"percent": " %", "deg": " deg", "rad": " rad"}[unit]
                    hint(
                        f"clamp-{name}",
                        f"{name}: {shown:g}{sym} is outside the allowed range "
                        f"{lo_u:g} .. {hi_u:g}{sym}. pib3 moved the joint to the "
                        f"limit instead, and a blocking call returns False.",
                    )
                    rad = min(max(rad, lo), hi)
            out[name] = rad
        return out, clamped

    # --- Unified Audio Playback Methods ---

    @property
    def default_audio_output(self) -> AudioOutput:
        """
        Get the default audio output destination for this backend.

        Override in subclasses:
        - RealRobotBackend: ROBOT
        - WebotsBackend: LOCAL
        """
        return AudioOutput.LOCAL

    def set_audio_output(self, output: Union[AudioOutput, str, None]) -> None:
        """
        Set where this robot object plays audio when a call does not say.

        Args:
            output: AudioOutput.LOCAL, AudioOutput.ROBOT or
                AudioOutput.LOCAL_AND_ROBOT; None = the backend's default.

        Examples:
            >>> robot.set_audio_output(AudioOutput.LOCAL)
            >>> robot.speak("Hallo")  # on this computer
        """
        self._audio_output = None if output is None else self._coerce_output(output)

    def set_volume(self, percent: float) -> bool:
        """
        Set how loud pib speaks and plays sounds.

        On the real robot this is the volume of its loudspeaker, for all
        programs, and it stays when this one has ended. In Webots it applies
        to what this program plays on your computer.

        Args:
            percent: 0 (silent) to 100 (as loud as it gets).

        Returns:
            True if the volume was changed. False, with the reason in the
            log, if the robot did not change it.

        Raises:
            ValueError: if ``percent`` is not a number from 0 to 100.

        Examples:
            >>> robot.set_volume(40)
            >>> robot.speak("Jetzt bin ich leiser.")
        """
        self._local_volume = self._check_volume(percent) / 100
        return True

    @staticmethod
    def _check_volume(percent: float) -> float:
        try:
            value = float(percent)
        except (TypeError, ValueError):
            value = math.nan
        if isinstance(percent, bool) or not 0 <= value <= 100:
            raise ValueError(f"The volume goes from 0 to 100, got {percent!r}.")
        return value

    @staticmethod
    def _coerce_output(output: Union[AudioOutput, str]) -> AudioOutput:
        try:
            return AudioOutput(output)
        except ValueError:
            raise ValueError(
                f"Unknown audio output {output!r}. Use AudioOutput.LOCAL, "
                f"AudioOutput.ROBOT or AudioOutput.LOCAL_AND_ROBOT."
            ) from None

    def _resolve_output(self, output: Union[AudioOutput, str, None]) -> AudioOutput:
        """Where to play: the argument, set_audio_output(), or the default."""
        chosen = (self._audio_output or self.default_audio_output if output is None
                  else self._coerce_output(output))
        return AudioOutput.LOCAL if self._is_webots() else chosen

    def _get_local_player(self) -> Optional[LocalAudioPlayer]:
        """This computer's player, or None (and a log entry) if it cannot play."""
        if self._local_player is None:
            try:
                self._local_player = LocalAudioPlayer(device=self._output_device)
            except (ImportError, ValueError) as exc:
                logger.warning("This computer cannot play audio: %s", exc)
        return self._local_player

    def _get_local_recorder(self) -> Optional[LocalAudioRecorder]:
        """This computer's recorder, or None (and a log entry) if it cannot record."""
        if self._local_recorder is None:
            try:
                self._local_recorder = LocalAudioRecorder(device=self._input_device)
            except (ImportError, ValueError) as exc:
                logger.warning("This computer cannot record audio: %s", exc)
        return self._local_recorder

    def _get_tts(self, voice: str) -> PiperTTS:
        """The engine for a voice. Kept, because loading a voice takes seconds."""
        if voice not in self._tts:
            self._tts[voice] = PiperTTS(voice)
        return self._tts[voice]

    def _play_on_local(
        self,
        data: np.ndarray,
        sample_rate: int = DEFAULT_SAMPLE_RATE,
        block: bool = True,
    ) -> bool:
        """Play audio on this computer."""
        player = self._get_local_player()
        if self._local_volume < 1:
            data = np.round(data * self._local_volume).astype(np.int16)
        if player is None or not player.play(data, sample_rate, block=False):
            return False
        if block:
            try:
                self._wait_for(player.finished)
            except BaseException:
                player.stop()
                raise
        return True

    def _wait_for(self, event: threading.Event) -> None:
        """Wait until something has been said or played."""
        wait(event)

    def _play_on_robot(
        self,
        data: np.ndarray,
        sample_rate: int = DEFAULT_SAMPLE_RATE,
        block: bool = True,
    ) -> bool:
        """
        Play audio on robot speakers.

        Override in RealRobotBackend to send via /audio_playback topic.
        Base implementation returns False (not supported).
        """
        logger.warning("Robot audio playback not supported in this backend")
        return False

    def _is_webots(self) -> bool:
        """
        Check if this is a Webots backend.

        Used to determine if ROBOT should be treated as LOCAL.
        """
        return False

    def play_audio(
        self,
        data: AudioData,
        sample_rate: int = DEFAULT_SAMPLE_RATE,
        output: Optional[AudioOutput] = None,
        block: bool = True,
    ) -> bool:
        """
        Play audio data.

        Args:
            data: The samples: an int16 array, floats from -1.0 to 1.0, a
                list, or bytes (see :func:`pib3.backends.audio.to_int16`).
            sample_rate: Their sample rate in Hz (default: 16000).
            output: Playback destination (LOCAL, ROBOT, LOCAL_AND_ROBOT).
                    If None, uses default for this backend.
            block: If True, wait for playback to complete.

        Returns:
            True if playback succeeded (on at least one output).

        Examples:
            >>> robot.play_audio(audio_data, output=AudioOutput.LOCAL)
            >>> robot.play_audio(audio_data, output=AudioOutput.ROBOT)
            >>> robot.play_audio(audio_data, output=AudioOutput.LOCAL_AND_ROBOT)
        """
        audio = to_int16(data)
        destination = self._resolve_output(output)
        if destination is AudioOutput.LOCAL:
            return self._play_on_local(audio, sample_rate, block=block)
        if destination is AudioOutput.ROBOT:
            return self._play_on_robot(audio, sample_rate, block=block)
        # Both: the robot first, because its audio still has to travel.
        on_robot = self._play_on_robot(audio, sample_rate, block=False)
        return self._play_on_local(audio, sample_rate, block=block) or on_robot

    def play_file(
        self,
        filepath: Union[str, Path],
        output: Optional[AudioOutput] = None,
        block: bool = True,
    ) -> bool:
        """
        Play a WAV file of this computer.

        Args:
            filepath: Path to the WAV file (8 to 32 bit, any sample rate).
            output: Playback destination (LOCAL, ROBOT, LOCAL_AND_ROBOT).
                    If None, uses default for this backend.
            block: If True, wait for playback to complete.

        Returns:
            True if playback succeeded. False, with the reason in the log, if
            the file cannot be read or played.

        Examples:
            >>> robot.play_file("sound.wav", output=AudioOutput.ROBOT)
        """
        try:
            audio, sample_rate = load_audio_file(filepath)
        except (OSError, ValueError) as exc:
            logger.error("Cannot play %s: %s", filepath, exc)
            return False
        return self.play_audio(audio, sample_rate, output=output, block=block)

    def stop_audio(self) -> None:
        """
        Silence: end what is playing, and drop speech and sounds that wait.

        The emergency stop does not do this; it only concerns the motors.
        """
        self._speech.clear()
        if self._local_player is not None:
            self._local_player.stop()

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

        In Webots, Piper speaks on this computer. The real robot has a voice
        of its own, see
        :meth:`RealRobotBackend.speak() <pib3.backends.robot.RealRobotBackend.speak>`.
        Several calls speak one after the other.

        Args:
            text: Text to speak.
            output: Playback destination (LOCAL, ROBOT, LOCAL_AND_ROBOT).
                    If None, uses default for this backend.
            voice: A Piper voice such as ``"en_US-lessac-medium"``. Without
                one, or with the name of a voice of the real robot, ``language``
                decides.
            block: If True, wait until the text has been spoken. If False,
                return at once and speak in the background.
            use_robot_tts: Means something only on the real robot.
            language: Language of the text, ``"de"`` or ``"en"``. For others
                name a ``voice``.

        Returns:
            True if speech was played successfully; with ``block=False``
            always True (problems go to the log).

        Examples:
            >>> robot.speak("Hallo, ich bin pib!")
            >>> robot.speak("Hello world!", language="en")
            >>> robot.speak("Hello world!", voice="en_US-lessac-medium")
        """
        destination = self._resolve_output(output)
        return self._speak_in_turn(
            lambda: self._speak_with_piper(text, destination, voice, language), text, block)

    def _speak_in_turn(self, job: Callable[[], bool], text: str, block: bool) -> bool:
        """Run ``job`` after the speech that was asked for earlier."""
        if not text.strip():
            return True
        result: List[bool] = []
        done = self._speech.submit(lambda: result.append(job()))
        if not block:
            return True
        try:
            self._wait_for(done)
        except KeyboardInterrupt:
            self.stop_audio()
            raise
        return bool(result and result[0])

    def _speak_with_piper(self, text: str, output: AudioOutput,
                          voice: Optional[str] = None, language: str = "de") -> bool:
        """Speak with Piper on this computer and play it on ``output``."""
        try:
            tts = self._get_tts(piper_voice(voice, language))
            rate = tts.sample_rate               # the voice's own, best quality
            audio = tts.synthesize(text, sample_rate=rate)
        except Exception as exc:
            logger.error("Cannot speak: %s", exc)
            return False
        return self.play_audio(audio, rate, output=output)

    def _finish_audio(self, timeout: float = 5.0) -> None:
        """Before a disconnect: let what was started with ``block=False`` get out."""
        deadline = time.monotonic() + timeout
        done = self._speech.finish(timeout)
        if done and self._local_player is not None:
            done = wait(self._local_player.finished, deadline - time.monotonic())
        if not done:
            dropped = self._speech.clear()
            logger.warning(
                "The program ended while pib was still speaking or playing a sound%s. "
                "Use block=True to wait for it.",
                f"; {dropped} texts were not said" if dropped else "")

    def _drop_audio(self) -> None:
        """Forget what this program still wanted to say or play, and do not wait."""
        self._speech.clear()
        self._speech = BackgroundWorker("pib3 speech")     # leaves the current text behind
        if self._local_player is not None:
            self._local_player.stop()

    # --- Audio Device Selection Methods ---

    def get_audio_output_devices(self) -> List[AudioDevice]:
        """
        List this computer's speakers.

        Returns:
            List of AudioDevice objects that support output.

        Examples:
            >>> for device in robot.get_audio_output_devices():
            ...     print(device)
        """
        return list_audio_devices(input=False, output=True)

    def get_audio_input_devices(self) -> List[AudioDevice]:
        """
        List this computer's microphones.

        Returns:
            List of AudioDevice objects that support input.

        Examples:
            >>> for device in robot.get_audio_input_devices():
            ...     print(device)
        """
        return list_audio_devices(input=True, output=False)

    def set_audio_output_device(self, device: Optional[DeviceType]) -> None:
        """
        Set the speaker for local playback.

        Args:
            device: Device index (int), name substring (str), AudioDevice object,
                    or None to use system default.

        Raises:
            ValueError: if there is no such device, naming those that exist.
            ImportError: if this computer cannot play audio.

        Examples:
            >>> devices = robot.get_audio_output_devices()
            >>> robot.set_audio_output_device(devices[0])  # Use first device
            >>> robot.set_audio_output_device("Speakers")  # Search by name
            >>> robot.set_audio_output_device(0)           # Use by index
            >>> robot.set_audio_output_device(None)        # Use system default
        """
        self._output_device = None if device is None else find_audio_device(device, "output")
        if self._local_player is not None:
            self._local_player.set_device(self._output_device)

    def set_audio_input_device(self, device: Optional[DeviceType]) -> None:
        """
        Set the microphone for local recording.

        Args:
            device: Device index (int), name substring (str), AudioDevice object,
                    or None to use system default.

        Raises:
            ValueError: if there is no such device, naming those that exist.
            ImportError: if this computer cannot record audio.

        Examples:
            >>> devices = robot.get_audio_input_devices()
            >>> robot.set_audio_input_device(devices[0])  # Use first device
            >>> robot.set_audio_input_device("Microphone")  # Search by name
            >>> robot.set_audio_input_device(0)            # Use by index
            >>> robot.set_audio_input_device(None)         # Use system default
        """
        self._input_device = None if device is None else find_audio_device(device, "input")
        if self._local_recorder is not None:
            self._local_recorder.set_device(self._input_device)

    def get_current_audio_output_device(self) -> Optional[AudioDevice]:
        """The speaker for local playback: the chosen one or the system's default."""
        return self._output_device or get_default_audio_output_device()

    def get_current_audio_input_device(self) -> Optional[AudioDevice]:
        """The microphone for local recording: the chosen one or the system's default."""
        return self._input_device or get_default_audio_input_device()

    # --- Unified Audio Recording Methods ---

    @property
    def default_audio_input(self) -> AudioInput:
        """
        Get the default audio input source for this backend.

        Override in subclasses:
        - RealRobotBackend: ROBOT
        - WebotsBackend: LOCAL
        """
        return AudioInput.LOCAL

    def set_audio_input(self, input_source: Union[AudioInput, str, None]) -> None:
        """
        Set which microphone to record from when a call does not say.

        Args:
            input_source: AudioInput.LOCAL or AudioInput.ROBOT; None = the
                backend's default.

        Examples:
            >>> robot.set_audio_input(AudioInput.LOCAL)
            >>> audio = robot.record_audio(duration=5.0)  # this computer's microphone
        """
        self._audio_input = None if input_source is None else self._coerce_input(input_source)

    @staticmethod
    def _coerce_input(input_source: Union[AudioInput, str]) -> AudioInput:
        try:
            return AudioInput(input_source)
        except ValueError:
            raise TypeError(
                f"input_source must be AudioInput.LOCAL or AudioInput.ROBOT, "
                f"got {input_source!r}."
            ) from None

    def _record_from_local(
        self,
        duration: float,
        sample_rate: int = DEFAULT_SAMPLE_RATE,
    ) -> Optional[np.ndarray]:
        """Record from this computer's microphone."""
        recorder = self._get_local_recorder()
        if recorder is None:
            return None
        try:
            return recorder.record(duration, sample_rate)
        except Exception as e:
            logger.warning("Cannot record on this computer: %s", e)
            return None

    def _record_from_robot(
        self,
        duration: float,
        sample_rate: int = DEFAULT_SAMPLE_RATE,
    ) -> Optional[np.ndarray]:
        """
        Record audio from robot microphone.

        Override in RealRobotBackend to receive via /audio_stream topic.
        Base implementation returns None (not supported).
        """
        logger.warning("Robot audio recording not supported in this backend")
        return None

    def record_audio(
        self,
        duration: float,
        sample_rate: int = DEFAULT_SAMPLE_RATE,
        input_source: Optional[AudioInput] = None,
    ) -> Optional[np.ndarray]:
        """
        Record audio for a specified duration.

        Args:
            duration: Recording duration in seconds.
            sample_rate: Sample rate in Hz (default: 16000).
            input_source: Recording source (LOCAL or ROBOT).
                         If None, uses default for this backend.

        Returns:
            Audio data as numpy array of int16 samples, or None if failed.
            The returned array is compatible with play_audio() and save_audio_file().

        Examples:
            >>> # Record from this computer's microphone
            >>> audio = robot.record_audio(duration=5.0, input_source=AudioInput.LOCAL)
            >>>
            >>> # Record from robot microphone
            >>> audio = robot.record_audio(duration=5.0, input_source=AudioInput.ROBOT)
            >>>
            >>> # Play back the recording
            >>> robot.play_audio(audio)
            >>>
            >>> # Save to file
            >>> pib3.save_audio_file("recording.wav", audio)
        """
        duration = _check_number("duration", duration)
        if duration <= 0:
            raise ValueError(f"duration must be a positive number of seconds, got {duration}")
        source = (self._audio_input or self.default_audio_input if input_source is None
                  else self._coerce_input(input_source))
        if source is AudioInput.ROBOT and not self._is_webots():
            return self._record_from_robot(duration, sample_rate)
        return self._record_from_local(duration, sample_rate)

    def record_to_file(
        self,
        filepath: Union[str, Path],
        duration: float,
        sample_rate: int = DEFAULT_SAMPLE_RATE,
        input_source: Optional[AudioInput] = None,
    ) -> bool:
        """
        Record audio and save directly to a file.

        Args:
            filepath: Output file path (WAV format).
            duration: Recording duration in seconds.
            sample_rate: Sample rate in Hz (default: 16000).
            input_source: Recording source (LOCAL or ROBOT).
                         If None, uses default for this backend.

        Returns:
            True if recording was saved successfully.

        Examples:
            >>> robot.record_to_file("recording.wav", duration=5.0)
            >>> robot.record_to_file("robot_audio.wav", duration=10.0, input_source=AudioInput.ROBOT)
        """
        audio = self.record_audio(duration, sample_rate, input_source)
        if audio is None:
            return False

        try:
            save_audio_file(filepath, audio, sample_rate)
            return True
        except OSError as e:
            logger.error("Failed to save audio file %s: %s", filepath, e)
            return False

    # --- Get Methods ---

    def get_joint(
        self,
        motor_name: MotorNameType,
        unit: UnitType = "percent",
        timeout: Optional[float] = None,
    ) -> Optional[float]:
        """
        Get current position of a single joint.

        Args:
            motor_name: Motor name as string or Joint enum (e.g., Joint.ELBOW_LEFT).
            unit: Unit for the returned value ("percent", "deg", or "rad").
                  Default is "percent" (0%=min, 100%=max of calibrated range).
            timeout: Max time to wait for joint data (seconds). Behavior varies
                    by backend:
                    - RealRobotBackend: Waits for ROS messages to arrive.
                      Default: 5.0 seconds.
                    - WebotsBackend: Waits for motor reading to stabilize
                      (same value twice). Default: 5.0 seconds.

        Returns:
            Current position in specified unit, or None if unavailable.

        Examples:
            >>> from pib3 import Joint
            >>> angle = backend.get_joint(Joint.ELBOW_LEFT)  # Returns percentage
            >>> print(f"Elbow is at {angle:.1f}%")
            >>>
            >>> angle_deg = backend.get_joint(Joint.ELBOW_LEFT, unit="deg")
            >>> print(f"Elbow is at {angle_deg:.1f} degrees")
        """
        motor_str = self._resolve_joint_name(motor_name)
        unit = normalize_unit(unit)
        self._ensure_connected("get_joint()")
        radians = self._get_joint_radians(motor_str, timeout=timeout)
        if radians is None:
            return None
        return self._from_radians(motor_str, radians, unit)

    @abstractmethod
    def _get_joint_radians(
        self,
        motor_name: str,
        timeout: Optional[float] = None,
    ) -> Optional[float]:
        """
        Get current position of a single joint in radians (internal).

        Args:
            motor_name: Name of motor.
            timeout: Max time to wait for joint data (seconds).
                    May be ignored by backends with synchronous access.

        Returns:
            Current position in radians, or None if unavailable.
        """
        ...

    def get_joints(
        self,
        motor_names: Optional[JointsType] = None,
        unit: UnitType = "percent",
        timeout: Optional[float] = None,
    ) -> Dict[str, float]:
        """
        Get current positions of multiple joints.

        Args:
            motor_names: Which joints: a list of Joint or motor names, a group
                ("left_arm", "right_arm", "left_hand", "right_hand", "head"),
                or None for all.
            unit: Unit for values ("percent", "deg", or "rad"). Default: "percent".
            timeout: Max wait time for joint data (seconds). Backend-specific.

        Returns:
            Dict mapping motor names (str) to positions in specified unit.

        Examples:
            >>> from pib3 import Joint
            >>> saved_pose = backend.get_joints()  # All joints
            >>> arm = backend.get_joints("left_arm", unit="deg")
            >>> two = backend.get_joints([Joint.ELBOW_LEFT, Joint.WRIST_LEFT], unit="rad")
        """
        unit = normalize_unit(unit)
        names = None if motor_names is None else self._resolve_joint_names(motor_names)
        self._ensure_connected("get_joints()")
        radians_dict = self._get_joints_radians(names, timeout=timeout)
        out: Dict[str, float] = {}
        for name, rad in radians_dict.items():
            try:
                out[name] = self._from_radians(name, rad, unit)
            except ValueError:
                # A name the robot reports but pib3 has no limits for (only
                # possible in percent); skip it rather than fail the read.
                continue
        return out

    @abstractmethod
    def _get_joints_radians(
        self,
        motor_names: Optional[List[str]] = None,
        timeout: Optional[float] = None,
    ) -> Dict[str, float]:
        """
        Get current positions of multiple joints in radians (internal).

        Args:
            motor_names: List of motor names to query. If None, returns all
                        available joints.
            timeout: Max time to wait for joint data if none available (seconds).
                    May be ignored by backends with synchronous access.

        Returns:
            Dict mapping motor names to positions in radians.
        """
        ...

    # --- Hands ---

    def _mirrored_arm_joints(self) -> FrozenSet[str]:
        """Arm joints whose motor turns the other way than the arm model says."""
        return WEBOTS_MIRRORED_JOINTS if self.MOTOR_FRAME == "webots" else frozenset()

    def _arm_model_angles(self, arm: str, timeout: Optional[float] = None) -> Optional[np.ndarray]:
        """The arm's six angles in degrees as the arm model counts, or None if unknown."""
        names = ARM_JOINTS[arm]
        now = self._get_joints_radians(list(names), timeout=timeout)
        if any(now.get(name) is None for name in names):
            return None
        mirrored = self._mirrored_arm_joints()
        return np.degrees([-now[name] if name in mirrored else now[name] for name in names])

    def get_hand_position(
        self,
        arm: str,
        point: Union[str, Tool] = "index_finger",
        pen_length: Optional[float] = None,
        timeout: Optional[float] = None,
    ) -> Optional[np.ndarray]:
        """
        Where a point of the hand is now.

        Computed from the angles of the arm's six joints.

        Args:
            arm: ``"left"`` or ``"right"``: pib's own left and right.
            point: ``"index_finger"`` (the tip of the stretched finger),
                ``"palm"`` or ``"pencil_grip"``.
            pen_length: Length in mm of a pen in the hand.
            timeout: Max wait time for the joints (seconds), as in
                :meth:`get_joints`.

        Returns:
            ``[x, y, z]`` in mm from the middle of the torso: x **backwards**
            (in front of pib it is negative), y to pib's right, z up. None if
            the robot does not tell its joints' positions.

        Examples:
            >>> x, y, z = robot.get_hand_position("left")
            >>> print(f"{-x:.0f} mm in front of pib, {-y:.0f} mm to its left")
        """
        tool = hand_tool(arm, point, pen_length)
        self._ensure_connected("get_hand_position()")
        angles = self._arm_model_angles(arm, timeout)
        return None if angles is None else forward_kinematics(arm, angles, tool)

    def move_hand(
        self,
        arm: str,
        xyz_mm: Union[Sequence[float], np.ndarray],
        point: Union[str, Tool] = "index_finger",
        pointing: Union[str, Sequence[float], np.ndarray, None] = None,
        async_: bool = False,
        timeout: Optional[float] = None,
        speed: Optional[float] = None,
        pen_length: Optional[float] = None,
    ) -> bool:
        """
        Bring a point of the hand to a place.

        pib3 computes the angles of the six arm joints, and the same call does
        the same in Webots and on the real robot. The fingers stay as they
        are: stretch the index finger to point with it.

        Warning:
            The arm takes the direct way. It keeps out of pib's own torso and
            head, but does not know the other arm, the table or people. Begin
            slowly (``speed=20``), and keep clear.

        Args:
            arm: ``"left"`` or ``"right"``: pib's own left and right.
            xyz_mm: The place, in mm from the middle of the torso: x
                **backwards** (in front of pib it is negative), y to pib's
                right, z up. The shoulders are at z = 480.
            point: What shall be there: ``"index_finger"`` (the tip of the
                stretched finger), ``"palm"`` or ``"pencil_grip"``.
            pointing: Where the finger should point, as far as the arm can:
                ``"down"``, ``"up"``, ``"forward"``, ``"backward"``,
                ``"left"``, ``"right"`` or a vector. None: the most
                comfortable pose.
            async_: If True, return right after sending. If False (default),
                wait until the arm is there.
            timeout: Max wait when async_=False (seconds); None = derived from
                the speed.
            speed: Speed of the joints in degrees/second; None =
                ``default_speed``.
            pen_length: Length in mm of a pen in the hand.

        Returns:
            True if the arm got there (or, with async_, if the command was
            sent), as for :meth:`set_joints`.

        Raises:
            ValueError: if the hand cannot get there, or only through pib's
                own body; the message says why. The arm does not move then.
                :func:`pib3.solve_ik` answers beforehand whether a place is
                within reach.
            EmergencyStopError: if the emergency stop is active.

        Examples:
            >>> robot.set_joint(Joint.INDEX_LEFT, 100)
            >>> robot.move_hand("left", [-350, -200, 400], speed=30)     # 35 cm in front
            >>> robot.move_hand("left", [-300, -200, 700], pointing="up", speed=30)
        """
        target = np.asarray(xyz_mm, dtype=float).reshape(-1)
        tool = hand_tool(arm, point, pen_length)
        self._ensure_connected("move_hand()")
        self._ensure_not_stopped("move_hand()")
        start = self._arm_model_angles(arm, timeout=0)
        if start is None:                   # with motor_mode="ros" the robot has to be asked first
            start = self._arm_model_angles(arm, timeout=1.0)
        if start is None:
            hint("arm-unknown",
                 "This robot does not tell how its arm is bent, so move_hand() cannot check whether "
                 "the arm gets past pib's body. Begin slowly, and keep the emergency stop at hand.")
        solution = solve_ik(arm, target, tool, pointing, start=start)
        place = "[" + ", ".join(f"{value:g}" for value in np.round(target, 2) + 0.0) + "]"
        if not solution:
            raise ValueError(
                f"The {arm} hand cannot get to {place}: {solution.reason}. "
                "(mm from the middle of the torso; x counts backwards, so a place in front of pib "
                "has a negative x.)"
            )
        if start is not None and _way_through_body(
            arm, np.radians(start), np.radians(solution.angles_deg), tool
        )[0]:
            raise ValueError(
                f"On the direct way to {place} the {arm} arm would go "
                "through pib's body. Move the hand to a place in front of pib or beside it first."
            )
        mirrored = self._mirrored_arm_joints()
        return self.set_joints(
            {name: -angle if name in mirrored else angle for name, angle in solution.angles.items()},
            unit="deg", async_=async_, timeout=timeout, speed=speed,
            tolerance=0.5,                  # the usual 3 degrees are 25 mm at the fingertip
        )

    # --- Home Position Methods ---

    @property
    def home_percent(self) -> Dict[str, float]:
        """
        The rest pose of :meth:`go_home`, in percent per joint.

        Examples:
            >>> robot.home_percent["turn_head_motor"]
            50.0
        """
        result = {}
        for name, radians in self._home_pose().items():
            try:
                result[name] = self._radians_to_percent(name, radians)
            except ValueError:
                pass
        return result

    def _home_pose(self) -> Dict[str, float]:
        """The rest pose in radians, for every joint that go_home() moves."""
        return {name: self.HOME_POSE_RAD.get(name, 0.0) for name in self.MOTOR_NAMES}

    def go_home(
        self,
        async_: bool = False,
        timeout: Optional[float] = None,
        speed: Optional[float] = None,
    ) -> bool:
        """
        Move all joints to the rest pose: head straight, arms hanging.

        On the real robot this is the pose ``Startup/Resting`` from Cerebra,
        the one pib also takes by itself when its motor current is switched
        on. Change it there if your robot needs another one. In Webots it is
        the matching pose of the simulated robot (``HOME_POSE_RAD``).

        It is a good first and last movement of a program: whatever happened
        before, every joint is at a known place afterwards.

        Warning:
            The arms of a real pib hang loose until the first command, and
            nobody knows where they are. Every joint may travel its whole
            range at once. The real robot therefore homes *slowly*
            (``DEFAULT_HOME_SPEED`` = 10 deg/s, other movements 150 deg/s).
            Keep people clear of the arms, and only raise the speed
            deliberately.

        Args:
            async_: If True, return immediately without waiting.
            timeout: Max wait time when async_=False (seconds). None
                (default) derives it from the speed.
            speed: Movement speed in degrees/second. ``None`` (default) uses
                the backend's ``DEFAULT_HOME_SPEED``, or
                ``robot.default_speed`` where that is slower.

                The homing speed applies to this call only; later moves use
                ``robot.default_speed`` again.

        Returns:
            True if all joints reached home (or command sent if async_).

        Examples:
            >>> with backend as robot:
            ...     robot.go_home()             # rest pose, safe speed
            ...     robot.go_home(speed=90.0)   # deliberately faster
        """
        return self.set_joints(
            self._home_pose(),
            unit="rad",
            async_=async_,
            timeout=timeout,
            speed=self._not_above_default(self.DEFAULT_HOME_SPEED) if speed is None else speed,
        )

    def _not_above_default(self, speed: Optional[float]) -> Optional[float]:
        """A built-in speed, or ``robot.default_speed`` if that is slower."""
        if speed is None or self._default_speed is None:
            return speed
        return min(speed, self._default_speed)

    # --- Emergency Stop ---

    @property
    def stopped(self) -> bool:
        """Whether the emergency stop is latched."""
        return self._stopped

    @property
    def stop_reason(self) -> Optional[str]:
        """What triggered the active emergency stop, or None."""
        return self._stop_reason if self._stopped else None

    def stop(self, reason: Optional[str] = None) -> None:
        """
        Emergency stop: freeze every motor where it is, and latch.

        The motors hold their current position. Every later motion command
        raises :class:`~pib3.EmergencyStopError` until :meth:`resume` is
        called, and running ``run_trajectory()`` / ``set_joints_sequence()`` /
        blocking ``set_joint()`` calls return False at once. Safe to call from
        any thread and more than once.

        The keys (Space, Esc, ...), Ctrl+C, the on-screen STOP button and the
        teacher's remote stop all end up here.

        On the real robot the stop applies to the whole robot: every pib3
        program connected to it latches too (two groups share one pib, one
        arm each). They continue only after a restart or ``resume()``.

        Args:
            reason: Shown in the log and on the STOP button.

        Examples:
            >>> robot.stop()       # freeze now
            >>> robot.resume()     # continue on purpose
        """
        self._trigger_stop(reason or "robot.stop()", broadcast=True)

    def _trigger_stop(self, reason: str, broadcast: bool = True,
                      freeze: bool = True) -> None:
        """Latch, freeze and announce. ``broadcast`` tells the robot's other programs."""
        first = not self._stopped
        self._stop_reason = reason
        # Latch BEFORE freezing: a command racing with us either finished
        # sending already (the freeze below overrides it) or sees the latch.
        self._stopped = True
        self._stop_event.set()
        if freeze:
            try:
                self._halt_motion()
            except Exception as exc:
                logger.error("Emergency stop could not freeze the motors: %s", exc)
        if broadcast and first:
            try:
                self._broadcast_stop(reason)
            except Exception as exc:
                logger.error("Could not tell the robot's other programs about the stop: %s", exc)
        if first:
            logger.warning(
                "\n%s\nEMERGENCY STOP (%s): the motors hold their current position.\n"
                "Motion commands now raise EmergencyStopError.\n"
                "Continue on purpose with robot.resume(), or restart the program.\n%s",
                "=" * 70, self._stop_reason, "=" * 70,
            )
        button = self._stop_button
        if button is not None:
            button.notify_stopped(self._stop_reason)

    def resume(self) -> None:
        """
        Release the emergency stop so motion commands work again.

        This is a deliberate act, so it is a method call, never a key: a
        second press of the stop key must not start the robot again.

        Examples:
            >>> robot.stop()
            >>> # ... check that nobody is in reach ...
            >>> robot.resume()
            >>> robot.set_joint(Joint.ELBOW_LEFT, 50.0)  # works again
        """
        was_stopped = self._stopped
        self._stopped = False
        self._stop_reason = None
        self._stop_event.clear()
        if was_stopped:
            logger.warning("Emergency stop released with resume(); motion commands work again.")
        button = self._stop_button
        if button is not None:
            button.notify_resumed()

    def _broadcast_stop(self, reason: str) -> None:
        """Tell every other program on this robot to latch (backend-specific)."""

    def _halt_motion(self) -> None:
        """Freeze every motor at its current position (backend-specific).

        Called by :meth:`stop` and when a program dies mid-motion. Must be
        safe to call from any thread and must not raise for a disconnected
        backend.
        """

    def _ensure_not_stopped(self, action: str) -> None:
        if self._stopped:
            raise EmergencyStopError(
                f"{action} was not sent: the emergency stop is active "
                f"({self._stop_reason}). The motors hold their position. "
                f"Call robot.resume() to continue on purpose, or restart "
                f"your program."
            )

    def enable_estop_key(
        self,
        keys: Union[None, str, Sequence[str]] = None,
    ) -> bool:
        """
        Make keys trigger :meth:`stop`, and arm the emergency stop now.

        Normally there is no need to call this: the stop arms itself with the
        first motion command. Call it to arm earlier, e.g. before asking
        people to step back, or to choose other keys.

        On the real robot the keys work wherever the keyboard focus is
        (default: Space, Esc, Numpad-0, Pause). That needs a global keyboard
        hook (``pynput``), which some systems block: macOS until the terminal
        or editor is allowed under *Input Monitoring*, and Linux desktops
        running Wayland. Then this method says so and returns False; Ctrl+C
        and :meth:`show_stop_button` still work. In Webots the keys work
        while the 3D view has focus, so typing in the editor does not stop
        the simulation.

        The stop latches: pressing the key again does not resume.

        Args:
            keys: Key name or list of names, e.g. ``"space"``, ``"esc"``,
                ``"kp_0"``, ``"pause"``, ``"F12"`` or one character. ``None``
                means the backend's defaults.

        Returns:
            True if the keys are expected to work.

        Examples:
            >>> robot.enable_estop_key()                 # Space, Esc, Numpad-0, Pause
            >>> robot.enable_estop_key(["space", "f12"])
        """
        names = coerce_keys(self.DEFAULT_ESTOP_KEYS if keys is None else keys)
        if not names:
            self.disable_estop_key()
            self._estop_keys_ok = False
            return False
        self._estop_keys_setting = list(names)
        self._estop_keys_ok = self._start_estop_keys(names)
        self._arm_safety(keys_started=True)
        return self._estop_keys_ok

    #: Keys enable_estop_key() uses when called without arguments.
    DEFAULT_ESTOP_KEYS: Tuple[str, ...] = DEFAULT_STOP_KEYS

    def _start_estop_keys(self, names: Tuple[str, ...]) -> bool:
        """Listen for ``names`` with the global keyboard hook (pynput)."""

        def on_key(name: str) -> None:
            if self._stopped:
                return
            # Leave the hook's thread at once; the freeze talks to hardware.
            threading.Thread(
                target=self.stop,
                kwargs={"reason": f"{describe_keys([name])} key"},
                name="pib3-estop-key",
                daemon=True,
            ).start()

        problem = keyboard_hook_problem()
        hook_problem = KeyboardHook.subscribe(self._estop_token, on_key, names)
        self._estop_keys = names if KeyboardHook.is_subscribed(self._estop_token) else ()
        problem = problem or hook_problem
        if problem:
            logger.warning(
                "The emergency-stop keys (%s) may NOT work: %s.\n"
                "  Ctrl+C in this terminal always stops the robot, and "
                "robot.show_stop_button() opens a STOP button to click.",
                describe_keys(names), problem,
            )
            return False
        logger.info("Emergency stop keys: %s", describe_keys(names))
        return True

    def disable_estop_key(self) -> None:
        """Stop listening for the emergency-stop keys for this robot object."""
        KeyboardHook.unsubscribe(self._estop_token)
        self._estop_keys = ()

    @property
    def estop_keys(self) -> Tuple[str, ...]:
        """Keys that currently trigger :meth:`stop` (empty if none)."""
        return self._estop_keys

    @property
    def estop_armed(self) -> bool:
        """Whether this program has armed the emergency stop (it moved the robot)."""
        return self._estop_armed

    def show_stop_button(self, title: Optional[str] = None) -> bool:
        """
        Show the big red on-screen STOP button, and arm the stop now.

        By default the button opens by itself when the stop arms (first
        motion command): it is the visible sign that the stop is armed. It
        lists every way to stop the robot that works on this computer
        (click, Space, Esc, Ctrl+C), stays on top, turns grey with
        "STOPPED" after a stop, and closes when the program ends. Its texts
        follow the system language (German or English; ``PIB3_LANG=de``
        forces German).

        Needs tkinter, which the python.org and current uv Python builds
        include. On Debian/Ubuntu system Python: ``sudo apt install python3-tk``.

        Returns:
            True once the button is on screen.
        """
        self._estop_button_setting = True
        if not self._estop_armed and self.is_connected:
            self._arm_safety()               # opens the button as part of arming
            return self._stop_button is not None
        return self._open_stop_button(title=title, wait=True)

    #: How the STOP window describes the effect: "robot" or "sim".
    STOP_EFFECT = "robot"

    def _stop_triggers(self) -> List[str]:
        """What the STOP window lists: only ways that work on this computer."""
        triggers = ["click"]
        if self._estop_keys and self._estop_keys_ok:
            triggers += [k for k in self._estop_keys if k in ("space", "esc")]
        if self.STOP_ON_CTRL_C and self._estop_armed:
            triggers.append("ctrl_c")
        return triggers

    def _open_stop_button(self, title: Optional[str] = None, wait: bool = True) -> bool:
        if self._stop_button is not None and self._stop_button.running:
            return True
        button = StopButton(
            on_stop=lambda: self.stop(reason="STOP button"),
            title=title or self._stop_button_title(),
            triggers=self._stop_triggers(),
            effect=self.STOP_EFFECT,
        )
        if not button.start(wait=wait):
            logger.warning(
                "Could not open the on-screen STOP button: %s. "
                "Use Ctrl+C in the terminal to stop the robot.", button.failure,
            )
            return False
        self._stop_button = button
        if self._stopped:
            button.notify_stopped(self._stop_reason or "")
        return True

    def hide_stop_button(self) -> None:
        """Close the on-screen STOP button, if it is open."""
        button, self._stop_button = self._stop_button, None
        if button is not None:
            button.close()

    def _stop_button_title(self) -> str:
        return "pib3"

    #: Words for the connect banner: how Ctrl+C reaches this backend.
    CTRL_C_HINT = "Ctrl+C in this terminal"

    def _activate_safety(self) -> None:
        """Called by connect(): the stop is NOT armed yet.

        It arms with the first motion command (:meth:`_arm_safety`). A
        program that only reads the camera, e.g. at a camera station or next
        to a robot another group is moving, never arms it.
        """
        self._estop_armed = False

    def _arm_safety(self, keys_started: bool = False) -> None:
        """Arm the emergency stop for a program that moves the robot. Idempotent.

        Ctrl+C freezes the robot (``STOP_ON_CTRL_C``). Keys and the on-screen
        button follow the constructor arguments ``estop_keys`` and
        ``stop_button``: True shows the button as the visible sign that the
        stop is armed; ``"auto"`` only when the keys cannot work here.
        """
        if self._estop_armed or not self.is_connected:
            return
        self._estop_armed = True
        if self.STOP_ON_CTRL_C:
            SigintGuard.add(self._estop_token, lambda: self.stop(reason="Ctrl+C"))
        keys = self._estop_keys_setting
        if keys and not keys_started:
            names = coerce_keys(self.DEFAULT_ESTOP_KEYS if keys is True else keys)
            self._estop_keys_ok = bool(names) and self._start_estop_keys(names)
        button = self._estop_button_setting
        if button is True or (button == "auto" and keys and not self._estop_keys_ok):
            # Wait for the window only if it is the one way to stop that works
            # besides Ctrl+C; otherwise the first motion must not be delayed.
            self._open_stop_button(wait=not (keys and self._estop_keys_ok))
        ways = []
        if self._estop_keys and self._estop_keys_ok:
            ways.append(describe_keys(self._estop_keys) + self.KEY_FOCUS_HINT)
        if self.STOP_ON_CTRL_C:
            ways.append(self.CTRL_C_HINT)
        if self._stop_button is not None:
            ways.append(self._stop_button.description)
        if ways:
            logger.warning("Emergency stop armed: %s.", " / ".join(ways))

    #: Appended to the key list in the banner (Webots: where the focus must be).
    KEY_FOCUS_HINT = ""

    def _deactivate_safety(self) -> None:
        """Disarm everything; backends call this in disconnect()."""
        self._estop_armed = False
        SigintGuard.remove(self._estop_token)
        self.disable_estop_key()
        self.hide_stop_button()

    # --- Set Methods ---

    #: Acceleration (deg/s^2) the backend ramps with; used to size automatic
    #: timeouts. None = effectively instant.
    DEFAULT_ACCELERATION: Optional[float] = None

    #: Timeout (s) for blocking moves when no speed is known.
    FALLBACK_TIMEOUT = 2.0

    def _auto_timeout(self, names: Sequence[str], speed: Optional[float]) -> float:
        """Worst-case travel time for a blocking move, plus a margin.

        A fixed 2 s used to make slow moves "fail": at 30 deg/s a 90 deg move
        takes 3 s, so ``set_joint`` returned False although the joint arrived.
        Waiting is cheap, because the call returns as soon as the joint is
        there. Only a joint that never arrives waits the whole time.
        """
        if not speed:
            return self.FALLBACK_TIMEOUT
        span = 0.0
        for name in names:
            bounds = self._limits_for(name)
            span = max(span, math.degrees(bounds[1] - bounds[0]) if bounds else 180.0)
        ramp = speed / self.DEFAULT_ACCELERATION if self.DEFAULT_ACCELERATION else 0.0
        return max(self.FALLBACK_TIMEOUT, span / speed + ramp + 1.0)

    def set_joint(
        self,
        motor_name: MotorNameType,
        position: float,
        unit: UnitType = "percent",
        async_: bool = False,
        timeout: Optional[float] = None,
        tolerance: Optional[float] = None,
        speed: Optional[float] = None,
    ) -> bool:
        """
        Set position of a single joint.

        Args:
            motor_name: Joint enum (e.g. ``Joint.ELBOW_LEFT``) or motor name.
            position: Target position in specified unit. Values outside the
                joint's range are clamped to the limit (with a one-time hint).
            unit: ``"percent"`` (default, 0-100), ``"deg"`` or ``"rad"``.
            async_: If True, return right after sending. If False (default),
                wait until the joint arrives.
            timeout: Max wait when async_=False (seconds). None (default)
                derives it from the speed, so slow moves do not "fail".
            tolerance: Position tolerance. Defaults to 2%, 3°, or 0.05 rad.
            speed: Movement speed in degrees/second (e.g. 90.0 = 90°/s).
                None uses ``robot.default_speed``.

        Returns:
            True if the command was sent (async_) / the joint arrived. False
            if it did not arrive in time, was clamped to a limit, or the
            emergency stop interrupted the wait.

        Raises:
            EmergencyStopError: if the emergency stop is active.
            ValueError: for an unknown joint or unit, or speed <= 0.

        Examples:
            >>> from pib3 import Joint
            >>> backend.set_joint(Joint.ELBOW_LEFT, 50.0)  # waits for completion
            >>> backend.set_joint(Joint.ELBOW_LEFT, -30.0, unit="deg")
            >>> backend.set_joint(Joint.ELBOW_LEFT, 50.0, async_=True)  # fire-and-forget
            >>> backend.set_joint(Joint.ELBOW_LEFT, 50.0, speed=45.0)  # slow movement
        """
        return self.set_joints(
            {self._resolve_joint_name(motor_name): position},
            unit=unit,
            async_=async_,
            timeout=timeout,
            tolerance=tolerance,
            speed=speed,
        )

    def set_joints(
        self,
        positions: PositionsType,
        unit: UnitType = "percent",
        async_: bool = False,
        timeout: Optional[float] = None,
        tolerance: Optional[float] = None,
        speed: Optional[float] = None,
    ) -> bool:
        """
        Set positions of multiple joints simultaneously.

        For a hand-pose preset, use ``set_joints_pose(HandPose.X)``. For a
        sequence of waypoints, use ``set_joints_sequence([...])``.

        Args:
            positions: Dict mapping joints (Joint enum or motor name) to
                positions. Out-of-range values are clamped to the limit. A
                group such as ``"left_hand"`` stands for all its joints; what
                you say about one of them separately counts for that one.
            unit: ``"percent"`` (default), ``"deg"`` or ``"rad"``.
            async_: If True, return right after sending. If False (default),
                wait until all joints arrive.
            timeout: Max wait when async_=False (seconds); None = derived from
                the speed.
            tolerance: Position tolerance. Defaults to 2%, 3°, or 0.05 rad.
            speed: Movement speed in degrees/second (e.g. 90.0 = 90°/s).
                None uses ``robot.default_speed``. Every command sets its
                speed, so a slow ``go_home()`` no longer slows down the moves
                after it.

        Returns:
            True if sent (async_) / all joints arrived; False otherwise (see
            :meth:`set_joint`).

        Raises:
            EmergencyStopError: if the emergency stop is active.

        Examples:
            >>> from pib3 import Joint
            >>> backend.set_joints({
            ...     Joint.SHOULDER_VERTICAL_LEFT: 50.0,
            ...     Joint.ELBOW_LEFT: 0.0,
            ... })  # waits for completion
            >>> backend.set_joints({Joint.ELBOW_LEFT: -30.0}, unit="deg")
            >>> backend.set_joints({Joint.ELBOW_LEFT: 50.0}, speed=45.0)  # slow
            >>> backend.set_joints({"left_hand": 0, Joint.INDEX_LEFT: 100})  # point at something
        """
        if isinstance(positions, HandPose):
            raise TypeError(
                "Use set_joints_pose(HandPose.X) for a pose preset; "
                "set_joints takes only a mapping of motor->position."
            )
        # Accept any Mapping (plain dict, MappingProxyType from the deprecated
        # hand-pose constants, etc.) but reject non-mapping sequences.
        if not isinstance(positions, Mapping):
            raise TypeError(
                f"set_joints expects a mapping of motor->position (e.g. dict), "
                f"got {type(positions).__name__}. "
                f"For a sequence of waypoints, use set_joints_sequence()."
            )

        unit = normalize_unit(unit)
        requested: Dict[str, float] = {}
        single: Dict[str, float] = {}
        for key, value in positions.items():
            names = self._resolve_joint_names([key])
            value = _check_number(f"position of {names[0] if len(names) == 1 else key}", value)
            (single if len(names) == 1 else requested).update(dict.fromkeys(names, value))
        requested.update(single)
        speed = self._resolve_speed(speed)

        radians = {name: self._to_radians(name, pos, unit) for name, pos in requested.items()}
        targets, clamped = self._clamp_to_limits(radians, requested, unit)

        velocity_centideg = self._centidegrees_per_second(speed)
        self._ensure_connected("set_joints()")
        self._ensure_not_stopped("set_joints()")
        self._arm_safety()          # this program moves the robot from now on
        with self._command_lock:
            self._ensure_not_stopped("set_joints()")
            success = self._set_joints_impl(targets, velocity_centideg=velocity_centideg)

        if not success:
            return False
        if async_:
            return True

        if tolerance is None:
            tolerance = {
                "percent": self.DEFAULT_VERIFY_TOLERANCE_PERCENT,
                "deg": self.DEFAULT_VERIFY_TOLERANCE_DEG,
                "rad": self.DEFAULT_VERIFY_TOLERANCE,
            }[unit]
        if timeout is None:
            timeout = self._auto_timeout(list(targets), speed)

        # Verify against what was actually commanded (the clamped value), so
        # a clamped call returns as soon as the joint is at its limit.
        verify_targets = {name: self._from_radians(name, rad, unit) for name, rad in targets.items()}
        reached = self._verify_positions(
            verify_targets, unit=unit, timeout=timeout, tolerance=tolerance,
        )
        return reached and not clamped

    def set_joints_pose(
        self,
        pose: HandPose,
        async_: bool = False,
        timeout: Optional[float] = None,
        tolerance: Optional[float] = None,
        speed: Optional[float] = None,
    ) -> bool:
        """
        Apply a hand-pose preset (HandPose enum) to the robot.

        Args:
            pose: HandPose enum member (e.g. ``HandPose.LEFT_OPEN``).
            async_: If True, fire-and-forget. If False (default), wait for completion.
            timeout: Max wait time when async_=False (seconds); None = automatic.
            tolerance: Position tolerance (in percent; pose values are always percent).
            speed: Movement speed in degrees/second. None = ``default_speed``.

        Returns:
            True on success.

        Examples:
            >>> from pib3 import HandPose
            >>> backend.set_joints_pose(HandPose.LEFT_CLOSED)
            >>> backend.set_joints_pose(HandPose.RIGHT_OPEN, speed=45.0)
        """
        if not isinstance(pose, HandPose):
            raise TypeError(
                f"set_joints_pose expects a HandPose member, got {type(pose).__name__}"
            )
        # HandPose values are MappingProxyType — copy into a plain dict for set_joints.
        return self.set_joints(
            dict(pose.value),
            unit="percent",
            async_=async_,
            timeout=timeout,
            tolerance=tolerance,
            speed=speed,
        )

    def set_joints_sequence(
        self,
        sequence: Iterable[PositionsType],
        unit: UnitType = "percent",
        rate_hz: float = 20.0,
        progress_callback: Optional[Callable[[int, int], None]] = None,
        speed: Optional[float] = None,
    ) -> bool:
        """
        Play a sequence of joint-position waypoints at a fixed rate.

        Lightweight sibling to ``run_trajectory()`` — no IK, no interpolation,
        no file format. Each dict in ``sequence`` is dispatched via
        ``set_joints(..., async_=True)`` every ``1/rate_hz`` seconds, on a
        fixed schedule (the time a command takes does not add up). In Webots
        the seconds are simulated ones, with at most one waypoint per time
        step. Good for scripted demos, keyframe animations, or quick motion
        tests.

        Stops early (and returns False) on an emergency stop.

        Args:
            sequence: Iterable of dicts mapping motor names to positions.
                Each dict is one waypoint. Waypoints need not cover the
                same set of joints — joints omitted in a given waypoint
                stay at their previously commanded value.
            unit: Unit for all positions ("percent", "deg", "rad").
            rate_hz: Waypoint dispatch rate.
            progress_callback: Optional ``callback(current_index, total)``.
            speed: Movement speed in degrees/second. None = ``default_speed``.

        Returns:
            True if all waypoints were dispatched successfully.

        Examples:
            >>> backend.set_joints_sequence([
            ...     {Joint.ELBOW_LEFT: 0.0},
            ...     {Joint.ELBOW_LEFT: 50.0},
            ...     {Joint.ELBOW_LEFT: 0.0},
            ... ], rate_hz=4.0)
        """
        rate_hz = _check_number("rate_hz", rate_hz)
        if rate_hz <= 0:
            raise ValueError(f"rate_hz must be positive, got {rate_hz}")
        seq = list(sequence)
        total = len(seq)
        if total == 0:
            return True
        self._ensure_connected("set_joints_sequence()")
        self._ensure_not_stopped("set_joints_sequence()")

        period = 1.0 / rate_hz
        next_tick = self._clock()
        for i, waypoint in enumerate(seq):
            if self._stopped:
                logger.info("Sequence stopped at waypoint %d/%d", i, total)
                return False
            try:
                ok = self.set_joints(waypoint, unit=unit, async_=True, speed=speed)
            except EmergencyStopError:
                return False
            if not ok:
                logger.error("Sequence waypoint %d/%d failed to dispatch", i + 1, total)
                return False
            if progress_callback:
                progress_callback(i + 1, total)
            if i < total - 1:
                next_tick += period
                delay = next_tick - self._clock()
                if delay > 0:
                    if not self.sleep(delay):
                        return False
                else:
                    # Fell behind: carry on from now instead of bursting.
                    next_tick = self._clock()

        return True

    @abstractmethod
    def _set_joints_impl(
        self,
        positions_radians: Dict[str, float],
        velocity_centideg: Optional[int] = None,
    ) -> bool:
        """
        Backend-specific implementation to set joint positions.

        Args:
            positions_radians: Dict mapping motor names to positions in radians.
            velocity_centideg: Movement speed in centidegrees/second.
                None means use the backend's default speed.

        Returns:
            True if command was sent successfully.
        """
        ...

    def _verify_positions(
        self,
        target_positions: Dict[str, float],
        unit: UnitType,
        timeout: float,
        tolerance: float,
    ) -> bool:
        """
        Verify joints reached target positions within tolerance.

        Returns False at once when the emergency stop triggers.

        Args:
            target_positions: Dict of target positions (in specified unit).
            unit: Unit of the target positions ("percent", "deg" or "rad").
            timeout: Max time to wait (seconds).
            tolerance: Acceptable error (in same unit).

        Returns:
            True if all joints are within tolerance.
        """

        start_time = time.monotonic()
        check_interval = 0.05  # 50ms between checks
        required_stable = self.VERIFY_CONSECUTIVE_READS
        min_settle = self.VERIFY_MIN_SETTLE_SECONDS
        stable_count = 0

        # Give the motor a chance to start moving before the first sensor poll.
        if min_settle > 0 and self._stop_event.wait(min_settle):
            return False

        while (time.monotonic() - start_time) < timeout:
            if self._stopped:
                return False
            current = self.get_joints(list(target_positions.keys()), unit=unit)

            all_within_tolerance = True
            for name, target in target_positions.items():
                if name not in current:
                    all_within_tolerance = False
                    break
                error = abs(current[name] - target)
                if error > tolerance:
                    all_within_tolerance = False
                    break

            if all_within_tolerance:
                stable_count += 1
                if stable_count >= required_stable:
                    return True
            else:
                stable_count = 0

            if self._stop_event.wait(check_interval):
                return False

        return False

    def run_trajectory(
        self,
        trajectory: Union[str, Path, "Trajectory"],
        rate_hz: float = 20.0,
        progress_callback: Optional[Callable[[int, int], None]] = None,
        approach_speed: Optional[float] = None,
    ) -> bool:
        """
        Execute trajectory on this backend.

        Before streaming, the arm moves to the first waypoint at
        ``approach_speed`` and waits until it is there; otherwise the start of
        the drawing would be smeared along the way from wherever the arm was.
        Waypoints outside the joint limits are clamped (with a warning).

        Args:
            trajectory: Trajectory object or path to trajectory JSON file.
            rate_hz: Playback rate in Hz.
            progress_callback: Optional callback(current_point, total_points).
            approach_speed: Speed (deg/s) for the move to the start pose.
                None uses ``DEFAULT_APPROACH_SPEED`` (30 deg/s), or
                ``robot.default_speed`` where that is slower; 0 or a negative
                value skips the approach.

        Returns:
            True if completed successfully, False if a waypoint failed or the
            emergency stop interrupted it.

        Raises:
            EmergencyStopError: if the emergency stop is already active.
            ValueError: if the trajectory names a joint that pib does not have.

        Examples:
            >>> trajectory = pib3.generate_trajectory("drawing.png")
            >>> robot.run_trajectory(trajectory)
            >>>
            >>> def show(current, total):
            ...     print(f"{current} of {total}", end="\\r")
            >>> robot.run_trajectory("drawing.json", rate_hz=30, progress_callback=show)
        """
        from ..trajectory import Trajectory

        rate_hz = _check_number("rate_hz", rate_hz)
        if rate_hz <= 0:
            raise ValueError(f"rate_hz must be positive, got {rate_hz}")
        if isinstance(trajectory, (str, Path)):
            trajectory = Trajectory.from_json(trajectory)
        if not isinstance(trajectory, Trajectory):
            raise TypeError(
                f"run_trajectory expects a Trajectory or a path to a trajectory "
                f"JSON file, got {type(trajectory).__name__}"
            )
        self._ensure_connected("run_trajectory()")
        self._ensure_not_stopped("run_trajectory()")

        # Unknown joints would be left out without a word.
        joint_names = [self._resolve_joint_name(name) for name in trajectory.joint_names]
        if not len(trajectory):
            logger.warning("The trajectory has no waypoints: nothing to play.")
            return True

        # The angles as this robot's motors count them, then in its own format.
        backend_radians = self._trajectory_to_backend_radians(
            joint_names, trajectory.waypoints, source_frame=trajectory.coordinate_frame)
        backend_radians, n_clamped = self._clamp_waypoints(joint_names, backend_radians)
        if n_clamped:
            logger.warning(
                "%d trajectory values were outside the joint limits and were "
                "clamped. trajectory.validate(robot) lists them.", n_clamped,
            )
        self._arm_safety()
        if approach_speed is None:
            approach_speed = self._not_above_default(self.DEFAULT_APPROACH_SPEED)
        if approach_speed and approach_speed > 0:
            self._approach_start(joint_names, backend_radians[0], approach_speed)
            if self._stopped:
                return False

        waypoints = self._to_backend_format(backend_radians)

        return self._execute_waypoints(joint_names, waypoints, rate_hz, progress_callback)

    def _approach_start(self, joint_names: Sequence[str], first: np.ndarray,
                        speed: float) -> bool:
        """Move to a trajectory's first waypoint and wait until it is reached."""
        start = {
            name: float(first[j])
            for j, name in enumerate(joint_names)
            if name in self.MOTOR_NAMES and j < len(first)
        }
        if not start:
            return True
        try:
            ok = self.set_joints(start, unit="rad", async_=False, speed=speed)
        except EmergencyStopError:
            return False
        if not ok and not self._stopped:
            logger.warning(
                "The arm did not confirm the trajectory's start pose; "
                "playing the trajectory anyway."
            )
        return ok

    def _clamp_waypoints(self, joint_names: Sequence[str],
                         waypoints: np.ndarray) -> Tuple[np.ndarray, int]:
        """Clamp every column into its joint's limits. Returns (array, count)."""
        out = np.array(waypoints, dtype=np.float64, copy=True)
        count = 0
        for col, name in enumerate(joint_names):
            bounds = self._limits_for(name)
            if bounds is None:
                continue
            lo, hi = bounds
            column = out[:, col]
            outside = (column < lo - 1e-6) | (column > hi + 1e-6)
            count += int(outside.sum())
            out[:, col] = np.clip(column, lo, hi)
        return out, count

    def _trajectory_to_backend_radians(
        self,
        joint_names: List[str],
        waypoints: np.ndarray,
        source_frame: Optional[str] = None,
    ) -> np.ndarray:
        """A trajectory's angles as this robot's motors count them.

        Args:
            joint_names: Joint name for each waypoint column.
            waypoints: Array of shape (N, len(joint_names)) in radians.
            source_frame: The trajectory's ``coordinate_frame``.
        """
        from ..trajectory import convert_waypoints

        source = source_frame or "webots"
        return convert_waypoints(
            joint_names, waypoints, source, self.MOTOR_FRAME,
            target_limits=self._get_joint_limits(),
            mirrored=self._mirrored_arm_joints() if source == "model" else None,
        )

    @abstractmethod
    def _execute_waypoints(
        self,
        joint_names: List[str],
        waypoints: np.ndarray,
        rate_hz: float,
        progress_callback: Optional[Callable[[int, int], None]],
    ) -> bool:
        """Backend-specific waypoint execution."""
        ...
