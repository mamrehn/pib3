"""Webots simulator backend for pib3 package."""

import logging
import math
import threading
import time
import weakref
from typing import (
    TYPE_CHECKING, Any, Callable, Dict, List, Optional, Sequence, Tuple, Union,
)

import numpy as np

from .._threads import wait
from ..safety import describe_keys
from .base import PositionsType, RobotBackend, UnitType, _check_number
from .hints import Report, hint
from .webots_button import WorldStopButton

if TYPE_CHECKING:
    from .webots_camera import WebotsAISubsystem, WebotsCameraSubsystem

logger = logging.getLogger(__name__)


class _Ramp:
    """Motion state of one simulated joint: where it goes, how fast it moves.

    The servo bricklet on the robot runs a trapezoid: it speeds up with the
    acceleration, holds the velocity, and brakes with the deceleration so
    that it stops *at* the target. Webots' own ``Motor.setAcceleration``
    only limits speeding up and braking alike, but its position controller
    does not know when to start braking: the joint arrives at full speed and
    overshoots by tens of degrees. So the profile runs here, one basic time
    step at a time, and Webots only follows it (see ``WebotsBackend._ramp_step``).
    """

    __slots__ = ("target", "vel", "vmax", "past")

    def __init__(self, target: float, vmax: float):
        self.target = target   # radians
        self.vel = 0.0         # signed rad/s the joint is allowed this step
        self.vmax = vmax       # rad/s for this move
        self.past = False      # braking through the target (it moved closer mid-motion)


# Mapping from trajectory joint names to Webots motor device names
JOINT_TO_WEBOTS_MOTOR = {
    "turn_head_motor": "head_horizontal",
    "tilt_forward_motor": "head_vertical",
    "shoulder_vertical_left": "shoulder_vertical_left",
    "shoulder_horizontal_left": "shoulder_horizontal_left",
    "upper_arm_left_rotation": "upper_arm_left",
    "elbow_left": "elbow_left",
    "lower_arm_left_rotation": "forearm_left",
    "wrist_left": "wrist_left",
    "thumb_left_opposition": "thumb_left_opposition",
    "thumb_left_stretch": "thumb_left_distal",
    "index_left_stretch": "index_left_distal",
    "middle_left_stretch": "middle_left_distal",
    "ring_left_stretch": "ring_left_distal",
    "pinky_left_stretch": "pinky_left_distal",
    "shoulder_vertical_right": "shoulder_vertical_right",
    "shoulder_horizontal_right": "shoulder_horizontal_right",
    "upper_arm_right_rotation": "upper_arm_right",
    "elbow_right": "elbow_right",
    "lower_arm_right_rotation": "forearm_right",
    "wrist_right": "wrist_right",
    "thumb_right_opposition": "thumb_right_opposition",
    "thumb_right_stretch": "thumb_right_distal",
    "index_right_stretch": "index_right_distal",
    "middle_right_stretch": "middle_right_distal",
    "ring_right_stretch": "ring_right_distal",
    "pinky_right_stretch": "pinky_right_distal",
}

# Finger joints that have both proximal and distal motors in Webots.
# The real robot has a single motor per finger with a construction train
# (mechanical linkage) that bends both proximal and distal joints equally.
# To act as a faithful digital twin, Webots always commands both joints to
# the same position on write and reads only the distal sensor (since both
# joints are always identical).  Do NOT decouple these joints.
# Webots finger joints: 0° = open, 90° = closed (range 0 to π/2 radians)
FINGER_PROXIMAL_MOTORS = {
    "thumb_left_stretch": "thumb_left_proximal",
    "index_left_stretch": "index_left_proximal",
    "middle_left_stretch": "middle_left_proximal",
    "ring_left_stretch": "ring_left_proximal",
    "pinky_left_stretch": "pinky_left_proximal",
    "thumb_right_stretch": "thumb_right_proximal",
    "index_right_stretch": "index_right_proximal",
    "middle_right_stretch": "middle_right_proximal",
    "ring_right_stretch": "ring_right_proximal",
    "pinky_right_stretch": "pinky_right_proximal",
}


class _Shared:
    """The robot of this program, and what all pib3 objects for it share.

    Webots allows one robot object per controller. A second ``Webots()``
    therefore moves the same motors, and must continue the same motion.
    """

    def __init__(self, robot: Any):
        self.robot = robot
        self.timestep = int(robot.getBasicTimeStep())
        self.motors: Dict[str, Any] = {}
        self.proximal_motors: Dict[str, Any] = {}
        self.ramps: Dict[str, _Ramp] = {}
        self.velocity_set: Dict[int, float] = {}
        self.objects: "weakref.WeakSet[WebotsBackend]" = weakref.WeakSet()

class WebotsBackend(RobotBackend):
    """
    Execute trajectories in Webots simulator.

    Must be instantiated from within a Webots controller script.

    0 rad is the zero of the proto, where the arms are raised in a V;
    :meth:`go_home` lets them hang. When reading joint positions, the backend
    waits until the joints rest. Use the ``timeout`` parameter in
    ``get_joints()`` to control how long to wait (default: 5.0 seconds;
    0 reads at once).

    By default the simulated motors move like the real ones: at most
    150 deg/s, speeding up with 150 deg/s^2 and braking with 150 deg/s^2 so
    that they stop at the target without overshooting (the servo bricklet
    settings pib3 uses on the robot), and ``speed=`` is honoured. A blocking
    command returns once the joint has arrived, as on the robot. The proto's
    own motors would otherwise turn at 20 rad/s (about 1150 deg/s) with no
    ramp, so code tuned in the simulator ran about eight times faster than
    on the robot. Pass ``realistic_motion=False`` for the old, instant
    behaviour.

    Timeouts (``set_joint``, ``get_joint``) count simulated time: a laptop
    that simulates slower than real time waits longer, but never gives up
    before the joint had the time it needs.

    Examples:
        >>> # The controller of the robot in Webots:
        >>> import pib3
        >>> from pib3 import Joint
        >>>
        >>> with pib3.Webots() as sim:
        ...     sim.go_home()
        ...     sim.set_joint(Joint.TURN_HEAD, 80.0)
        ...     while sim.step():
        ...         for thing in sim.ai.get_detections(latest_only=True):
        ...             print(thing.label, thing.bbox.center)
    """

    #: Same motion limits as the real robot's servo bricklets
    #: (RealRobotBackend.DEFAULT_MOTION_VELOCITY / _ACCELERATION).
    DEFAULT_SPEED = 150.0          # deg/s
    DEFAULT_ACCELERATION = 150.0   # deg/s^2
    DEFAULT_DECELERATION = 150.0   # deg/s^2

    #: The rest pose of go_home(): the arms hang straight beside the body, the
    #: elbows are stretched. The proto's zero holds the arms raised in a V; it
    #: stays the zero of set_joint().
    HOME_POSE_RAD = {
        "shoulder_vertical_left": math.pi / 2,
        "shoulder_horizontal_left": -math.pi / 2,
        "elbow_left": -math.pi / 4,
        "shoulder_vertical_right": -math.pi / 2,
        "shoulder_horizontal_right": math.pi / 2,
        "elbow_right": -math.pi / 4,
    }

    #: The emergency stop works in the simulator too, so it can be practised
    #: before the real arm. Keys come from Webots' own keyboard device, which
    #: only sees key presses while the 3D view has focus: typing in the editor
    #: while the simulation runs does not stop it, and no permission is needed.
    ESTOP_KEYS_DEFAULT = True
    DEFAULT_ESTOP_KEYS = ("space",)
    KEY_FOCUS_HINT = " (click into the 3D view first)"
    CONNECT_EXAMPLE = "'with pib3.Webots() as sim:' or sim.connect()"
    #: Webots starts controllers without a terminal.
    STOP_ON_CTRL_C = False
    #: A button shows that the stop is armed, as on the robot: the one in the
    #: world (webots_button.py) or, if the world has none, the STOP window.
    ESTOP_BUTTON_DEFAULT = True
    STOP_EFFECT = "sim"

    #: Key codes Webots R2025a delivers to controllers (measured): Space 32,
    #: Enter 4, Numpad-0 as Insert 6 (NumLock off) or '0', letters upper-case.
    #: Esc never reaches a controller, so Space is the stop key here, the
    #: same key that works on the real robot.
    _WEBOTS_KEY_CODES = {"space": (32,), "enter": (4,), "kp_0": (6, 48),
                         "insert": (6,)}

    _shared: Optional[_Shared] = None           # set by the first connect()

    def __init__(
        self,
        step_ms: int = 50,
        realistic_motion: bool = True,
        estop_keys: Union[bool, str, Sequence[str]] = True,
        stop_button: Union[bool, str] = True,
    ):
        """
        Initialize Webots backend.

        Args:
            step_ms: Unused; kept so old code keeps running. The waypoint
                rate is ``run_trajectory(rate_hz=...)``.
            realistic_motion: Move like the real robot (150 deg/s, ramped,
                ``speed=`` honoured). False restores the proto's instant
                motors (about 1150 deg/s, no ramp).
            estop_keys: Emergency-stop keys, armed by the first motion
                command: True (default) = Space in the 3D view (Webots does
                not pass Esc to controllers); a key name or list for others;
                False for none (e.g. if your controller reads the keyboard
                itself).
            stop_button: Offer a STOP button to click while the stop is armed
                (default True, as on the robot). A world with a node
                ``DEF NOTAUS`` has its own button next to the robot; any
                other world gets the STOP window. False: neither.
        """
        super().__init__()
        self.step_ms = step_ms
        self.realistic_motion = realistic_motion
        if not realistic_motion:
            self._default_speed = None
            self.DEFAULT_ACCELERATION = None
            self.DEFAULT_DECELERATION = None
        # One motion profile per joint that was commanded (realistic_motion).
        self._ramps: Dict[str, _Ramp] = {}
        self._estop_keys_setting = estop_keys
        self._estop_button_setting = stop_button
        # Webots' controller API is not thread-safe: a stop from the key
        # listener's thread only marks the freeze, the main thread does it.
        self._pending_halt = False
        self._velocity_set: Dict[int, float] = {}
        self._keyboard = None
        self._estop_codes: Dict[int, str] = {}
        self._robot: Any = None                   # Webots' controller.Robot
        self._timestep: Any = None                # milliseconds
        self._motors: Dict[str, Any] = {}
        self._proximal_motors: Dict[str, Any] = {}
        # Perception subsystems (lazy, mirroring RealRobotBackend.camera/.ai)
        self._camera_subsystem: Optional["WebotsCameraSubsystem"] = None
        self._ai_subsystem: Optional["WebotsAISubsystem"] = None
        # How many blocking motor commands were issued (see diagnose()).
        self._blocking_calls = 0

    # ==================== SUBSYSTEM PROPERTIES ====================

    @property
    def camera(self) -> "WebotsCameraSubsystem":
        """
        RGB camera of the simulated robot — same contract as ``robot.camera``.

        The camera is mounted on the head in ``pib.proto``, so its view follows
        ``turn_head_motor`` and ``tilt_forward_motor``. That is what makes
        visual servoing in simulation a genuinely closed loop.

        Examples:
            >>> frame = sim.camera.get_frame()
            >>> img = frame.to_numpy()      # BGR, ready for OpenCV
        """
        if self._camera_subsystem is None:
            from .webots_camera import WebotsCameraSubsystem
            self._camera_subsystem = WebotsCameraSubsystem(self)
        return self._camera_subsystem

    @property
    def ai(self) -> "WebotsAISubsystem":
        """
        AI perception for the simulated robot — same contract as ``robot.ai``.

        Defaults to Webots ground-truth ``Recognition`` (perfect, instant, no
        model). Call ``sim.ai.set_model(AIModel.YOLO26N)`` to run a real network on
        the simulated frames instead; ``AIModel.HAND`` and ``AIModel.POSE_YOLO`` work the same
        way (see :mod:`pib3.backends.sim_ai`).

        Examples:
            >>> for det in sim.ai.get_detections():
            ...     print(det.label, det.bbox.center)
        """
        if self._ai_subsystem is None:
            from .webots_camera import WebotsAISubsystem
            self._ai_subsystem = WebotsAISubsystem(self)
        return self._ai_subsystem

    def set_joints(
        self,
        positions: PositionsType,
        unit: UnitType = "percent",
        async_: bool = False,
        timeout: Optional[float] = None,
        tolerance: Optional[float] = None,
        speed: Optional[float] = None,
    ) -> bool:
        """Same as :meth:`RobotBackend.set_joints`, plus a control-loop check.

        ``async_=False`` steps the simulator until the joint arrives. That is
        right for a scripted choreography and wrong inside a perception loop:
        each command burns many steps, so the loop crawls and the camera looks
        frozen. The symptom reads as "the simulation hangs", which sends people
        hunting in entirely the wrong place — so count them and say so once.
        """
        if not async_:
            self._blocking_calls += 1
            if self._blocking_calls == self.BLOCKING_CALL_LIMIT:
                hint(
                    "blocking-in-loop",
                    f"{self.BLOCKING_CALL_LIMIT} motor commands so far have "
                    "waited for the joint to arrive (async_=False, the "
                    "default).\n"
                    "  Inside a loop that stalls the simulation: every command "
                    "burns many steps, so the camera seems frozen.\n"
                    "  Fix, in loops:\n"
                    "      sim.set_joint(Joint.TURN_HEAD, value, async_=True)\n"
                    "  Keep the blocking form for scripted sequences, where "
                    "waiting is exactly what you want.",
                )
        return super().set_joints(
            positions, unit=unit, async_=async_, timeout=timeout,
            tolerance=tolerance, speed=speed,
        )

    def _to_backend_format(self, radians: np.ndarray) -> np.ndarray:
        """Webots motors take absolute radians."""
        return radians

    # Excursions smaller than this are floating-point residue, not intent:
    # clamp them silently. 1e-6 rad is 6e-5 degrees.
    POSITION_EPSILON_RAD = 1e-6

    @classmethod
    def _set_motor_position(cls, motor, value: float, name: str = "") -> None:
        """``motor.setPosition``, clamped to the motor's declared limits.

        Webots prints a console warning for any target outside
        ``[minPosition, maxPosition]``, however slightly. A sensor value a
        few 1e-10 past a limit would be enough, one warning per finger.

        Residue below ``POSITION_EPSILON_RAD`` is clamped silently; anything
        larger is clamped *and* logged, so a genuine out-of-range command
        still surfaces instead of being quietly swallowed.

        A motor with ``minPosition == maxPosition`` is unlimited in Webots
        and is left alone.
        """
        lo, hi = motor.getMinPosition(), motor.getMaxPosition()
        if lo != hi:
            clamped = min(max(value, lo), hi)
            overshoot = abs(clamped - value)
            if overshoot > cls.POSITION_EPSILON_RAD:
                logger.warning(
                    "Target %.4f rad for %s is outside [%.4f, %.4f]; "
                    "clamped to %.4f.",
                    value, name or "motor", lo, hi, clamped,
                )
            value = clamped
        motor.setPosition(value)

    def _from_backend_format(self, values: np.ndarray) -> np.ndarray:
        """Webots sensors give absolute radians."""
        return values

    def connect(self) -> None:
        """Take over the simulated robot. Does nothing if that was done already.

        A second object in the same program, or one made after the program's
        own ``controller.Robot()``, shares that robot: Webots allows only one.
        """
        if self._robot is not None:
            return
        try:
            import controller
        except ImportError:
            raise ImportError(
                "Webots controller module not found. This program has to be "
                "started by Webots, as the controller of the robot."
            ) from None

        Robot = controller.Robot
        supervisor = getattr(controller, "Supervisor", None)
        if supervisor is not None and issubclass(supervisor, Robot):
            Robot = supervisor           # the same robot, plus what a supervisor may do
        robot = getattr(Robot, "created", None) or Robot()
        shared = self._shared
        first = shared is None or shared.robot is not robot
        if first:
            shared = WebotsBackend._shared = _Shared(robot)
        shared.objects.add(self)
        self._robot = robot
        self._timestep = shared.timestep
        self._motors, self._proximal_motors = shared.motors, shared.proximal_motors
        self._ramps, self._velocity_set = shared.ramps, shared.velocity_set
        if first:
            self._find_motors(JOINT_TO_WEBOTS_MOTOR, self._motors)
            self._find_motors(FINGER_PROXIMAL_MOTORS, self._proximal_motors)
            self._reset_to_zero()
            # realistic_motion needs nothing from Webots here: the ramp runs in
            # _ramp_step. Motor.setAcceleration is deliberately NOT used - it
            # makes the joint overshoot its target (see _Ramp).
        self._activate_safety()

    def _find_motors(self, names: Dict[str, str], motors: Dict[str, Any]) -> None:
        """Look up the joints' Webots motors and switch on their position sensors."""
        for joint_name, motor_name in names.items():
            motor = self._robot.getDevice(motor_name)
            if motor is None:
                logger.warning(
                    "The simulated robot has no motor %r (joint %s). The world "
                    "uses another robot than pib3's pib.proto, or an old copy.",
                    motor_name, joint_name)
                continue
            motors[joint_name] = motor
            sensor = motor.getPositionSensor()
            if sensor is not None:
                sensor.enable(self._timestep)

    def _limits_for(self, name: str) -> Optional[Tuple[float, float]]:
        """The joint's range, as far as the simulated motor can turn.

        The wrists of the proto reach +-30 degrees, those of the robot
        +-90. The percent scale stays that of the robot.
        """
        bounds = super()._limits_for(name)
        motor = self._motors.get(name)
        if bounds is None or motor is None:
            return bounds
        lo, hi = motor.getMinPosition(), motor.getMaxPosition()
        if lo == hi:                                  # unlimited
            return bounds
        return max(bounds[0], lo), min(bounds[1], hi)

    def _set_motor_velocity(self, motor, speed_deg_s: Optional[float]) -> None:
        """Motor speed for position control; None = the proto's maximum."""
        vmax = motor.getMaxVelocity()
        value = vmax if speed_deg_s is None else math.radians(speed_deg_s)
        if vmax and vmax > 0:
            value = min(value, vmax)
        if self._velocity_set.get(id(motor)) != value:
            motor.setVelocity(value)
            self._velocity_set[id(motor)] = value

    # --- realistic motion: the servo's trapezoid, one time step at a time ---

    #: Below this distance (rad) a resting joint counts as arrived; 0.1 deg.
    RAMP_ARRIVED_RAD = math.radians(0.1)

    def _joint_motors(self, name: str):
        """The motor of a joint, and the coupled proximal finger motor."""
        yield self._motors[name]
        if name in self._proximal_motors:
            yield self._proximal_motors[name]

    @staticmethod
    def _clamp_to_motor(motor, value: float) -> float:
        lo, hi = motor.getMinPosition(), motor.getMaxPosition()
        return min(max(value, lo), hi) if lo != hi else value

    def _ramp_to(self, name: str, position: float, speed_deg_s: Optional[float]) -> None:
        """Give a joint a new target; the ramp moves it there step by step."""
        motor = self._motors[name]
        target = self._clamp_to_motor(motor, position)
        if abs(target - position) > self.POSITION_EPSILON_RAD:
            logger.warning(
                "Target %.4f rad for %s is outside [%.4f, %.4f]; clamped to %.4f.",
                position, name, motor.getMinPosition(), motor.getMaxPosition(), target)
        speed = speed_deg_s if speed_deg_s else self.DEFAULT_SPEED
        vmax = math.radians(speed)
        motor_max = motor.getMaxVelocity()
        if motor_max and motor_max > 0:
            vmax = min(vmax, motor_max)
        ramp = self._ramps.get(name)
        if ramp is None:
            self._ramps[name] = ramp = _Ramp(target, vmax)
        ramp.target, ramp.vmax = target, vmax
        self._ramp_output(name, ramp, self._sensor_value(name))

    def _sensor_value(self, name: str) -> Optional[float]:
        sensor = self._motors[name].getPositionSensor()
        return None if sensor is None else sensor.getValue()

    def _ramp_step(self, dt: float) -> None:
        """Advance every joint's profile by ``dt`` seconds of simulated time.

        The velocity a joint may have is ``min(vmax, sqrt(2 * dec * distance))``
        - exactly what lets it brake to a stop at the target - and it changes
        by at most ``acc * dt`` (faster) or ``dec * dt`` (slower) per step. The
        distance is measured with the joint's own sensor, so a joint that
        lags (a heavy arm against gravity) never runs ahead of its profile.
        A target that moves closer than the joint can stop (a control loop
        sending new targets) is passed and approached again, as the servo
        bricklet does; the profile never brakes harder than ``dec``.
        """
        if not self._ramps:
            return
        acc = math.radians(self.DEFAULT_ACCELERATION or self.DEFAULT_SPEED)
        dec = math.radians(self.DEFAULT_DECELERATION or self.DEFAULT_ACCELERATION
                           or self.DEFAULT_SPEED)
        for name, ramp in self._ramps.items():
            here = self._sensor_value(name)
            if here is None:
                continue
            d = ramp.target - here
            v = ramp.vel
            stop_dist = v * v / (2.0 * dec)
            moving_away = v != 0.0 and (d == 0.0 or (v > 0) != (d > 0))
            # One step of slack: on the braking curve stop_dist == |d|.
            too_fast = stop_dist > abs(d) + abs(v) * dt
            if v != 0.0 and (moving_away or too_fast) and abs(d) > self.RAMP_ARRIVED_RAD:
                # Brake through the target, then come back.
                ramp.past = True
                mag = max(0.0, abs(v) - dec * dt)
                ramp.vel = math.copysign(mag, v)
            else:
                ramp.past = False
                # The fastest speed this step from which braking by dec per
                # step still stops in time: v * dt + v^2 / (2 dec) <= |d|.
                # (The continuous sqrt(2 dec |d|) runs one step too fast.)
                brake = dec * dt
                want = min(ramp.vmax, math.sqrt(brake * brake + 2.0 * dec * abs(d)) - brake)
                if abs(v) <= want:
                    mag = min(want, abs(v) + acc * dt)
                else:   # slower move requested (speed=), brake to it
                    mag = max(want, abs(v) - dec * dt)
                ramp.vel = math.copysign(mag, d) if d != 0.0 else 0.0
            self._ramp_output(name, ramp, here)

    def _ramp_output(self, name: str, ramp: _Ramp, here: Optional[float]) -> None:
        """Hand the profile to Webots for the coming step.

        Webots' position control drives a motor towards ``setPosition`` at
        ``min(P * error, setVelocity)``. With the target as position and the
        profile's speed as limit the motor runs the profile and settles on
        the target from one side, without passing it. While braking through
        a target the position is the point where the joint will stand still.
        """
        if ramp.past and here is not None:
            dec = math.radians(self.DEFAULT_DECELERATION or self.DEFAULT_SPEED)
            setpoint = here + math.copysign(ramp.vel * ramp.vel / (2.0 * dec), ramp.vel)
        else:
            setpoint = ramp.target
        # Resting on the target, the limit is the move's speed: a joint that
        # lags behind still gets there. Moving, it is the profile's speed.
        limit = abs(ramp.vel) if ramp.vel != 0.0 else ramp.vmax
        limit = max(limit, 1e-6)    # setVelocity(0) would stop the motor for good
        for motor in self._joint_motors(name):
            motor.setPosition(self._clamp_to_motor(motor, setpoint))
            if self._velocity_set.get(id(motor)) != limit:
                motor.setVelocity(limit)
                self._velocity_set[id(motor)] = limit

    def _ramp_arrived(self, name: str) -> bool:
        """The joint's profile is done: not braking through its target."""
        ramp = self._ramps.get(name)
        return ramp is None or not ramp.past

    def _step_sim(self, duration_ms: Optional[int] = None) -> int:
        """``Robot.step`` that keeps the motion profiles running.

        Longer durations are split into basic time steps, because the profile
        has to see every one of them. Returns -1 when Webots ends the
        controller, like ``Robot.step``.
        """
        ts = int(self._timestep)
        ms = ts if duration_ms is None else int(duration_ms)
        if not self.realistic_motion or not self._ramps:
            return self._robot.step(ms)
        for _ in range(max(1, round(ms / ts))):
            self._ramp_step(ts / 1000.0)
            if self._robot.step(ts) == -1:
                return -1
        return 0

    def _steps_for(self, seconds: float) -> int:
        """Number of basic time steps in ``seconds`` of simulated time."""
        return max(1, int(math.ceil(seconds * 1000.0 / self._timestep)))

    def _halt_motion(self) -> None:
        """Freeze every motor at its current sensor position."""
        if self._robot is None:
            return
        if threading.current_thread() is not threading.main_thread():
            self._pending_halt = True
            return
        self._pending_halt = False
        # The stop freezes at once, as on the robot: no profile, no braking.
        ramping = bool(self._ramps)
        self._ramps.clear()
        for name, motor in self._motors.items():
            sensor = motor.getPositionSensor()
            if sensor is None:
                continue
            here = sensor.getValue()
            for m in self._joint_motors(name):
                if ramping:
                    # The ramp's last speed limit can be ~0: the joint could
                    # not hold its position against gravity with it.
                    self._set_motor_velocity(m, self.DEFAULT_SPEED)
                self._set_motor_position(m, here, name)

    def _apply_pending_halt(self) -> None:
        if self._pending_halt:
            self._halt_motion()

    def _broadcast_stop(self, reason: str) -> None:
        """Latch the program's other objects for this robot, too."""
        if self._shared is not None and self._shared.robot is self._robot:
            for other in list(self._shared.objects):
                if other is not self:
                    other._trigger_stop(reason, broadcast=False, freeze=False)

    # --- emergency-stop keys via Webots' keyboard ----------------------

    def _stop_button_title(self) -> str:
        return "Webots"

    def _open_stop_button(self, title: Optional[str] = None, wait: bool = True) -> bool:
        """Use the button that stands in the world; without one, open the window."""
        if self._stop_button is not None and self._stop_button.running:
            return True
        button = WorldStopButton.find(self._robot) if self._robot is not None else None
        if button is None:
            return super()._open_stop_button(title=title, wait=wait)
        button.arm()
        self._stop_button = button
        if self._stopped:
            button.notify_stopped(self._stop_reason or "")
        return True

    def _stop_triggers(self):
        triggers = ["click"]
        if self._estop_keys and self._estop_keys_ok and "space" in self._estop_keys:
            triggers.append("space3d")
        return triggers

    def _start_estop_keys(self, names) -> bool:
        """Read the stop keys from Webots' keyboard device (3D view focus)."""
        if self._robot is None:
            return False
        codes: Dict[int, str] = {}
        for name in names:
            if name in self._WEBOTS_KEY_CODES:
                for code in self._WEBOTS_KEY_CODES[name]:
                    codes[code] = name
            elif len(name) == 1:
                codes[ord(name.upper())] = name
            else:
                logger.warning(
                    "Webots does not pass the key %r to controllers; use "
                    "\"space\" (default), \"enter\" or a letter.", name)
        if not codes:
            return False
        keyboard = self._robot.getKeyboard()
        keyboard.enable(int(self._timestep))
        self._keyboard = keyboard
        self._estop_codes = codes
        self._estop_keys = tuple(names)
        return True

    def disable_estop_key(self) -> None:
        """Stop reading the emergency-stop keys."""
        if self._keyboard is not None:
            try:
                self._keyboard.disable()
            except Exception:
                pass
        self._keyboard = None
        self._estop_codes = {}
        self._estop_keys = ()

    def _poll_estop_keys(self) -> None:
        """Check the world's button and the stop keys; runs on the controller's thread."""
        button = self._stop_button
        if isinstance(button, WorldStopButton) and button.pressed() and not self._stopped:
            self.stop(reason="STOP button")
            return
        keyboard = self._keyboard
        if keyboard is None or self._stopped:
            return
        while True:
            key = keyboard.getKey()
            if key is None or key < 0:
                return
            name = self._estop_codes.get(key & 0xFFFF)
            if name is not None:
                self.stop(reason=f"{describe_keys([name])} key")
                return

    def _reset_to_zero(self) -> None:
        """Bring every joint to the proto's zero and wait until it is there.

        It is there already, except in a world that was saved after the robot
        had moved: Webots saves the joint angles, too.
        """
        self._robot.step(self._timestep)               # the sensors need a step
        zero = 0.01                                    # radians
        away = [name for name in self._motors if abs(self._sensor_value(name) or 0.0) > zero]
        if away:
            logger.warning(
                "This world was saved with moved joints (%s). pib3 moves them to "
                "zero first.", ", ".join(away))
        for name in self._motors:
            for motor in self._joint_motors(name):
                self._set_motor_position(motor, 0.0, name)
        for _ in range(self._steps_for(5.0)):
            if self._robot.step(self._timestep) == -1:
                return
            if all(abs(self._sensor_value(name) or 0.0) <= zero for name in self._motors):
                return
        logger.warning("Timeout waiting for motors to reach zero position.")

    def disconnect(self) -> None:
        """Finish speaking and release the emergency-stop hooks.

        The robot itself stays: the simulator owns it.
        """
        try:
            self._finish_audio()
        finally:
            self._deactivate_safety()

    @property
    def is_connected(self) -> bool:
        """Check if robot is initialized."""
        return self._robot is not None

    #: Blocking motor commands before we point out that a control loop wants
    #: async_=True. A scripted choreography legitimately makes dozens of
    #: blocking moves, so this is set well above that.
    BLOCKING_CALL_LIMIT = 60

    def diagnose(self) -> str:
        """Print a snapshot of everything that usually goes wrong, and return it.

        Built for a classroom: when something "just doesn't work", drop
        ``sim.diagnose()`` into the controller and read a few lines instead of
        guessing. It never raises and never changes the simulation.

        Examples:
            >>> with pib3.Webots() as sim:
            ...     sim.diagnose()
        """
        report = Report("pib3 diagnose — simulated robot")
        row = report.row

        row("connected", self.is_connected,
            "" if self.is_connected else "sim.connect(), or: with pib3.Webots() as sim:")
        row("time step", f"{self._timestep} ms" if self._timestep else "unknown")
        row("simulation time",
            f"{self._robot.getTime():.2f} s" if self.is_connected else "n/a",
            "0.00 s means you never called sim.step() — nothing can change"
            if self.is_connected and self._robot.getTime() <= 0 else "")
        row("emergency stop", f"ACTIVE ({self.stop_reason})" if self.stopped else "not active",
            "sim.resume() to continue on purpose" if self.stopped else "")

        cam = self._camera_subsystem
        if cam is None:
            row("camera", "never used",
                "sim.camera.get_frame() enables it on first use")
        else:
            row("camera device", "found" if cam.available else "MISSING",
                "" if cam.available else
                "no Camera node in the proto, or the world uses an old copy")
            if cam.available:
                row("resolution", f"{cam.width} x {cam.height}")
                row("frames served", cam.frame_count,
                    "0 means the camera never rendered — step the simulation"
                    if cam.frame_count == 0 else "")
                row("live view panel", "attached" if cam.display else "not attached",
                    "" if cam.display else
                    "sim.camera.show_on_display() shows it in the 3D view")

        ai = self._ai_subsystem
        if ai is None:
            row("ai", "never used", "sim.ai.set_model('recognition') to start")
        else:
            row("ai model", ai.model)
            try:
                n: object = len(ai.get_detections(latest_only=True))
            except Exception as exc:                       # never break diagnose
                n = f"error: {exc}"
            row("detections right now", n,
                "0 objects: is anything in view, and does that Solid set "
                "recognitionColors?" if n == 0 else "")

        row("blocking motor calls", self._blocking_calls,
            "high counts in a loop stall the simulation — use async_=True"
            if self._blocking_calls >= self.BLOCKING_CALL_LIMIT else "")
        return report.show()

    def step(self, duration_ms: Optional[int] = None) -> bool:
        """
        Advance the simulation by one time step.

        Motion calls (``set_joint``, ``run_trajectory``, …) step the simulator
        themselves, so most code never needs this. A **perception loop does**:
        the camera only renders a new image when simulated time moves forward.
        Without a ``step()`` the same frame is returned forever and the loop
        spins on stale data.

        Args:
            duration_ms: Milliseconds to advance. Defaults to the world's
                basic time step.

        Returns:
            True to keep going, False when Webots has asked the controller to
            terminate (window closed, simulation reset) — use it as the loop
            condition.

        Examples:
            >>> with pib3.Webots() as sim:
            ...     while sim.step():
            ...         for det in sim.ai.get_detections(latest_only=True):
            ...             sim.set_joint(Joint.TURN_HEAD, ..., async_=True)
        """
        self._ensure_connected("sim.step()")
        self._apply_pending_halt()
        ms = int(duration_ms if duration_ms is not None else self._timestep)
        alive = self._step_sim(ms) != -1
        self._poll_estop_keys()
        return alive

    def sleep(self, seconds: float) -> bool:
        """Let ``seconds`` of simulated time pass; see :meth:`RobotBackend.sleep`."""
        seconds = _check_number("seconds", seconds)
        self._ensure_connected("sim.sleep()")
        stopped_before = self._stopped
        # Half a time step early is as close as whole steps can get.
        end = self._clock() + seconds - self._timestep / 2000.0
        while self._clock() < end:
            if self._stopped and not stopped_before:
                self._apply_pending_halt()
                return False
            if not self.step():
                return False
        return not self._stopped

    def _clock(self) -> float:
        return self._robot.getTime()

    # Default timeout for waiting for motor stabilization (seconds)
    DEFAULT_GET_JOINTS_TIMEOUT = 5.0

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

        Lets the simulation run until none of them moves any more, then
        returns the positions of the same moment.

        For a finger, the sensor of the outer segment counts. The real robot
        bends both segments with one motor; here both always get the same
        target (see ``_set_joints_impl``).

        Args:
            motor_names: List of motor names to query. If None, returns all
                        available joints.
            timeout: Max simulated time to wait for the joints to rest
                    (seconds). None uses DEFAULT_GET_JOINTS_TIMEOUT (5.0s).
                    ``0`` reads the sensors at once without stepping, the way
                    the real robot answers: use it inside control loops.

        Returns:
            Dict mapping motor names to positions in radians.
        """
        if timeout is None:
            timeout = self.DEFAULT_GET_JOINTS_TIMEOUT
        names = [n for n in (self._motors if motor_names is None else motor_names)
                 if n in self._motors and self._motors[n].getPositionSensor() is not None]

        now = {name: self._sensor_value(name) for name in names}
        if timeout <= 0 or not names:
            return now
        # Several consecutive reads: a single one that does not change can be
        # the turning point of a joint that is still moving.
        resting = 0
        for _ in range(self._steps_for(timeout)):
            if self._step_sim() == -1:
                break
            self._poll_estop_keys()
            before, now = now, {name: self._sensor_value(name) for name in names}
            still = all(abs(now[n] - before[n]) < self.STABILITY_THRESHOLD_RAD for n in names)
            resting = resting + 1 if still else 0
            if resting >= self.STABILITY_CONSECUTIVE_READS:
                break
        return now

    def _set_joints_impl(
        self,
        positions_radians: Dict[str, float],
        velocity_centideg: Optional[int] = None,
    ) -> bool:
        """Set joint positions in absolute radians.

        For finger joints, both proximal and distal motors are set to the
        same position for coupled movement.

        Args:
            positions_radians: Dict mapping motor names to positions in radians.
            velocity_centideg: Speed in centidegrees/second (capped at the
                proto's maxVelocity). With ``realistic_motion`` the joint
                ramps up to it and brakes to a stop at the target; without,
                it is ``Motor.setVelocity`` and None = the proto's maximum.
        """
        if not self.is_connected:
            return False
        self._apply_pending_halt()
        speed = velocity_centideg / 100.0 if velocity_centideg is not None else None
        for name, position in positions_radians.items():
            if name in self._motors:
                self._send_target(name, position, speed)

        # Step simulation once to initiate movement
        self._step_sim()
        self._poll_estop_keys()
        return True

    def _send_target(self, name: str, position: float, speed: Optional[float]) -> None:
        """A new target (radians) for a joint, at ``speed`` deg/s."""
        logger.debug("Setting %s to %.4f rad", name, position)
        if self.realistic_motion:
            self._ramp_to(name, position, speed)
            return
        for motor in self._joint_motors(name):
            self._set_motor_velocity(motor, speed)
            self._set_motor_position(motor, position, name)

    def _verify_positions(
        self,
        target_positions: Dict[str, float],
        unit: str,
        timeout: float,
        tolerance: float,
    ) -> bool:
        """
        Verify joints reached target positions by stepping the simulation.

        Args:
            target_positions: Dict of target positions (in specified unit).
            unit: Unit of the target positions ("percent", "deg", or "rad").
            timeout: Max simulated time to wait (seconds): a laptop that
                simulates slower than real time must not give up while the
                joint is still on its way.
            tolerance: Acceptable error (in same unit).

        Returns:
            True if all joints are within tolerance.
        """
        targets = {name: self._to_radians(name, position, unit)
                   for name, position in target_positions.items() if name in self._motors}
        # The same percentage is another angle for each joint.
        tolerances = {name: abs(self._to_radians(name, tolerance, unit)
                                - self._to_radians(name, 0.0, unit)) for name in targets}

        def arrived(name: str) -> bool:
            here = self._sensor_value(name)
            # Inside the tolerance on the way THROUGH the target is not
            # arrived: the joint brakes beyond it and comes back.
            return here is None or (abs(here - targets[name]) <= tolerances[name]
                                    and self._ramp_arrived(name))

        # Look only after a step: the joint must get the chance to move, even
        # if it was within the tolerance before.
        stable_count = 0
        for _ in range(self._steps_for(timeout)):
            if self._stopped:
                self._apply_pending_halt()
                return False
            if self._step_sim() == -1:
                return False
            self._poll_estop_keys()
            stable_count = stable_count + 1 if all(map(arrived, targets)) else 0
            if stable_count >= self.VERIFY_CONSECUTIVE_READS:
                return True
        return False

    def _execute_waypoints(
        self,
        joint_names: List[str],
        waypoints: np.ndarray,
        rate_hz: float,
        progress_callback: Optional[Callable[[int, int], None]],
    ) -> bool:
        """Execute waypoints in Webots, at ``rate_hz`` in simulated time.

        The simulation runs in time steps (32 ms in pib3's world). Each step
        gets the waypoint that is due then, so the playback takes as long as
        on the robot, whatever the rate. Waypoints are in absolute radians.
        """
        columns = {name: i for i, name in enumerate(joint_names) if name in self._motors}
        total = len(waypoints)
        step = self._timestep / 1000.0
        steps = max(1, round(total / rate_hz / step))
        sent = 0
        for i in range(steps):
            if self._stopped:
                self._apply_pending_halt()
                logger.warning(f"Trajectory aborted at waypoint {sent}/{total} (emergency stop)")
                return False

            due = min(total, int(i * step * rate_hz + 1e-6) + 1)
            if i == steps - 1:
                due = total
            if due > sent:
                # A new target for the servo's ramp, as each waypoint is a
                # new position command on the robot.
                for name, column in columns.items():
                    self._send_target(name, waypoints[due - 1][column], self.default_speed)

            if self._step_sim() == -1:
                return False
            self._poll_estop_keys()

            while sent < due:
                sent += 1
                if progress_callback:
                    progress_callback(sent, total)

        return True

    # ==================== UNIFIED AUDIO OVERRIDES ====================

    def _is_webots(self) -> bool:
        """
        Webots backend returns True.

        This causes ROBOT and LOCAL_AND_ROBOT to resolve to LOCAL only,
        avoiding duplicate playback in simulation.
        """
        return True

    def _wait_for(self, event: threading.Event) -> None:
        """Let the simulation go on while pib speaks or plays a sound.

        On the robot a move goes on meanwhile. Webots' controller functions
        work on the main thread only; other threads just wait.
        """
        if self._robot is None or threading.current_thread() is not threading.main_thread():
            wait(event)
            return
        real, simulated = time.monotonic(), self._clock()
        while not event.is_set():
            ahead = (self._clock() - simulated) - (time.monotonic() - real)
            if ahead > 0:                          # Webots runs faster than real time
                event.wait(min(ahead, 0.1))
            elif not self.step():
                return
