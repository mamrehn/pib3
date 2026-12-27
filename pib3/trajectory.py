"""Trajectories: joint angles over time, and how a drawing becomes one."""

import json
import logging
from dataclasses import dataclass, field, replace
from datetime import datetime, timezone
from pathlib import Path
from typing import TYPE_CHECKING, Any, Callable, Dict, FrozenSet, List, Mapping, Optional, Sequence, Tuple, Union

import numpy as np

from .config import IKConfig, PaperConfig, TrajectoryConfig
from .kinematics import (
    ARM_JOINTS,
    DIRECTIONS,
    WEBOTS_MIRRORED_JOINTS,
    Tool,
    _check_arm,
    _hand,
    _solve,
    arm_limits,
    hand_tool,
    solve_path,
)
from .types import Joint, Sketch, Stroke

if TYPE_CHECKING:
    from .backends.base import RobotBackend

logger = logging.getLogger(__name__)

# Motor name mapping for URDF joints to Webots/real robot motor names
URDF_TO_MOTOR_NAME = {
    # Head
    0: 'turn_head_motor',
    1: 'tilt_forward_motor',
    # Left arm
    2: 'shoulder_vertical_left',
    3: 'shoulder_horizontal_left',
    4: 'upper_arm_left_rotation',
    5: 'elbow_left',
    6: 'lower_arm_left_rotation',
    7: 'wrist_left',
    # Left fingers
    8: 'thumb_left_opposition',
    9: 'thumb_left_stretch',
    10: 'thumb_left_stretch',
    11: 'index_left_stretch',
    12: 'index_left_stretch',
    13: 'middle_left_stretch',
    14: 'middle_left_stretch',
    15: 'ring_left_stretch',
    16: 'ring_left_stretch',
    17: 'pinky_left_stretch',
    18: 'pinky_left_stretch',
    # Right arm
    19: 'shoulder_vertical_right',
    20: 'shoulder_horizontal_right',
    21: 'upper_arm_right_rotation',
    22: 'elbow_right',
    23: 'lower_arm_right_rotation',
    24: 'wrist_right',
    # Right fingers
    25: 'thumb_right_opposition',
    26: 'thumb_right_stretch',
    27: 'thumb_right_stretch',
    28: 'index_right_stretch',
    29: 'index_right_stretch',
    30: 'middle_right_stretch',
    31: 'middle_right_stretch',
    32: 'ring_right_stretch',
    33: 'ring_right_stretch',
    34: 'pinky_right_stretch',
    35: 'pinky_right_stretch',
}


def _motor_name(name: Union[Joint, str]) -> str:
    """The motor that is meant by a Joint, or by its name: "turn_head" is "turn_head_motor"."""
    text = name.value if isinstance(name, Joint) else str(name).strip()
    member = Joint.__members__.get(text.upper())
    return member.value if member else text


@dataclass
class Trajectory:
    """Joint angles over time: one row (waypoint) per time step.

    Play it with ``robot.run_trajectory(trajectory)``, on the robot or in
    Webots. Angles are radians.

    Attributes:
        joint_names: The joint of each column: Joint members or motor names.
        waypoints: Array of shape (N, number of joints).
        metadata: Additional information (place of the paper, reached points, ...).
        coordinate_frame: Whose angles they are:

            - ``"model"``: those of pib3's arm model, which every robot
              converts to its own motors. Drawings are made this way, so the
              same file plays in Webots and on the real robot.
            - ``"robot"``: the numbers of the real robot's motors.
            - ``"webots"`` (default): the numbers of the motors in Webots.
              Attention with arms: the real robot gets the same numbers, but
              its shoulders, upper arms and wrists turn the other way.

            Fingers are converted in all cases (Webots counts them from open
            to closed, the robot from closed to open).
    """

    joint_names: List[str]
    waypoints: np.ndarray
    metadata: dict = field(default_factory=dict)
    # The default mirrors COORDINATE_FRAME, which is defined below as a class
    # constant and cannot be referenced here.
    coordinate_frame: str = "webots"

    # Constants
    FORMAT_VERSION = "1.1"          # 1.0 did not know the frame "model"
    UNIT = "radians"
    COORDINATE_FRAME = "webots"
    COORDINATE_FRAMES = ("model", "robot", "webots")

    def __post_init__(self):
        self.joint_names = [_motor_name(name) for name in self.joint_names]
        self.waypoints = np.asarray(self.waypoints, dtype=np.float64)
        if self.waypoints.size == 0:
            self.waypoints = self.waypoints.reshape(0, len(self.joint_names))
        elif self.waypoints.ndim == 1 and len(self.waypoints) == len(self.joint_names):
            self.waypoints = self.waypoints[np.newaxis]           # a single pose
        if self.waypoints.ndim != 2 or self.waypoints.shape[1] != len(self.joint_names):
            raise ValueError(
                f"waypoints must have one row per time step and one column per joint "
                f"({len(self.joint_names)}); got the shape {self.waypoints.shape}."
            )
        if self.coordinate_frame not in self.COORDINATE_FRAMES:
            raise ValueError(
                f"coordinate_frame must be one of {', '.join(self.COORDINATE_FRAMES)}; "
                f"got {self.coordinate_frame!r}."
            )

    def __repr__(self) -> str:
        arm = self.metadata.get("arm")
        rate = self.metadata.get("success_rate")
        return (
            f"Trajectory({len(self.waypoints)} waypoints, {len(self.joint_names)} joints"
            + (f", arm={arm}" if arm else "")
            + (f", success={rate:.0%}" if rate is not None else "")
            + ")"
        )

    def __len__(self) -> int:
        """Return number of waypoints."""
        return len(self.waypoints)

    def duration(self, rate_hz: float = 20.0) -> float:
        """Seconds that ``run_trajectory(..., rate_hz)`` needs for it."""
        if not rate_hz > 0:
            raise ValueError(f"rate_hz must be positive, got {rate_hz!r}")
        return len(self.waypoints) / rate_hz

    def hand_path(self, arm: Optional[str] = None, point: Optional[str] = None,
                  pen_length: Optional[float] = None) -> np.ndarray:
        """Where the hand goes: (N, 3) in mm from the middle of the torso.

        x counts backwards, y to pib's right, z up. For a drawing this is the
        tip that draws, so it can be looked at before the robot moves.

        Args:
            arm: ``"left"`` or ``"right"``; None: the arm of the drawing.
            point: Point of the hand (see :func:`pib3.solve_ik`); None: the one
                that the drawing was made for, else the index finger.
            pen_length: Length in mm of a pen in the hand; None: as in the
                drawing, or none.

        Raises:
            ValueError: if the trajectory does not move all six joints of an arm.
        """
        if arm is None:
            complete = [side for side, names in ARM_JOINTS.items() if set(names) <= set(self.joint_names)]
            arm = self.metadata.get("arm") or (complete[0] if complete else "left")
        lacking = [name for name in ARM_JOINTS[_check_arm(arm)] if name not in self.joint_names]
        if lacking:
            raise ValueError(f"This trajectory does not move the whole {arm} arm; missing: {', '.join(lacking)}.")
        if point is None:
            point = self.metadata.get("grip_style", "index_finger")
            if pen_length is None and self.metadata.get("pen_length") is not None:
                pen_length = 1000.0 * self.metadata["pen_length"]
        model = convert_waypoints(self.joint_names, self.waypoints, self.coordinate_frame, "model")
        columns = [self.joint_names.index(name) for name in ARM_JOINTS[arm]]
        return _hand(arm, model[:, columns], hand_tool(arm, point, pen_length))[0]

    def to_webots_format(self) -> np.ndarray:
        """The waypoints as angles of the motors in Webots (radians)."""
        return convert_waypoints(self.joint_names, self.waypoints, self.coordinate_frame, "webots")

    def to_robot_format(self) -> np.ndarray:
        """The waypoints as angles of the real robot's motors (centidegrees).

        ``robot.run_trajectory()`` does this by itself, and knows more: the
        finger ranges and the directions of the robot it is connected to.
        """
        angles = convert_waypoints(self.joint_names, self.waypoints, self.coordinate_frame, "robot")
        return np.round(np.degrees(angles) * 100).astype(int)

    def to_json(self, path: Union[str, Path]) -> None:
        """Save the trajectory to a JSON file, for :meth:`from_json`."""
        data = {
            "format_version": self.FORMAT_VERSION,
            "unit": self.UNIT,
            "coordinate_frame": self.coordinate_frame,
            "joint_names": self.joint_names,
            "waypoints": self.waypoints.tolist(),
            "metadata": {**self.metadata, "created_at": datetime.now(timezone.utc).isoformat()},
        }
        with open(path, "w", encoding="utf-8") as f:
            json.dump(data, f, indent=2)

    @classmethod
    def from_json(cls, path: Union[str, Path]) -> "Trajectory":
        """Load a trajectory from a JSON file.

        Checks the file first, so a malformed one says what is wrong with it.

        Raises:
            ValueError: if the file does not hold a trajectory.
        """
        with open(path, encoding="utf-8") as f:
            data = json.load(f)

        if not isinstance(data, dict):
            raise ValueError(
                f"Trajectory file {path} must contain a JSON object at the top level, "
                f"got {type(data).__name__}."
            )

        # Version guard: unknown future versions may carry incompatible fields.
        version = str(data.get("format_version") or "1.0")
        if version not in ("1.0", cls.FORMAT_VERSION):
            logger.warning(
                f"Trajectory {path} was written with format_version={version!r}; "
                f"this package expects {cls.FORMAT_VERSION!r}. Proceeding, but "
                f"field semantics may not match."
            )

        unit = data.get("unit")
        if unit is not None and unit != cls.UNIT:
            raise ValueError(
                f"Unsupported trajectory unit {unit!r} (expected {cls.UNIT!r})."
            )

        # Accept legacy "points"/"link_names" aliases but require one to exist.
        joint_names = data.get("joint_names", data.get("link_names"))
        if joint_names is None:
            raise ValueError(
                f"Trajectory file {path} is missing 'joint_names' (or legacy 'link_names')."
            )
        if not isinstance(joint_names, list) or not all(isinstance(n, str) for n in joint_names):
            raise ValueError(
                f"Trajectory file {path}: 'joint_names' must be a list of strings."
            )

        raw_waypoints = data.get("waypoints", data.get("points"))
        if raw_waypoints is None:
            raise ValueError(
                f"Trajectory file {path} is missing 'waypoints' (or legacy 'points')."
            )

        metadata = data.get("metadata", {})
        if not isinstance(metadata, dict):
            raise ValueError(
                f"Trajectory file {path}: 'metadata' must be an object, "
                f"got {type(metadata).__name__}."
            )

        try:
            trajectory = cls(
                joint_names=joint_names,
                waypoints=raw_waypoints,
                metadata=metadata,
                coordinate_frame=data.get("coordinate_frame", cls.COORDINATE_FRAME),
            )
        except (TypeError, ValueError) as e:
            raise ValueError(f"Trajectory file {path}: {e}") from e
        if version == "1.0" and metadata.get("source") == "pib3" and "tcp_link" in metadata:
            trajectory = _upgrade_drawing(trajectory, path)
        return trajectory

    def validate(self, backend: "RobotBackend") -> List[Dict]:
        """
        Check all waypoints against a backend's joint limits.

        Returns a list of violations. An empty list means the trajectory
        is fully within limits.

        Args:
            backend: The robot (or simulator) whose joint limits count.

        Returns:
            List of dicts, each describing a violation:
            ``{"waypoint": int, "joint": str, "value": float,
              "min": float, "max": float}``. The numbers are those that the
            backend's motors would get, in radians.

        Examples:
            >>> traj = pib3.generate_trajectory("drawing.png")
            >>> with pib3.Robot(host="...") as robot:
            ...     violations = traj.validate(robot)
            ...     if violations:
            ...         print(f"{len(violations)} limit violations found!")
            ...         for v in violations[:5]:
            ...             print(f"  wp {v['waypoint']}: {v['joint']} = "
            ...                   f"{v['value']:.3f} rad, limits [{v['min']:.3f}, {v['max']:.3f}]")
            ...     else:
            ...         robot.run_trajectory(traj)
        """
        # Check the values that will actually be commanded.
        commanded = backend._trajectory_to_backend_radians(
            self.joint_names, self.waypoints, source_frame=self.coordinate_frame
        )
        violations = []
        for j, name in enumerate(self.joint_names):
            bounds = backend._limits_for(name)
            if bounds is None:
                continue
            lo, hi = bounds
            column = commanded[:, j]
            for i in np.flatnonzero((column < lo - 1e-6) | (column > hi + 1e-6)):
                violations.append({
                    "waypoint": int(i),
                    "joint": name,
                    "value": float(column[i]),
                    "min": lo,
                    "max": hi,
                })
        return violations


def convert_waypoints(
    joint_names: Sequence[str],
    waypoints: np.ndarray,
    source: str,
    target: str,
    target_limits: Optional[Mapping[str, Mapping[str, float]]] = None,
    mirrored: Optional[FrozenSet[str]] = None,
) -> np.ndarray:
    """Waypoints of one ``coordinate_frame`` as angles of another.

    Fingers keep how far they are open. Shoulders, upper arms and wrists turn
    the other way in Webots than in the arm model. Only from ``"webots"`` to
    ``"robot"`` the arms' angles are passed on as they are: every trajectory
    made by hand is labelled ``"webots"``, and its numbers go to the motors.

    Args:
        joint_names: The joint of each column.
        waypoints: Array (N, number of joints) in radians.
        source: Frame of the waypoints: ``"model"``, ``"robot"`` or ``"webots"``.
        target: Frame wanted.
        target_limits: The target's joint ranges, if they are not pib3's own.
        mirrored: Arm joints that the target counts the other way than the arm
            model, if that is known better than by its name.
    """
    from .backends.base import load_joint_limits

    def ranges(frame):
        return load_joint_limits(f"joint_limits_{'webots' if frame == 'webots' else 'robot'}.yaml")

    source_limits = ranges(source)
    if target_limits is None:
        target_limits = ranges(target)
    if source == target or (source, target) == ("webots", "robot"):
        mirrored = frozenset()
    elif mirrored is None:
        mirrored = WEBOTS_MIRRORED_JOINTS if "webots" in (source, target) else frozenset()
    arm_joints = {name for names in ARM_JOINTS.values() for name in names}

    out = np.array(waypoints, dtype=np.float64, copy=True)
    for column, name in enumerate(joint_names):
        if name in mirrored:
            out[:, column] *= -1.0
        elif name not in arm_joints:
            a, b = source_limits.get(name) or {}, target_limits.get(name) or {}
            low, high, to_low, to_high = a.get("min"), a.get("max"), b.get("min"), b.get("max")
            if None in (low, high, to_low, to_high) or (low, high) == (to_low, to_high) or low == high:
                continue
            # Only fingers have different ranges: keep the opened share.
            out[:, column] = to_low + (out[:, column] - low) / (high - low) * (to_high - to_low)
    return out


def _upgrade_drawing(trajectory: Trajectory, path) -> Trajectory:
    """A drawing that pib3 computed before 0.4: label it as what it is.

    Its arm angles are those of the arm model, but the file calls them
    Webots angles; so Webots turned four of the six joints the wrong way.
    """
    logger.warning(
        "%s was made by an older pib3: its picture is mirrored, and the fingertip was assumed "
        "18 cm away from where it is. Compute the drawing again from the picture.", path,
    )
    fingers = convert_waypoints(trajectory.joint_names, trajectory.waypoints, "webots", "robot")
    return replace(trajectory, waypoints=fingers, coordinate_frame="model")


def _wrap_angles(q: np.ndarray) -> np.ndarray:
    """Map revolute angles into [-pi, pi); the pose of the arm is unchanged."""
    return (np.asarray(q, dtype=float) + np.pi) % (2.0 * np.pi) - np.pi


def _within_motor_limits(q_arm: np.ndarray, motor_names: Sequence[str]) -> bool:
    """Whether every angle (radians) of an arm is one that its servo can reach."""
    limits = arm_limits("left" if motor_names[0].endswith("left") else "right")
    return bool(np.all((q_arm >= limits[0] - 1e-6) & (q_arm <= limits[1] + 1e-6)))


# ==================== single targets ====================


def _tool_from_offset(tool_offset) -> Tool:
    """The SDK's tool (the middle of the hand) moved by ``tool_offset``.

    ``tool_offset`` is an SE3 or three numbers, in meters, in the directions of
    the SDK's tool.
    """
    offset = np.asarray(getattr(tool_offset, "t", tool_offset), dtype=float).reshape(-1)
    if offset.shape != (3,):
        raise ValueError("tool_offset must be an SE3 or three numbers [x, y, z] in meters.")
    x, y, z = 1000.0 * offset
    return Tool((-z, -x, y - 42.3), (0.0, 0.0, -1.0))


def verify_ik(
    arm: str,
    xyz_mm: Sequence[float],
    tool_offset: Any = None,
    config: Optional[IKConfig] = None,
) -> Tuple[Optional[np.ndarray], float, bool]:
    """Can the hand reach this place? The short form of :func:`pib3.solve_ik`.

    Nothing moves. :func:`pib3.solve_ik` also says why a place cannot be
    reached, and where the finger points then.

    Args:
        arm: ``"left"`` or ``"right"``.
        xyz_mm: Target ``[x, y, z]`` in millimetres from the middle of the
            torso (the frame of the pib SDK): x backwards, y to pib's right,
            z up.
        tool_offset: Another point of the hand: its distance from the SDK's
            tool point, in meters (an SE3 or three numbers). ``(0, 0, 0)``
            asks for the same point as ``pib_sdk.kinematics.ik``. None: the
            tip of the index finger, or of the pencil if ``config`` says so.
        config: Optional IKConfig (its ``arm`` is overridden by ``arm``).

    Returns:
        (q_deg, position_error_mm, success). ``q_deg`` is the 6 arm-joint angles
        in degrees as the arm model counts, shoulder first, or None on failure.
        ``position_error_mm`` is how far the hand would be from the target;
        infinite on failure.

    Examples:
        >>> from pib3 import verify_ik
        >>> q_deg, err_mm, ok = verify_ik("left", [-300, -200, 400])
        >>> print(ok, round(err_mm, 3), q_deg)
    """
    if config is None:
        config = IKConfig(arm=arm)
    if tool_offset is None:
        tool = hand_tool(arm, config.grip_style, _in_mm(config.pen_length))
    else:
        tool = _tool_from_offset(tool_offset)
        hand_tool(arm)                                   # a wrong arm gets its message
    target = np.asarray(xyz_mm, dtype=float).reshape(-1)
    if target.shape != (3,) or not np.isfinite(target).all():
        raise ValueError(f"xyz_mm must be three numbers [x, y, z], got {xyz_mm!r}.")
    solution = _solve(arm, target, tool, tolerance_mm=1000.0 * config.tolerance)
    if not solution:
        return None, float("inf"), False
    return solution.angles_deg, solution.error_mm, True


def _in_mm(meters: Optional[float]) -> Optional[float]:
    return None if meters is None else 1000.0 * meters


# ==================== drawings ====================

# Where the paper lies if nobody says it, by how high it lies: (height, x, y)
# of its middle in mm, for the left arm. With the index finger the forearm must
# come from above, which works best beside pib; a fist with a pencil writes in
# front of the chest. The finger or pencil is as steep there as it can be.
_PAPER_PLACES = {
    "index_finger": ((0, -200, -340), (100, -200, -400), (200, -220, -440), (300, -340, -400), (400, -380, -320)),
    "pencil_grip": ((100, -250, -170), (200, -260, -140), (300, -320, -160), (365, -340, -180), (450, -380, -220)),
}
_PAPER_HEIGHT = 0.2

# The fingers while drawing, in percent open.
_GRIPS = {
    "index_finger": {"index": 100.0, "thumb_opposition": 0.0, "other": 0.0},
    "pencil_grip": {"index": 36.0, "thumb_opposition": 36.0, "other": 36.0},     # closed around the pencil
}


def _place_paper(paper: PaperConfig, arm: str, grip_style: str) -> PaperConfig:
    """The paper with a place for everything that the configuration leaves open."""
    height = _PAPER_HEIGHT if paper.height_z is None else paper.height_z
    heights, xs, ys = np.array(_PAPER_PLACES[grip_style], dtype=float).T / 1000.0
    start_x = float(np.interp(height, heights, xs)) - paper.size / 2.0 if paper.start_x is None else paper.start_x
    center_y = paper.center_y
    if center_y is None:
        center_y = float(np.interp(height, heights, ys)) * (1.0 if arm == "left" else -1.0)
    return replace(paper, start_x=start_x, center_y=center_y, height_z=height)


def _map_to_3d(
    u: float,
    v: float,
    paper: PaperConfig,
) -> Tuple[float, float, float]:
    """Where a point (u, v) of the picture lies on the paper: x, y, z in meters.

    The top of the picture (v = 0) is the edge far from pib, its left side is
    on pib's left: pib sees its drawing upright.
    """
    right, down = (u - 0.5) * paper.size * paper.drawing_scale, (v - 0.5) * paper.size * paper.drawing_scale
    turn = np.radians(paper.rotation)
    if turn:
        right, down = (right * np.cos(turn) + down * np.sin(turn), down * np.cos(turn) - right * np.sin(turn))
    # x counts backwards: the far edge has the smallest x.
    return paper.start_x + paper.size / 2.0 + down, paper.center_y + right, paper.height_z


def _interpolate_stroke_points(
    stroke: Stroke,
    density: float = 0.01,
) -> List[Tuple[float, float]]:
    """Interpolate stroke points for smooth motion.

    A closed stroke gets its closing segment (last point back to the first);
    without it every circle or letter "o" kept a gap. Shared corner points
    appear once, not twice, so the arm does not pause at every vertex.
    """
    points = stroke.points
    if len(points) < 2:
        return [(points[0, 0], points[0, 1])] if len(points) == 1 else []
    if stroke.closed and len(points) >= 3 and not np.allclose(points[0], points[-1]):
        points = np.vstack([points, points[:1]])

    path = []
    for i in range(len(points) - 1):
        p1 = points[i]
        p2 = points[i + 1]
        dist = np.linalg.norm(p2 - p1)
        n_steps = max(2, int(dist / density) + 1)
        for k, s in enumerate(np.linspace(0, 1, n_steps)):
            if i > 0 and k == 0:
                continue  # same as the previous segment's last point
            interp = p1 + s * (p2 - p1)
            path.append((float(interp[0]), float(interp[1])))

    return path


def _pen_path(sketch: Sketch, config: TrajectoryConfig, paper: PaperConfig) -> np.ndarray:
    """The way of the tip (N, 3) in meters: down onto the paper, along a stroke, up, over."""
    travel = 0.005                  # a step in the air is longer than one on the paper
    rest = 4                        # the arm lags behind: wait until the tip is on the paper

    def between(a, b):
        steps = max(1, int(np.ceil(np.linalg.norm(b - a) / travel)))
        return [a + (b - a) * k / steps for k in range(1, steps + 1)]

    lift = np.array([0.0, 0.0, paper.lift_height])
    path: List[np.ndarray] = []
    for stroke in sketch.strokes:
        dense = _interpolate_stroke_points(stroke, config.point_density)
        if not dense:
            continue
        line = [np.array(_map_to_3d(u, v, paper)) for u, v in dense]
        path += between(path[-1], line[0] + lift) if path else [line[0] + lift]
        if paper.lift_height > 0:
            path += [path[-1]] * rest + between(path[-1], line[0]) + [line[0]] * rest
        path += line
        if paper.lift_height > 0:
            path += [line[-1]] * rest + between(line[-1], line[-1] + lift)
    return np.array(path).reshape(-1, 3)


def _start_angles(initial_q, arm: str) -> Optional[np.ndarray]:
    """The six arm angles (radians) that ``initial_q`` means, or None."""
    names = ARM_JOINTS[arm]
    if initial_q is None:
        return None
    if isinstance(initial_q, Trajectory):
        if not len(initial_q):
            return None
        last = convert_waypoints(initial_q.joint_names, initial_q.waypoints[-1:],
                                 initial_q.coordinate_frame, "model")[0]
        initial_q = dict(zip(initial_q.joint_names, last))
    if isinstance(initial_q, Mapping):
        given = {(k.value if isinstance(k, Joint) else k): v for k, v in initial_q.items()}
        if not all(name in given for name in names):
            return None                     # e.g. the drawing before was one of the other arm
        return np.array([float(given[name]) for name in names])
    array = np.asarray(initial_q, dtype=np.float64)
    if array.shape != (len(URDF_TO_MOTOR_NAME),):
        raise ValueError(
            f"initial_q array has the shape {array.shape}, expected "
            f"({len(URDF_TO_MOTOR_NAME)},); a dict by joint name is easier."
        )
    first = {name: i for i, name in sorted(URDF_TO_MOTOR_NAME.items(), reverse=True)}
    return array[[first[name] for name in names]]


def _hand_pose(arm: str, grip_style: str) -> Dict[str, float]:
    """The fingers while drawing, in radians as the real robot counts them."""
    grip = _GRIPS[grip_style]
    share = {
        f"thumb_{arm}_opposition": grip["thumb_opposition"],
        f"thumb_{arm}_stretch": grip["other"],
        f"index_{arm}_stretch": grip["index"],
        f"middle_{arm}_stretch": grip["other"],
        f"ring_{arm}_stretch": grip["other"],
        f"pinky_{arm}_stretch": grip["other"],
    }
    return {name: float(np.pi * (percent / 100.0 - 0.5)) for name, percent in share.items()}


def _check_drawing_config(config: TrajectoryConfig) -> None:
    paper, ik = config.paper, config.ik
    if ik.arm not in ARM_JOINTS:
        raise ValueError(f"IKConfig.arm must be 'left' or 'right', got {ik.arm!r}.")
    if ik.grip_style not in _GRIPS:
        raise ValueError(f"IKConfig.grip_style must be one of {', '.join(_GRIPS)}; got {ik.grip_style!r}.")
    for name, value, low, high in (
        ("PaperConfig.size", paper.size, 0.0, 2.0),
        ("PaperConfig.drawing_scale", paper.drawing_scale, 0.0, 1.0),
        ("TrajectoryConfig.point_density", config.point_density, 0.0, 1.0),
    ):
        if not low < value <= high:
            raise ValueError(f"{name} must be more than {low:g} and at most {high:g}, got {value!r}.")
    if not 0.0 <= paper.lift_height <= 1.0:
        raise ValueError(f"PaperConfig.lift_height must be between 0 and 1 (meters), got {paper.lift_height!r}.")


def sketch_to_trajectory(
    sketch: Sketch,
    config: Optional[TrajectoryConfig] = None,
    progress_callback: Optional[Callable[[int, int, bool], None]] = None,
    initial_q: Optional[Union[np.ndarray, Dict[str, float], "Trajectory"]] = None,
) -> Trajectory:
    """
    Turn strokes into the movement of an arm that draws them.

    The tip of the index finger (or of a pencil in the fist, see
    :class:`~pib3.IKConfig`) follows the strokes on a sheet of paper, points
    down as far as the arm can, and is lifted between strokes. The top of the
    picture is the edge of the paper that is far from pib.

    Args:
        sketch: The strokes, for example from :func:`~pib3.image_to_sketch`.
        config: Paper, arm and pen settings. None: the defaults.
        progress_callback: Called after each computed arm pose with
            ``(done, total, reached)``.
        initial_q: Where the arm is before, so that it begins close to there:
            the trajectory drawn before, a dict of joint angles in radians
            (``robot.get_joints(unit="rad")`` of the real robot), or an array
            with all 36 joints of the 3D model. None: the most comfortable pose.

    Returns:
        Trajectory for one arm and its hand. ``metadata["paper_config"]`` says
        where the paper has to lie, in meters from the middle of the torso.

    Raises:
        ValueError: if the sketch is empty or the configuration is invalid.
        RuntimeError: if the arm reaches no point of the drawing.

    Examples:
        >>> from pib3 import image_to_sketch, sketch_to_trajectory
        >>> sketch = image_to_sketch("drawing.png")
        >>> trajectory = sketch_to_trajectory(sketch)
        >>> trajectory.to_json("output.json")

        >>> # One drawing after the other
        >>> first = sketch_to_trajectory(sketch1)
        >>> second = sketch_to_trajectory(sketch2, initial_q=first)
    """
    if config is None:
        config = TrajectoryConfig()
    _check_drawing_config(config)
    if not sketch.total_points():
        raise ValueError(
            "There is nothing to draw: the sketch has no strokes. If it comes from a picture, "
            "look at ImageConfig: threshold, min_contour_length and min_contour_points decide "
            "what counts as a line."
        )
    arm, grip_style = config.ik.arm, config.ik.grip_style
    paper = _place_paper(config.paper, arm, grip_style)
    path = _pen_path(sketch, config, paper)
    total = len(path)

    def progress(done: int, ok: bool) -> None:
        if progress_callback:
            progress_callback(done, total, ok)

    q, reached = solve_path(
        arm, 1000.0 * path, hand_tool(arm, grip_style, _in_mm(config.ik.pen_length)),
        pointing=np.array(DIRECTIONS["down"]),
        start=_start_angles(initial_q, arm),
        tolerance_mm=1000.0 * config.ik.tolerance,
        progress=progress,
    )
    count = int(reached.sum())
    place = (f"start_x={paper.start_x:.3f}, center_y={paper.center_y:.3f}, height_z={paper.height_z:.3f}, "
             f"size={paper.size:.3f}")
    if not count:
        raise RuntimeError(
            f"The {arm} arm reaches no point of the drawing. The paper is out of its reach: {place} "
            "(meters from the middle of the torso; x counts backwards, so in front of pib it is "
            "negative). Leave start_x and center_y at None to let pib3 choose the place."
        )
    if count < total:
        logger.warning(
            "%d of %d points of the drawing are out of the %s arm's reach; the pen goes as close as "
            "it can. The paper: %s. A smaller size or another place helps.",
            total - count, total, arm, place,
        )

    hand = _hand_pose(arm, grip_style)
    return Trajectory(
        joint_names=[*ARM_JOINTS[arm], *hand],
        waypoints=np.hstack([q, np.tile(list(hand.values()), (total, 1))]),
        coordinate_frame="model",
        metadata={
            "source": "pib3",
            "robot_model": "pib",
            "arm": arm,
            "grip_style": grip_style,
            "pen_length": config.ik.pen_length,
            "total_points": total,
            "success_count": count,
            "fail_count": total - count,
            "success_rate": count / total,
            "paper_config": {
                "start_x": paper.start_x,
                "size": paper.size,
                "center_y": paper.center_y,
                "height_z": paper.height_z,
                "drawing_scale": paper.drawing_scale,
                "rotation": paper.rotation,
            },
        },
    )
