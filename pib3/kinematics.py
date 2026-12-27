"""pib's arms in numbers: where the hand is, and how it gets somewhere.

Plain arithmetic: no robot, no Webots and no other package than numpy.

Positions are millimetres in the **torso frame**, which the pib SDK uses too:

==== ==========================================================
x    backwards: a point in front of pib has a **negative** x
y    to pib's right: its left hand is at a negative y
z    up; the shoulders are at z = 480, pib's base is at z = -355
==== ==========================================================

Angles are those of the arm model that the pib SDK ships (a Denavit-Hartenberg
model, see :mod:`pib3.dh_model`). Motors may count the other way round: in
Webots shoulders, upper arms and wrists do (:data:`WEBOTS_MIRRORED_JOINTS`), and
on some real robots one of the shoulder joints. ``robot.move_hand()`` and
``robot.run_trajectory()`` convert that by themselves.

Examples:
    >>> from pib3 import solve_ik, forward_kinematics
    >>> solution = solve_ik("left", [-300, -200, 400])   # 30 cm in front, 20 cm to the left
    >>> if solution:
    ...     print(solution.angles)
    ...     print(forward_kinematics("left", solution.angles))
"""

from dataclasses import dataclass
from functools import lru_cache
from typing import Callable, Dict, FrozenSet, List, Mapping, NamedTuple, Optional, Sequence, Set, Tuple, Union

import numpy as np

from .types import Joint

#: The six joints of an arm, shoulder first: the order of the arm model.
ARM_JOINTS: Dict[str, Tuple[str, ...]] = {
    side: (
        f"shoulder_vertical_{side}",
        f"shoulder_horizontal_{side}",
        f"upper_arm_{side}_rotation",
        f"elbow_{side}",
        f"lower_arm_{side}_rotation",
        f"wrist_{side}",
    )
    for side in ("left", "right")
}

#: Joints whose motor in Webots turns the other way than the arm model says.
WEBOTS_MIRRORED_JOINTS = frozenset(
    name for names in ARM_JOINTS.values() for i, name in enumerate(names) if i in (0, 1, 2, 5)
)

# The Denavit-Hartenberg table of the pib SDK (mm and radians). The arms differ
# in the sign of the last d and in the zero of the forearm rotation.
_D = {"left": (-59.0, 0.0, 216.3, 0.0, -242.0, -2.7),
      "right": (-59.0, 0.0, 216.3, 0.0, -242.0, 2.7)}
_A = (0.0, 0.0, -21.0, 21.0, 15.0, -45.2)
_ALPHA = (np.pi / 2, np.pi / 2, np.pi / 2, np.pi / 2, np.pi / 2, -np.pi / 2)
_OFFSET = {"left": (0.0, 0.0, np.pi / 2, np.pi / 4, 3 * np.pi / 2, 0.0),
           "right": (0.0, 0.0, np.pi / 2, np.pi / 4, np.pi / 2, 0.0)}

# What the joints can do on the robot and in Webots: the elbow stops at -45
# degrees, the wrist at 30 in Webots (the pib SDK allows it 45).
_LIMITS_DEG = ((-90, 90), (-90, 90), (-90, 90), (-45, 90), (-90, 90), (-30, 30))

# The pose that the solver likes best among all that reach the target: the
# upper arm hangs, the elbow is bent.
_COMFORT_DEG = {"left": (-60, 60, 0, 45, 0, 0), "right": (60, -60, 0, 45, 0, 0)}
_COMFORT_WEIGHT = 0.15        # per radian; the direction of the finger has 1
_INERTIA = 4.0                # along a path: how much the arm resists turning
_FINEST = 0.01                # mm; the solver does not get closer than this for sure

# pib's body (mm, from its 3D model): the torso as a box, neck and head as an
# upright cylinder, which holds the head whichever way it looks. And how close
# the arm's axis may come to them: half the thickness of the forearm.
_TORSO = np.array([[-107.0, 102.0], [-150.0, 150.0], [-300.0, 560.0]])
_HEAD_AXIS, _HEAD_RADIUS, _HEAD_HEIGHT = np.array([7.6, 0.0]), 120.0, (560.0, 810.0)
_ARM_RADIUS = 30.0

#: Directions by name, for ``pointing``.
DIRECTIONS: Dict[str, Tuple[float, float, float]] = {
    "forward": (-1.0, 0.0, 0.0), "backward": (1.0, 0.0, 0.0),
    "left": (0.0, -1.0, 0.0), "right": (0.0, 1.0, 0.0),
    "up": (0.0, 0.0, 1.0), "down": (0.0, 0.0, -1.0),
}


class Tool(NamedTuple):
    """The point of the hand that shall go somewhere, seen from the wrist.

    Attributes:
        position: Where it is in the frame of the wrist, in mm.
        direction: Unit vector in which it points.
    """

    position: Tuple[float, float, float]
    direction: Tuple[float, float, float]


# Measured at pib's 3D model. The wrist's z axis points to the forearm, its x
# axis out of the back of the hand; the fingers lean 10 degrees to the thumb.
_LEAN = (float(np.sin(np.radians(10))), float(np.cos(np.radians(10))))
_INDEX_TIP = {"left": (36.3, -51.9, -182.5), "right": (36.5, 52.4, -182.6)}
_PALM = {"left": (15.0, 0.0, -65.0), "right": (15.0, 0.0, -65.0)}
_FIST = {"left": (20.0, 50.0, -60.0), "right": (20.0, -46.0, -60.0)}   # below the little finger

#: How far a pencil in the fist stands out below the little finger, in mm.
DEFAULT_PENCIL_LENGTH = 50.0

#: The points of a hand that :func:`solve_ik` can bring somewhere.
HAND_POINTS = ("index_finger", "palm", "pencil_grip")


def hand_tool(arm: str, point: Union[str, Tool] = "index_finger", pen_length: Optional[float] = None) -> Tool:
    """The point of the hand that is meant, as a :class:`Tool`.

    Args:
        arm: ``"left"`` or ``"right"``.
        point: ``"index_finger"`` (its tip, with the finger stretched),
            ``"palm"`` (where a held object is) or ``"pencil_grip"`` (the tip
            of a pencil in the fist, below the little finger). A :class:`Tool`
            of your own is taken as it is.
        pen_length: Length in mm of a pen that goes on from there: beyond the
            fingertip (None: no pen), or out of the fist (None: 50 mm).
    """
    _check_arm(arm)
    if isinstance(point, Tool):
        return point
    left = -1.0 if arm == "left" else 1.0
    if point == "index_finger":
        start, direction, length = _INDEX_TIP[arm], (0.0, left * _LEAN[0], -_LEAN[1]), 0.0
    elif point == "palm":
        start, direction, length = _PALM[arm], (0.0, 0.0, -1.0), 0.0
    elif point == "pencil_grip":
        start, direction, length = _FIST[arm], (0.0, -left, 0.0), DEFAULT_PENCIL_LENGTH
    else:
        raise ValueError(f"Unknown point of the hand {point!r}. Use one of: {', '.join(HAND_POINTS)}.")
    if pen_length is not None:
        length = float(pen_length)
        if not np.isfinite(length) or length < 0:
            raise ValueError(f"pen_length must be 0 or more, got {pen_length!r}.")
    return Tool(_triple(np.add(start, np.multiply(length, direction))), direction)


def _triple(values) -> Tuple[float, float, float]:
    x, y, z = values
    return float(x), float(y), float(z)


def _check_arm(arm: str) -> str:
    if arm not in ARM_JOINTS:
        raise ValueError(f"arm must be 'left' or 'right', got {arm!r}.")
    return arm


def _translation(x: float, y: float, z: float) -> np.ndarray:
    out = np.eye(4)
    out[:3, 3] = x, y, z
    return out


@lru_cache(maxsize=None)
def _shoulder(arm: str) -> np.ndarray:
    """Where the arm starts, in the torso frame (the SDK's ``base``)."""
    quarter = np.array([[1.0, 0, 0, 0], [0, 0, -1.0, 0], [0, 1.0, 0, 0], [0, 0, 0, 1.0]])
    if arm == "right":
        return _translation(7.3, 0, 480.5) @ quarter @ _translation(0, 0, -160)
    half = np.diag([-1.0, -1.0, 1.0, 1.0])
    return half @ _translation(-7.3, 0, 480.5) @ quarter @ _translation(0, 0, -160)


def _link_frames(arm: str, q: np.ndarray) -> List[np.ndarray]:
    """The frames of all links for N arm poses: seven arrays (N, 4, 4)."""
    frame = np.broadcast_to(_shoulder(arm), (len(q), 4, 4))
    frames = [frame]
    for i in range(6):
        angle = q[:, i] + _OFFSET[arm][i]
        c, s = np.cos(angle), np.sin(angle)
        ca, sa = np.cos(_ALPHA[i]), np.sin(_ALPHA[i])
        link = np.zeros((len(q), 4, 4))
        link[:, 0, 0], link[:, 0, 1], link[:, 0, 2], link[:, 0, 3] = c, -s * ca, s * sa, _A[i] * c
        link[:, 1, 0], link[:, 1, 1], link[:, 1, 2], link[:, 1, 3] = s, c * ca, -c * sa, _A[i] * s
        link[:, 2, 1], link[:, 2, 2], link[:, 2, 3], link[:, 3, 3] = sa, ca, _D[arm][i], 1.0
        frame = frame @ link
        frames.append(frame)
    return frames


def _hand(arm: str, q: np.ndarray, tool: Tool) -> Tuple[np.ndarray, np.ndarray]:
    """Position (N, 3) and direction (N, 3) of the tool for N arm poses (rad)."""
    wrist = _link_frames(arm, q)[-1]
    return wrist[:, :3, :3] @ np.array(tool.position) + wrist[:, :3, 3], wrist[:, :3, :3] @ np.array(tool.direction)


def _hand_and_jacobians(arm: str, q: np.ndarray, tool: Tool):
    """Like :func:`_hand`, with the derivatives (N, 3, 6) of both by the angles."""
    frames = _link_frames(arm, q)
    wrist = frames[-1]
    position = wrist[:, :3, :3] @ np.array(tool.position) + wrist[:, :3, 3]
    direction = wrist[:, :3, :3] @ np.array(tool.direction)
    axes = np.stack([f[:, :3, 2] for f in frames[:-1]], axis=1)
    centres = np.stack([f[:, :3, 3] for f in frames[:-1]], axis=1)
    by_position = np.cross(axes, position[:, None, :] - centres)
    by_direction = np.cross(axes, direction[:, None, :])
    return position, direction, by_position.transpose(0, 2, 1), by_direction.transpose(0, 2, 1)


def joints_mirrored_in(rest_pose: Mapping[str, float]) -> FrozenSet[str]:
    """Shoulder joints that a robot counts the other way than the arm model.

    Robots differ in how their shoulder servos are mounted. The rest pose they
    store tells which way they turn: the arms hang in it, with the hands not
    behind the body. If the arm model shows something else for these angles,
    one shoulder joint (or both) must be turned round.

    Args:
        rest_pose: The angles in radians by joint name.

    Returns:
        The names of the joints to turn round; empty if the pose fits the
        model, or fits nothing.
    """
    mirrored: Set[str] = set()
    for arm, names in ARM_JOINTS.items():
        q = np.array([rest_pose.get(name, 0.0) for name in names], dtype=float)
        for turned in ((), (0,), (1,), (0, 1)):
            signs = np.ones(6)
            signs[list(turned)] = -1.0
            frames = _link_frames(arm, (q * signs)[None])
            shoulder, elbow, wrist = (frames[i][0, :3, 3] for i in (1, 4, 5))
            if elbow[2] < shoulder[2] - 150.0 and wrist[0] < elbow[0] + 30.0:
                mirrored.update(names[i] for i in turned)
                break
    return frozenset(mirrored)


# Where the camera is with the head straight (mm, from the pib SDK), and its
# axes as columns: x to pib's left, y up, z forward.
_CAMERA_PLACE = np.array([-91.0, 0.0, 643.6])
_CAMERA_AXES = np.array([[0.0, 0.0, -1.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])


def camera_to_base(point_camera: Sequence[float]) -> np.ndarray:
    """A place seen from the camera, in the torso frame (both in mm).

    Only right while the head looks straight ahead: the camera turns with it.

    Args:
        point_camera: ``[x, y, z]``: x to pib's **left**, y **up**, z forward,
            from the camera. In the image, x grows to the right and y
            downwards, so both change their sign.

    Returns:
        ``[x, y, z]`` as for :func:`solve_ik`: x backwards, y to pib's right,
        z up, from the middle of the torso.

    Examples:
        >>> camera_to_base([0, 0, 500])           # 50 cm straight ahead of the camera
        array([-591. ,    0. ,  643.6])
    """
    return _CAMERA_AXES @ _check_point(point_camera, "point_camera") + _CAMERA_PLACE


def base_to_camera(point_base: Sequence[float]) -> np.ndarray:
    """The opposite of :func:`camera_to_base`: a place of the torso frame, seen from the camera."""
    return (_check_point(point_base, "point_base") - _CAMERA_PLACE) @ _CAMERA_AXES


# ==================== the solver ====================


def arm_limits(arm: str) -> np.ndarray:
    """Smallest and largest angle of the six joints (2, 6), in radians.

    What the arm can do, and not more than the robot's calibrated ranges.
    """
    from .backends.base import load_joint_limits

    lower, upper = np.radians(np.array(_LIMITS_DEG, dtype=float)).T
    calibrated = load_joint_limits("joint_limits_robot.yaml")
    for i, name in enumerate(ARM_JOINTS[_check_arm(arm)]):
        found = calibrated.get(name) or {}
        if found.get("min") is not None and found.get("max") is not None:
            lower[i] = max(lower[i], min(found["min"], found["max"]))
            upper[i] = min(upper[i], max(found["min"], found["max"]))
    return np.array([lower, np.maximum(lower, upper)])


def _newton_step(q, jacobian, hessian, gradient, error, limits, damping=1.0, largest=0.35):
    """One step for N poses: remove ``error``, and lower the cost as far as that allows.

    A joint that would leave its range stays where it is; the step is then
    computed again for the other joints.
    """
    lower, upper = limits
    free = np.ones(q.shape, dtype=bool)
    for _ in range(6):
        on = free.astype(float)
        h = hessian * on[:, :, None] * on[:, None, :] + np.eye(6) * (1.0 - on)[:, :, None]
        j = jacobian * on[:, None, :]
        solved = np.linalg.solve(h, np.concatenate([j.transpose(0, 2, 1), (gradient * on)[:, :, None]], axis=2))
        h_j, h_g = solved[:, :, :3], solved[:, :, 3]
        push = np.linalg.solve(j @ h_j + damping * np.eye(3),
                               error[:, :, None] + j @ h_g[:, :, None])
        step = ((h_j @ push)[:, :, 0] - h_g) * on
        leaves = free & (((q + step < lower) & (q <= lower + 1e-9)) | ((q + step > upper) & (q >= upper - 1e-9)))
        if not leaves.any():
            break
        free &= ~leaves
    size = np.abs(step).max(axis=1, keepdims=True)
    return np.clip(q + step * np.minimum(1.0, largest / np.maximum(size, 1e-12)), lower, upper)


def _settle(arm, targets, q, tool, pointing, limits, rounds=16, exact_rounds=40, inertia=0.0, comfort=None):
    """Bring N poses to their targets (mm). Returns (angles, error in mm, cost).

    First the pose gets close to ``comfort`` while the hand goes to the target;
    then only the position counts, which gets the last millimetres at the edge
    of the arm's reach. ``inertia`` holds the pose back to where it started.
    """
    if comfort is None:
        comfort = np.radians(_COMFORT_DEG[arm])
    weight = _COMFORT_WEIGHT ** 2
    q = np.clip(np.array(q, dtype=float), limits[0], limits[1])
    before = q
    for _ in range(rounds):
        position, direction, by_position, by_direction = _hand_and_jacobians(arm, q, tool)
        hessian = np.broadcast_to((weight + inertia + 1e-3) * np.eye(6), (len(q), 6, 6))
        gradient = weight * (q - comfort) + inertia * (q - before)
        if pointing is not None:
            hessian = hessian + by_direction.transpose(0, 2, 1) @ by_direction
            gradient = gradient + np.einsum("nki,nk->ni", by_direction, direction - pointing)
        q = _newton_step(q, by_position, hessian, gradient, targets - position, limits)

    left = np.arange(len(q))
    for _ in range(exact_rounds):
        position, _, by_position, _ = _hand_and_jacobians(arm, q[left], tool)
        error = targets[left] - position
        far = np.linalg.norm(error, axis=1) > 1e-3
        if not far.any():
            break
        left = left[far]
        q[left] = _newton_step(q[left], by_position[far], np.broadcast_to(np.eye(6), (len(left), 6, 6)),
                               np.zeros((len(left), 6)), error[far], limits)

    position, direction = _hand(arm, q, tool)
    cost = weight * ((q - comfort) ** 2).sum(axis=1)
    if pointing is not None:
        cost = cost + ((direction - pointing) ** 2).sum(axis=1)
    return q, np.linalg.norm(targets - position, axis=1), cost


@lru_cache(maxsize=16)
def _sampled_poses(arm: str, tool: Tool, count: int = 20000):
    """Arm poses spread evenly over the whole range, with where the hand is then.

    The solver starts from those that are close already. No random numbers: the
    same target always gives the same angles.
    """
    lower, upper = np.radians(np.array(_LIMITS_DEG, dtype=float)).T
    ratio = 1.0
    for _ in range(60):                       # x**7 = x + 1: the "golden ratio" for 6 numbers
        ratio = (1.0 + ratio) ** (1.0 / 7.0)
    steps = ratio ** -np.arange(1.0, 7.0)
    q = lower + (upper - lower) * ((0.5 + np.outer(np.arange(1, count + 1), steps)) % 1.0)
    position, direction = _hand(arm, q, tool)
    discomfort = ((q - np.radians(_COMFORT_DEG[arm])) ** 2).sum(axis=1)
    return q, position, direction, discomfort


def _start_poses(arm, target, tool, pointing, count):
    q, position, direction, discomfort = _sampled_poses(arm, tool)
    distance = np.linalg.norm(position - target, axis=1) + 10.0 * discomfort
    if pointing is not None:
        distance = distance + 60.0 * ((direction - pointing) ** 2).sum(axis=1)
    return q[np.argpartition(distance, count)[:count]]


def _gap_to_body(points: np.ndarray) -> np.ndarray:
    """How far places (..., 3) are from pib's torso and head, in mm; 0 inside."""
    centre, half = _TORSO.mean(axis=1), np.ptp(_TORSO, axis=1) / 2.0
    torso = np.linalg.norm(np.maximum(np.abs(points - centre) - half, 0.0), axis=-1)
    beside = np.linalg.norm(points[..., :2] - _HEAD_AXIS, axis=-1) - _HEAD_RADIUS
    above = np.maximum(points[..., 2] - _HEAD_HEIGHT[1], _HEAD_HEIGHT[0] - points[..., 2])
    head = np.hypot(np.maximum(beside, 0.0), np.maximum(above, 0.0))
    return np.minimum(torso, head)


def _touches_body(arm: str, q: np.ndarray, tool: Tool) -> np.ndarray:
    """Whether forearm or hand would go through pib's torso or head, for N poses.

    The tip itself may touch them.
    """
    frames = _link_frames(arm, q)
    elbow, wrist = frames[4][:, :3, 3], frames[5][:, :3, 3]
    tip = _hand(arm, q, tool)[0]
    points = [elbow + (wrist - elbow) * part for part in (0.0, 1 / 3, 2 / 3, 1.0)]
    points += [wrist + (tip - wrist) * part for part in (1 / 3, 2 / 3)]
    return (_gap_to_body(np.stack(points, axis=1)) < _ARM_RADIUS).any(axis=1) | (_gap_to_body(tip) == 0.0)


def _way_through_body(arm: str, start: np.ndarray, ends: np.ndarray, tool: Tool) -> np.ndarray:
    """Whether the arm would go through pib's torso or head on its way to N poses.

    All joints start together and turn equally fast, as the robot's do. An arm
    that touches the body already may leave it.
    """
    step = np.radians(3.0)
    ends = np.atleast_2d(ends)
    count = int(np.ceil(np.abs(ends - start).max() / step)) + 1
    turned = step * np.arange(count)[None, :, None]
    way = start + np.clip((ends - start)[:, None, :], -turned, turned)
    touches = _touches_body(arm, way.reshape(-1, 6), tool).reshape(len(ends), count)
    return (touches & ~np.logical_and.accumulate(touches, axis=1)).any(axis=1)


def _solutions(arm, target, tool, pointing, limits, start=None, tolerance=1.0, count=12):
    """The different arm poses that bring the tool to ``target``, best first.

    Returns (angles (N, 6), error (N,)) of those that get there without going
    into the body, and of all tried ones: angles, error, reached, blocked.
    """
    comfort = np.radians(_COMFORT_DEG[arm])
    if start is not None:
        # Stay close to where the arm is, and get only a little more comfortable.
        comfort = 0.75 * start + 0.25 * comfort

    def search(starts, rounds, exact_rounds):
        q, error, cost = _settle(arm, np.broadcast_to(target, (len(starts), 3)), starts, tool, pointing, limits,
                                 rounds, exact_rounds, comfort=comfort)
        order = np.lexsort((cost, error > tolerance))
        q, error = q[order], error[order]
        return q, error, error <= tolerance, _touches_body(arm, q, tool)

    starts = _start_poses(arm, target, tool, pointing, count)
    tried = search(starts if start is None else np.vstack([start, starts]), 16, 40)
    sampled = _sampled_poses(arm, tool)[1]
    if not (tried[2] & ~tried[3]).any() and ((sampled - target) ** 2).sum(axis=1).min() < 200.0 ** 2:
        # Comfort and wishes can draw every pose into the body, or to a limit
        # where it gets stuck. Take many different ones, and only bring the
        # hand to the place. (Farther away than that, there is nothing.)
        tried = search(_start_poses(arm, target, tool, None, 200), 0, 15)
    q, error, reached, blocked = tried
    kept: List[int] = []
    for i in np.flatnonzero(reached & ~blocked):
        if all(np.abs(q[i] - q[k]).max() > 0.05 for k in kept):
            kept.append(int(i))
    if start is not None and kept:
        kept = [kept[i] for i in np.argsort(_way_through_body(arm, start, q[kept], tool), kind="stable")]
    return (q[kept], error[kept], *tried)


def _seem_reachable(arm, targets, tool, limits, tolerance, count=6):
    """A quick look at many places at once: whether the arm gets there from the closest sampled poses."""
    q, position = _sampled_poses(arm, tool)[:2]
    closest = [np.argpartition(((position - target) ** 2).sum(axis=1), count)[:count] for target in targets]
    q, error, _ = _settle(arm, np.repeat(targets, count, axis=0), q[np.concatenate(closest)], tool, None, limits,
                          rounds=0, exact_rounds=12)
    return ((error <= tolerance) & ~_touches_body(arm, q, tool)).reshape(-1, count).any(axis=1)


@dataclass(frozen=True)
class IKSolution:
    """What :func:`solve_ik` found. True in an ``if`` when the target is reached.

    Attributes:
        arm: ``"left"`` or ``"right"``.
        reached: Whether the hand gets there.
        angles: Degrees of the arm model by joint name. If the target is not
            reached: the pose that comes closest.
        position: Where the point of the hand is with these angles (mm).
        direction: Unit vector in which it points then.
        error_mm: How far that is from the target.
        reason: Why the target cannot be reached; empty if it is.
    """

    arm: str
    reached: bool
    angles: Dict[str, float]
    position: Tuple[float, float, float]
    direction: Tuple[float, float, float]
    error_mm: float
    reason: str = ""

    def __bool__(self) -> bool:
        return self.reached

    @property
    def angles_deg(self) -> np.ndarray:
        """The six angles in degrees, shoulder first."""
        return np.array(list(self.angles.values()))


def _check_point(value: Union[Sequence[float], np.ndarray], what: str = "xyz_mm") -> np.ndarray:
    try:
        point = np.asarray(value, dtype=float).reshape(-1)
    except (TypeError, ValueError):
        point = np.empty(0)
    if point.shape != (3,) or not np.isfinite(point).all():
        raise ValueError(f"{what} must be three numbers [x, y, z], got {value!r}.")
    return point


def _check_pointing(pointing: Union[str, Sequence[float], np.ndarray, None]) -> Optional[np.ndarray]:
    if pointing is None:
        return None
    if isinstance(pointing, str):
        if pointing.lower() not in DIRECTIONS:
            raise ValueError(f"Unknown direction {pointing!r}. Use one of: {', '.join(DIRECTIONS)}, "
                             "or a vector [x, y, z].")
        return np.array(DIRECTIONS[pointing.lower()])
    vector = _check_point(pointing, "pointing")
    length = np.linalg.norm(vector)
    if length < 1e-9:
        raise ValueError("pointing must not be [0, 0, 0].")
    return vector / length


def _arm_angles(arm: str, angles: Union[Mapping, Sequence[float], np.ndarray],
                missing: Optional[float] = None) -> np.ndarray:
    """Six angles in degrees, from a dict by joint or from a sequence."""
    names = ARM_JOINTS[_check_arm(arm)]
    if isinstance(angles, Mapping):
        given = {(key.value if isinstance(key, Joint) else str(key)): value for key, value in angles.items()}
        lacking = [name for name in names if given.get(name, missing) is None]
        if lacking:
            raise ValueError(f"The {arm} arm needs all six joints; missing: {', '.join(lacking)}.")
        angles = [given.get(name, missing) for name in names]
    values = np.asarray(angles, dtype=float).reshape(-1)
    if values.shape != (6,) or not np.isfinite(values).all():
        raise ValueError(f"The {arm} arm has six joints; got {values.size} angles.")
    return values


def forward_kinematics(
    arm: str,
    angles: Union[Mapping, Sequence[float], np.ndarray],
    point: Union[str, Tool] = "index_finger",
    pen_length: Optional[float] = None,
) -> np.ndarray:
    """Where a point of the hand is, for given joint angles.

    Args:
        arm: ``"left"`` or ``"right"``.
        angles: Degrees of the arm model: a dict by joint (other joints in
            it are ignored), or six numbers, shoulder first.
        point: ``"index_finger"`` (the tip), ``"palm"`` or ``"pencil_grip"``.
        pen_length: Length in mm of a pen in the hand, see :func:`hand_tool`.

    Returns:
        ``[x, y, z]`` in mm from the middle of the torso: x backwards, y to
        pib's right, z up.

    Examples:
        >>> forward_kinematics("left", [0, 0, 0, 0, 0, 0]).round()
        array([  13., -716.,  822.])
    """
    q = np.radians(_arm_angles(arm, angles))
    return _hand(arm, q[None], hand_tool(arm, point, pen_length))[0][0]


def solve_ik(
    arm: str,
    xyz_mm: Union[Sequence[float], np.ndarray],
    point: Union[str, Tool] = "index_finger",
    pointing: Union[str, Sequence[float], np.ndarray, None] = None,
    start: Union[Mapping, Sequence[float], np.ndarray, None] = None,
    pen_length: Optional[float] = None,
    tolerance_mm: float = 1.0,
) -> IKSolution:
    """Joint angles that bring a point of the hand to a place.

    Respects the joints' limits and keeps out of pib's torso and head. The same
    question always gets the same answer. Nothing moves; to move the hand, use
    ``robot.move_hand()``.

    Args:
        arm: ``"left"`` or ``"right"``.
        xyz_mm: The place, in mm from the middle of the torso: x backwards (a
            place in front of pib has a negative x), y to pib's right, z up.
        point: Which point of the hand shall be there: ``"index_finger"``
            (the tip of the stretched finger), ``"palm"`` or
            ``"pencil_grip"``; or a :class:`Tool` of your own.
        pointing: Where the finger (or pencil) should point, as far as the
            arm can: ``"down"``, ``"up"``, ``"forward"``, ``"backward"``,
            ``"left"``, ``"right"`` or a vector. None: the most comfortable
            arm pose.
        start: Where the arm is (angles as for :func:`forward_kinematics`):
            it then turns as little as possible, and on its way there not
            through pib's torso or head if another pose avoids that.
        pen_length: Length in mm of a pen in the hand, see :func:`hand_tool`.
        tolerance_mm: How far from the place still counts as reached.

    Returns:
        An :class:`IKSolution`, true if the place is reached.

    Raises:
        ValueError: for an unknown arm, point or direction, or a malformed place.

    Examples:
        >>> solution = solve_ik("left", [-300, -200, 400])
        >>> if solution:
        ...     print({name: round(angle) for name, angle in solution.angles.items()})
        ... else:
        ...     print(solution.reason)
    """
    target = _check_point(xyz_mm)
    tool = hand_tool(arm, point, pen_length)
    return _solve(arm, target, tool, _check_pointing(pointing),
                  None if start is None else np.radians(_arm_angles(arm, start)), tolerance_mm)


def _solve(arm, target, tool, pointing=None, start=None, tolerance_mm=1.0) -> IKSolution:
    limits = arm_limits(arm)
    tolerance_mm = max(_FINEST, tolerance_mm)
    found, errors, q, error, reached, blocked = _solutions(arm, target, tool, pointing, limits, start, tolerance_mm)
    reason = ""
    if len(found):
        best, off = found[0], errors[0]
    else:
        nearest = int(np.argmin(np.where(reached & blocked, -1.0, error)))
        best, off = q[nearest], error[nearest]
        if np.abs(target).max() < 2.0:
            reason = "these look like metres, but pib3 counts in millimetres"
        elif reached[nearest]:
            reason = "the arm would have to go through pib's body"
        else:
            reason = f"out of the {arm} arm's reach: {off:.0f} mm are missing"
    position, direction = _hand(arm, best[None], tool)
    return IKSolution(
        arm=arm,
        reached=bool(len(found)),
        angles=dict(zip(ARM_JOINTS[arm], (float(a) for a in np.degrees(best)))),
        position=_triple(position[0]),
        direction=_triple(direction[0]),
        error_mm=float(off),
        reason=reason,
    )


def solve_path(
    arm: str,
    targets: Union[Sequence[Sequence[float]], np.ndarray],
    tool: Tool,
    pointing: Optional[np.ndarray] = None,
    start: Optional[np.ndarray] = None,
    tolerance_mm: float = 1.0,
    spacing_mm: float = 5.0,
    progress: Optional[Callable[[int, bool], None]] = None,
) -> Tuple[np.ndarray, np.ndarray]:
    """Joint angles (N, 6) in radians that lead the tool along N places (mm).

    Follows the path with every arm pose that reaches its beginning, and keeps
    the one that gets along best: an elbow that starts high may have to stop
    where one that starts low can go on. The arm turns as little as possible
    from place to place; finger direction and comfort follow gently.
    ``progress`` is called with (places done, reached) after every step.

    Returns:
        (angles, reached): the angles, and for each place whether the hand gets
        there. Where it does not, the angles are those that come closest.
    """
    targets = np.asarray(targets, dtype=float).reshape(-1, 3)
    if not len(targets):
        return np.empty((0, 6)), np.empty(0, dtype=bool)
    limits = arm_limits(arm)
    tolerance_mm = max(_FINEST, tolerance_mm)

    # Some places along the path, close enough that the arm turns only a little
    # from one to the next.
    way = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(targets, axis=0), axis=1))])
    knots = [0]
    for i in range(1, len(targets)):
        if way[i] - way[knots[-1]] >= spacing_mm or i == len(targets) - 1:
            knots.append(i)

    # The first place that the arm can reach, and all its poses there.
    for first in [*np.flatnonzero(_seem_reachable(arm, targets[knots], tool, limits, tolerance_mm)), 0]:
        poses, _, tried, off, *_ = _solutions(arm, targets[knots[first]], tool, pointing, limits, start,
                                              tolerance_mm, 24)
        if len(poses):
            break
    else:
        return np.tile(tried[np.argmin(off)], (len(targets), 1)), np.zeros(len(targets), dtype=bool)

    followed = np.empty((len(knots), len(poses), 6))
    followed[: first + 1] = q = poses
    missed, cost, lost = np.zeros(len(poses)), np.zeros(len(poses)), False
    if start is not None:
        cost += 20.0 * ((poses - start) ** 2).max(axis=1)
    for k in range(first + 1, len(knots)):
        there = np.broadcast_to(targets[knots[k]], (len(q), 3))
        moved, error, effort = _settle(arm, there, q, tool, pointing, limits,
                                       rounds=16 if lost else 3, exact_rounds=8, inertia=_INERTIA)
        failed = (error > tolerance_mm) | _touches_body(arm, moved, tool)
        turned = np.abs(moved - q).max(axis=1)
        missed += failed
        cost += effort + 20.0 * turned ** 2
        lost = bool(failed.any())
        followed[k] = q = moved
        if progress is not None:
            progress(knots[k] + 1, not failed.all())
    track = followed[:, np.lexsort((cost, missed))[0]]

    # Between those places the angles hardly bend: put the hand onto the path,
    # starting from the straight line between two poses.
    guess = np.stack([np.interp(way, way[knots], track[:, joint]) for joint in range(6)], axis=1)
    q, error, _ = _settle(arm, targets, guess, tool, None, limits, rounds=0, exact_rounds=12)
    return q, (error <= tolerance_mm) & ~_touches_body(arm, q, tool)
