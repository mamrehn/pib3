"""pib's arms as models of Peter Corke's Robotics Toolbox for Python.

The Denavit-Hartenberg parameters are those of ``pib_DH.py`` in the pib SDK. Use
these models for what the toolbox can do and pib3 cannot: plots, Jacobians,
other solvers. pib3 itself does not need them: :func:`pib3.solve_ik` and
:func:`pib3.forward_kinematics` compute with the same parameters, faster, and
know the joints' limits, pib's torso and where the fingertip is.

The toolbox is not installed with pib3::

    pip install "pib3[toolbox] @ git+https://github.com/mamrehn/pib3.git"

Lengths are millimetres in the torso frame (see :mod:`pib3.kinematics`): the
models' ``base`` puts the shoulder into it, and their ``tool`` is the middle of
the hand.
"""

from typing import Dict, Literal, Optional, Tuple

import numpy as np

from ._compat import ensure_numpy2_compat

# Restore numpy<2 attributes that older toolboxes use, before importing them.
ensure_numpy2_compat()

try:
    from roboticstoolbox import DHRobot, RevoluteDH
    from spatialmath import SE3
except ImportError as exc:
    raise ImportError(
        f"pib3.dh_model needs the Robotics Toolbox ({exc}). Install it with: "
        'pip install "pib3[toolbox] @ git+https://github.com/mamrehn/pib3.git". '
        "pib3.solve_ik() and pib3.forward_kinematics() work without it."
    ) from exc

# Re-exported for backward compatibility: they do not need the toolbox.
from .kinematics import base_to_camera, camera_to_base  # noqa: F401
from .types import DEFAULT_MOTOR_SETTINGS, MOTOR_GROUPS  # noqa: F401

# From the camera to the middle of the torso (mm), with the head straight: from
# the SDK. The camera's axes are x to pib's left, y up, z forward.
CAMERA_TRANSFORM = SE3.Tx(-91) * SE3.Tz(643.6) * SE3.Rz(-np.pi / 2) * SE3.Rx(np.pi / 2)

# From the wrist to the middle of the hand (mm), from the SDK.
DEFAULT_TOOL_TRANSFORM = SE3.Rz(-np.pi / 2) * SE3.Tz(-42.3) * SE3.Rx(np.pi / 2)


class PibLeft(DHRobot):
    """pib's left arm. ``PibLeft().fkine(q)`` takes the angles in radians.

    Attributes:
        qz: All angles 0.
        q_observe: The hand in front of the chest, at the height of the shoulders.
        q_rest: The arm hangs beside the body.
    """

    def __init__(self, tool: Optional[SE3] = None):
        pi = np.pi

        # DH parameters (in mm) from expert calibration
        d = [-59, 0, 216.3, 0, -242, -2.7]
        a = [0, 0, -21, 21, 15, -45.2]
        alpha = [pi / 2, pi / 2, pi / 2, pi / 2, pi / 2, -pi / 2]
        offset = [0, 0, pi / 2, pi / 4, 3 * pi / 2, 0]
        qlim_lower = [-pi / 2, -pi / 2, -pi / 2, -pi / 4, -pi / 2, -pi / 4]
        qlim_upper = [pi / 2, pi / 2, pi / 2, pi / 2, pi / 2, pi / 4]

        links = []
        for i in range(6):
            link = RevoluteDH(
                d=d[i],
                a=a[i],
                alpha=alpha[i],
                offset=offset[i],
                qlim=[qlim_lower[i], qlim_upper[i]],
            )
            links.append(link)

        super().__init__(
            links,
            name="pib_left",
            manufacturer="isento GmbH",
            tool=tool if tool is not None else DEFAULT_TOOL_TRANSFORM,
        )

        # Named configurations
        self.qz = np.zeros(6)
        self.addconfiguration("qz", self.qz)
        self.q_observe = np.radians([-40, 90, 30, 40, 90, 0])
        self.addconfiguration("q_observe", self.q_observe)
        self.q_rest = np.radians([-90, 90, 0, -40, 0, 0])
        self.addconfiguration("q_rest", self.q_rest)

        # Where the shoulder is in the torso frame, and how it is turned.
        self.base = SE3.Tz(480.5) * SE3.Tx(-7.3) * SE3.Rx(pi / 2) * SE3.Tz(-160)
        self.base = SE3.Rz(pi) * self.base


class PibRight(DHRobot):
    """pib's right arm, with the same attributes as :class:`PibLeft`."""

    def __init__(self, tool: Optional[SE3] = None):
        pi = np.pi

        # DH parameters (in mm) from expert calibration
        d = [-59, 0, 216.3, 0, -242, 2.7]  # Note: d[5] differs from left
        a = [0, 0, -21, 21, 15, -45.2]
        alpha = [pi / 2, pi / 2, pi / 2, pi / 2, pi / 2, -pi / 2]
        offset = [0, 0, pi / 2, pi / 4, pi / 2, 0]  # Note: offset[4] differs from left
        qlim_lower = [-pi / 2, -pi / 2, -pi / 2, -pi / 4, -pi / 2, -pi / 4]
        qlim_upper = [pi / 2, pi / 2, pi / 2, pi / 2, pi / 2, pi / 4]

        links = []
        for i in range(6):
            link = RevoluteDH(
                d=d[i],
                a=a[i],
                alpha=alpha[i],
                offset=offset[i],
                qlim=[qlim_lower[i], qlim_upper[i]],
            )
            links.append(link)

        super().__init__(
            links,
            name="pib_right",
            manufacturer="isento GmbH",
            tool=tool if tool is not None else DEFAULT_TOOL_TRANSFORM,
        )

        # Named configurations
        self.qz = np.zeros(6)
        self.addconfiguration("qz", self.qz)
        self.q_observe = np.radians([40, -90, -30, 40, -90, 0])
        self.addconfiguration("q_observe", self.q_observe)
        self.q_rest = np.radians([90, -90, 0, -40, 0, 0])
        self.addconfiguration("q_rest", self.q_rest)

        # Where the shoulder is in the torso frame, and how it is turned.
        self.base = SE3.Tz(480.5) * SE3.Tx(7.3) * SE3.Rx(pi / 2) * SE3.Tz(-160)


_DH_ROBOT_CACHE: Dict[Tuple, DHRobot] = {}


def get_dh_robot(arm: Literal["left", "right"], tool_offset: SE3) -> DHRobot:
    """An arm whose tool is moved, as :class:`PibLeft` or :class:`PibRight`.

    Args:
        arm: ``"left"`` or ``"right"``.
        tool_offset: From the middle of the hand to the point that is meant,
            as an SE3 in **meters** (only its translation counts).

    Returns:
        The model; the same object again for the same question.
    """
    tool_key = tuple(np.array(tool_offset.t).flatten().round(6))
    cache_key = (arm, tool_key)

    if cache_key not in _DH_ROBOT_CACHE:
        # Calibrated wrist→tooltip, then the drawing offset (m → mm).
        tool_t_mm = np.array(tool_offset.t).flatten() * 1000
        tool_transform = DEFAULT_TOOL_TRANSFORM * SE3(tool_t_mm)

        if arm == "left":
            _DH_ROBOT_CACHE[cache_key] = PibLeft(tool=tool_transform)
        else:
            _DH_ROBOT_CACHE[cache_key] = PibRight(tool=tool_transform)

    return _DH_ROBOT_CACHE[cache_key]


def clear_caches():
    """Forget the models that :func:`get_dh_robot` keeps."""
    _DH_ROBOT_CACHE.clear()
