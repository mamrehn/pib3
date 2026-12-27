"""Behaviour of the motion API and the backends' internals, without hardware.

Covers the fixes that are easy to break again and hard to notice on a robot:
argument validation for novices, clamping, speed handling, the ROS message
layout the pib backend actually parses, the robot's own invert/range
settings in direct mode, the emergency freeze, and the Webots twin.
"""

import inspect
import math
import threading
import time
import types
import typing
from pathlib import Path

import numpy as np
import pytest

import pib3
from pib3 import Joint, Trajectory
from pib3.backends import WebotsBackend
from pib3.backends.base import RobotBackend, normalize_unit
from pib3.backends.camera import AIDetectionReceiver, AISubsystem, CameraSubsystem
from pib3.backends.detection_messages import make_detection, make_detection_array
from pib3.backends.hints import already_hinted, reset_hints
from pib3.backends.robot import (
    RealRobotBackend,
    joint_trajectory_message,
    parse_robot_motor_config,
)
from pib3.backends.webots_camera import WebotsAISubsystem, WebotsCameraSubsystem
from pib3.safety import ESTOP_TOPIC, parse_estop_message
from pib3.trajectory import _interpolate_stroke_points, _within_motor_limits, _wrap_angles
from pib3.types import MOTOR_GROUPS, Stroke

from .fake_robot import MemoryRos
from .test_safety import MemoryBackend


@pytest.fixture
def robot():
    reset_hints()
    backend = MemoryBackend()
    yield backend
    backend._deactivate_safety()


# ==================== the same program everywhere ====================


@pytest.mark.parametrize("real, simulated", [
    (RealRobotBackend, WebotsBackend), (CameraSubsystem, WebotsCameraSubsystem),
    (AISubsystem, WebotsAISubsystem)])
def test_the_simulated_robot_takes_the_same_arguments(real, simulated):
    """robot.speak(..., language="en") was a TypeError in Webots."""
    def methods(kind):
        return {name: list(inspect.signature(method).parameters)
                for name, method in inspect.getmembers(kind, inspect.isfunction)
                if not name.startswith("_")}
    real, simulated = methods(real), methods(simulated)
    both = real.keys() & simulated.keys()
    assert len(both) >= 5 and {n: simulated[n] for n in both} == {n: real[n] for n in both}


def test_editors_know_what_with_gives():
    """They took ``robot`` for a RobotBackend: no robot.camera, robot.ai or sim.step()."""
    hints = typing.get_type_hints(RobotBackend.__enter__)
    assert hints["self"] is hints["return"] and isinstance(hints["return"], typing.TypeVar)
    assert (Path(pib3.__file__).parent / "py.typed").exists()


# ==================== arguments ====================


def test_typo_in_joint_name_suggests_the_right_one(robot):
    with pytest.raises(ValueError, match="elbow_left"):
        robot.set_joint("elbow_lft", 50.0, async_=True)


def test_enum_member_names_are_accepted(robot):
    robot.set_joint("TURN_HEAD", 50.0, async_=True)
    robot.set_joint("index_left", 50.0, async_=True)
    sent = [list(p) for p, _ in robot.sent]
    assert sent == [["turn_head_motor"], ["index_left_stretch"]]


def test_a_group_stands_for_its_joints(robot):
    def sent(positions):
        assert robot.set_joints(positions, async_=True)
        return {name: round(robot._radians_to_percent(name, value)) for name, value in robot.sent[-1][0].items()}

    fist = dict.fromkeys(MOTOR_GROUPS["left_hand"], 0)
    pointing = {**fist, "index_left_stretch": 100}
    assert sent({"left_hand": 0}) == fist
    assert sent({"left_hand": 0, Joint.INDEX_LEFT: 100}) == pointing
    assert sent({"index_left": 100, "Left_Hand": 0}) == pointing          # whatever comes first
    assert sent({"head": 50, "left_hand": 0}) == {**fist, "turn_head_motor": 50, "tilt_forward_motor": 50}


def test_a_group_where_one_joint_is_needed_says_so(robot):
    for call in (lambda: robot.set_joint("left_hand", 0), lambda: robot.get_joint("left_hand"),
                 lambda: robot.run_trajectory(Trajectory(["left_hand"], [[0.0]]))):
        with pytest.raises(ValueError, match=r"'left_hand' is a group of joints.*set_joints\({'left_hand': 50}\)"):
            call()
    with pytest.raises(ValueError, match="Did you mean 'left_arm'"):
        robot.get_joints("left arm")
    with pytest.raises(TypeError, match="Joint must be a Joint"):
        robot.set_joints({5: 50})
    with pytest.raises(TypeError, match="position of left_hand: expected a number"):
        robot.set_joints({"left_hand": "zu"})


def test_unit_spellings():
    assert normalize_unit("degrees") == "deg"
    assert normalize_unit("°") == "deg"
    assert normalize_unit("%") == "percent"
    assert normalize_unit("Radians") == "rad"
    with pytest.raises(ValueError, match="unit"):
        normalize_unit("grad")


def test_unknown_unit_no_longer_falls_back_to_percent(robot):
    with pytest.raises(ValueError):
        robot.set_joint(Joint.ELBOW_LEFT, 30.0, unit="degre", async_=True)
    with pytest.raises(ValueError):
        robot.get_joint(Joint.ELBOW_LEFT, unit="degre")


def test_non_numbers_are_rejected(robot):
    with pytest.raises(ValueError):
        robot.set_joint(Joint.ELBOW_LEFT, float("nan"), async_=True)
    with pytest.raises(TypeError):
        robot.set_joint(Joint.ELBOW_LEFT, "50", async_=True)


def test_speed_zero_is_not_full_speed(robot):
    with pytest.raises(ValueError, match="positive"):
        robot.set_joint(Joint.ELBOW_LEFT, 50.0, speed=0, async_=True)
    with pytest.raises(ValueError):
        robot.default_speed = -10


def test_get_joints_accepts_a_single_joint(robot):
    assert list(robot.get_joints(Joint.ELBOW_LEFT)) == ["elbow_left"]


# ==================== clamping and speed ====================


def test_out_of_range_is_clamped_with_a_hint(robot):
    robot.default_speed = 1000.0
    ok = robot.set_joint(Joint.ELBOW_LEFT, 120.0)
    (positions, _), = robot.sent
    assert positions["elbow_left"] == pytest.approx(math.pi / 2)
    assert ok is False                       # not where it was asked to go
    assert already_hinted("clamp-elbow_left")


def test_default_speed_is_sent_with_every_command(robot):
    robot.set_joint(Joint.ELBOW_LEFT, 10.0, async_=True)
    robot.go_home(async_=True)                 # slow, explicit homing speed
    robot.set_joint(Joint.ELBOW_LEFT, 20.0, async_=True)
    velocities = [v for _, v in robot.sent]
    assert velocities[0] == 9000               # MemoryBackend.DEFAULT_SPEED
    assert velocities[-1] == 9000, "go_home's slow speed must not stick"

def test_a_slow_default_speed_also_slows_homing_and_the_approach(robot):
    robot.DEFAULT_HOME_SPEED = 10.0                     # as on the real robot
    robot.go_home(async_=True)
    robot.default_speed = 5
    robot.go_home(async_=True)
    robot.go_home(async_=True, speed=60)                # said so: does it
    path = Trajectory(joint_names=["elbow_left"], waypoints=np.zeros((1, 1)))
    robot.run_trajectory(path, rate_hz=200)
    assert [v for _, v in robot.sent] == [1000, 500, 6000, 500]


def test_sleep_waits_and_ends_with_a_stop(robot):
    t0 = time.monotonic()
    assert robot.sleep(0.2) is True
    assert 0.19 < time.monotonic() - t0 < 0.4
    threading.Timer(0.1, robot.stop).start()
    assert robot.sleep(10) is False
    assert time.monotonic() - t0 < 1
    t0 = time.monotonic()
    assert robot.sleep(0.1) is False                    # a loop must not spin
    assert time.monotonic() - t0 > 0.09
    with pytest.raises(TypeError, match="seconds"):
        robot.sleep("1")


def test_slow_blocking_move_is_not_reported_as_failure(robot):
    assert robot.set_joint(Joint.ELBOW_LEFT, -40.0, unit="deg", speed=1000.0)
    # 120 deg at 50 deg/s = 2.4 s: the old fixed 2 s timeout returned False.
    assert robot.set_joint(Joint.ELBOW_LEFT, 80.0, unit="deg", speed=50.0)


def test_run_trajectory_first_moves_to_the_start(robot):
    traj = Trajectory(joint_names=["elbow_left"], waypoints=np.array([[0.3], [0.31], [0.32]]))
    robot.default_speed = 1000.0
    assert robot.run_trajectory(traj, rate_hz=200, approach_speed=500.0)
    approach, velocity = robot.sent[0]
    assert approach == {"elbow_left": pytest.approx(0.3)}
    assert velocity == 50000
    assert len(robot.executed) == 3


def test_run_trajectory_clamps_out_of_range_waypoints(robot):
    traj = Trajectory(joint_names=["elbow_left"], waypoints=np.array([[0.0], [3.0]]))
    robot.run_trajectory(traj, rate_hz=200, approach_speed=0)
    assert robot.executed[-1][0] == pytest.approx(math.pi / 2)


# ==================== real robot: ROS message layout ====================


def test_ros_message_has_one_point_per_joint():
    msg = joint_trajectory_message(["a", "b", "c"], [100, 200, 300])
    jt = msg["joint_trajectory"]
    assert jt["joint_names"] == ["a", "b", "c"]
    assert [p["positions"] for p in jt["points"]] == [[100.0], [200.0], [300.0]]


def ros_robot():
    r = RealRobotBackend(host="test", motor_mode="ros", estop_keys=False, stop_button=False)
    r._ros = MemoryRos({"/apply_joint_trajectory": lambda request: {"successful": True}})
    r._motor_table = {}                       # do not ask pib-api
    return r


def sent_trajectories(r):
    return [request["joint_trajectory"] for service, request, _ in r._ros.calls
            if service == "/apply_joint_trajectory"]


def test_ros_mode_sends_all_joints_in_one_call():
    r = ros_robot()
    assert r.set_joints({"elbow_left": 0.5, "wrist_left": -0.2}, unit="rad", async_=True)
    (jt,) = sent_trajectories(r)
    assert jt["joint_names"] == ["elbow_left", "wrist_left"]
    assert [p["positions"][0] for p in jt["points"]] == [
        round(math.degrees(0.5) * 100), round(math.degrees(-0.2) * 100)]


def test_ros_mode_trajectory_moves_every_joint():
    r = ros_robot()
    waypoints = np.array([[100, 200], [110, 210]])
    assert r._execute_waypoints(["elbow_left", "wrist_left"], waypoints, 200.0, None)
    assert [len(jt["points"]) for jt in sent_trajectories(r)] == [2, 2], (
        "one point per joint, or the robot moves only the first")


def test_a_trajectory_ends_when_the_connection_is_lost():
    r = ros_robot()
    seen = []

    def progress(done, total):
        seen.append(done)
        r._ros.is_connected = done < 3

    ok = r._execute_waypoints(["elbow_left"], np.full((50, 1), 100), 200.0, progress)

    # Going on after a reconnect would jump to wherever the plan is by then.
    assert ok is False and seen == [1, 2, 3]


# ==================== real robot: direct mode ====================


class FakeServo:
    def __init__(self):
        self.position = {}
        self.ramp = {}
        self.motion = {}
        self.enabled = {}
        self.writes = []

    def set_enable(self, ch, on):
        self.enabled[ch] = on

    def get_enabled(self, ch):
        return self.enabled.get(ch, False)

    def get_motion_configuration(self, ch):
        v, a, d = self.motion.get(ch, (15000, 15000, 15000))
        return types.SimpleNamespace(velocity=v, acceleration=a, deceleration=d)

    def set_motion_configuration(self, ch, v, a, d):
        self.motion[ch] = (v, a, d)
        self.writes.append(("motion", ch, (v, a, d)))

    def set_position(self, ch, pos):
        self.position[ch] = pos
        self.writes.append(("position", ch, pos))

    def get_status(self):
        return types.SimpleNamespace(
            enabled=tuple(self.enabled.get(ch, False) for ch in range(10)),
            current_position=tuple(self.ramp.get(ch, self.position.get(ch, 0))
                                   for ch in range(10)),
            current_velocity=(0,) * 10)


def direct_robot(table=None):
    """A robot in direct mode with fake bricklets.

    Returns (robot, servo) where ``servo`` is the bricklet of the left arm
    (U1 without a table, B0 with one: the first ten motors of the table).
    """
    r = RealRobotBackend(host="test", estop_keys=False, stop_button=False)
    r._ros = MemoryRos()
    r._tinkerforge_conn = object()
    if table is not None:
        r._apply_robot_motor_config(table)
        r._tinkerforge_servos = {uid: FakeServo() for uid in ("B0", "B1", "B2")}
        return r, r._tinkerforge_servos["B0"]
    servo = FakeServo()
    r._tinkerforge_servos = {"U1": servo}
    r._tinkerforge_motor_map = {"elbow_left": ("U1", 8), "wrist_left": ("U1", 6)}
    return r, servo


def full_table(**overrides):
    motors = []
    for i, name in enumerate(RealRobotBackend.MOTOR_NAMES):
        motor = {"name": name, "invert": False, "rotationRangeMin": -9000,
                 "rotationRangeMax": 9000,
                 "brickletPins": [{"pin": i % 10, "invert": False, "bricklet": f"B{i // 10}"}]}
        motor.update(overrides.get(name, {}))
        motors.append(motor)
    return parse_robot_motor_config({"motors": motors})


def test_parse_robot_motor_config_skips_junk():
    table = parse_robot_motor_config({"motors": [
        {"name": "elbow_left", "invert": True, "rotationRangeMin": -4500,
         "rotationRangeMax": 9000, "brickletPins": [{"pin": 8, "invert": False, "bricklet": "2cPQ"}]},
        {"name": "wrist_left", "brickletPins": [{"pin": 6, "bricklet": None}]},
        "garbage",
    ]})
    elbow = table["elbow_left"]
    assert elbow["pins"] == [("2cPQ", 8, False)]
    assert elbow["invert"] is True and elbow["range"] == (-4500, 9000)
    assert table["wrist_left"]["pins"] == []


def test_parse_robot_motor_config_reads_both_layouts_of_pib_api():
    """Since September 2026 a motor names a controller and a channel."""
    table = parse_robot_motor_config({"motors": [
        {"name": "elbow_left", "invert": True, "rotationRangeMin": -4500,
         "rotationRangeMax": 9000, "velocity": 16000, "channel": 8,
         "controller": {"kind": "tinkerforge_bricklet", "address": "2cPQ"}},
        {"name": "wrist_left", "channel": 3,
         "controller": {"kind": "feetech_st_serial", "address": "/dev/ttyUSB0"}},
    ]})
    assert table["elbow_left"]["pins"] == [("2cPQ", 8, False)]
    assert table["elbow_left"]["direct"] is True
    assert table["elbow_left"]["clamp_first"] is True      # the robot changed that too
    assert table["elbow_left"]["settings"]["velocity"] == 16000
    assert table["wrist_left"]["pins"] == [] and table["wrist_left"]["direct"] is False


def test_complete_robot_table_gives_the_exact_pin_map():
    r, _ = direct_robot(full_table())
    assert r._tinkerforge_motor_map["turn_head_motor"] == ("B0", 0)
    assert len(r._tinkerforge_motor_map) == 26


def test_incomplete_table_keeps_auto_discovery_for_pins():
    table = full_table(elbow_left={"brickletPins": []})
    r, _ = direct_robot(None)
    r._tinkerforge_motor_map = {}
    r._apply_robot_motor_config(table)
    assert r._tinkerforge_motor_map == {}          # pins left to auto-discovery
    assert "elbow_left" in r._motor_range_cd       # ranges still used


def test_direct_mode_applies_motor_invert_and_range():
    table = full_table(
        elbow_left={"invert": True},
        tilt_forward_motor={"rotationRangeMin": -4500, "rotationRangeMax": 4500},
        wrist_left={"brickletPins": [{"pin": 3, "invert": True, "bricklet": "B0"}]},
    )
    r, _ = direct_robot(table)

    def written(name):
        uid, pin = r._tinkerforge_motor_map[name]
        return r._tinkerforge_servos[uid].position[pin]

    r.set_joint(Joint.ELBOW_LEFT, 30.0, unit="deg", async_=True)
    assert written("elbow_left") == -3000
    r.set_joint(Joint.TILT_HEAD, 60.0, unit="deg", async_=True)
    assert written("tilt_forward_motor") == 4500   # robot's own range, not +60
    r.set_joint(Joint.WRIST_LEFT, 20.0, unit="deg", async_=True)
    assert r._tinkerforge_servos["B0"].position[3] == -2000   # pin-level invert


def test_direct_reads_undo_the_invert():
    r, _ = direct_robot(full_table(elbow_left={"invert": True}))
    uid, pin = r._tinkerforge_motor_map["elbow_left"]
    r._tinkerforge_servos[uid].ramp[pin] = -2500
    assert r.get_joint(Joint.ELBOW_LEFT, unit="deg") == pytest.approx(25.0)


def test_direct_commands_apply_their_speed_once():
    r, servo = direct_robot()
    r.set_joint(Joint.ELBOW_LEFT, 10.0, unit="deg", async_=True, speed=20)
    r.set_joint(Joint.ELBOW_LEFT, 12.0, unit="deg", async_=True, speed=20)
    motion_writes = [w for w in servo.writes if w[0] == "motion"]
    assert motion_writes == [("motion", 8, (2000, 15000, 15000))]


def test_a_speed_another_program_set_is_not_kept_for_long():
    """Two groups share one pib; pib3 must not trust what it set long ago."""
    r, servo = direct_robot()
    r.set_joint(Joint.ELBOW_LEFT, 10.0, unit="deg", async_=True, speed=20)
    servo.motion[8] = (15000, 15000, 15000)            # the other group's program
    r._motion_config_time[("U1", 8)] -= r.MOTION_CONFIG_LIFETIME
    r.set_joint(Joint.ELBOW_LEFT, 12.0, unit="deg", async_=True, speed=20)
    assert servo.motion[8] == (2000, 15000, 15000)


def test_emergency_freeze_holds_every_channel_without_overshoot():
    r, servo = direct_robot()
    r.set_joint(Joint.ELBOW_LEFT, 80.0, unit="deg", async_=True)
    servo.ramp[8] = 3100                           # half way there
    servo.writes.clear()
    r.stop(reason="test")
    assert ("motion", 8, (15000, 15000, 0)) in servo.writes   # no braking ramp
    assert servo.position[8] == 3100                           # target := here
    with pytest.raises(Exception):
        r.set_joint(Joint.ELBOW_LEFT, 10.0, async_=True)
    # After resume the next command restores the normal ramp.
    r.resume()
    r.set_joint(Joint.ELBOW_LEFT, 10.0, unit="deg", async_=True)
    assert servo.motion[8] == (15000, 15000, 15000)


def test_remote_stop_latches(monkeypatch):
    r, _ = direct_robot()
    r._on_remote_estop({"data": '{"action": "stop", "source": "teacher"}'})
    deadline = time.monotonic() + 2
    while not r.stopped and time.monotonic() < deadline:
        time.sleep(0.01)
    assert r.stopped and "teacher" in r.stop_reason


def test_bad_constructor_arguments():
    with pytest.raises(ValueError):
        RealRobotBackend(motor_mode="tinkerforge")
    with pytest.raises(ValueError):
        RealRobotBackend(stop_button="yes")


# ==================== perception, image, IK ====================


def test_segmentation_results_are_detections():
    receiver = AIDetectionReceiver()
    mask = {"runs": [4, 2], "values": [0, 1], "shape": [2, 3]}
    receiver.on_detection(make_detection_array(
        "segmentation",
        [make_detection("cup", 0.8, (128, 72, 384, 288), mask_rle=mask)],
        1280, 720,
    ))
    (det,) = receiver.get_detections(timeout=0)
    assert det.label == "cup"
    assert det.mask_rle == mask


def test_closed_strokes_are_closed():
    square = Stroke(points=np.array([[0, 0], [1, 0], [1, 1], [0, 1]], dtype=float), closed=True)
    path = _interpolate_stroke_points(square, density=0.25)
    assert path[0] == pytest.approx(path[-1])
    assert len(path) == len({tuple(np.round(p, 9)) for p in path}) + 1   # no duplicates


def test_ik_rejects_angles_the_servos_cannot_reach():
    names = ["shoulder_vertical_left", "shoulder_horizontal_left", "upper_arm_left_rotation",
             "elbow_left", "lower_arm_left_rotation", "wrist_left"]
    assert _within_motor_limits(np.zeros(6), names)
    assert not _within_motor_limits(np.array([0, 0, 0, -1.0, 0, 0]), names)   # elbow < -45 deg
    assert _wrap_angles(np.array([2 * np.pi + 0.1]))[0] == pytest.approx(0.1)


def test_observer_program_latches_but_does_not_freeze():
    r, servo = direct_robot()                     # never moved the robot
    r._on_remote_estop({"data": '{"action": "stop", "source": "pib-laptop-3"}'})
    deadline = time.monotonic() + 2
    while not r.stopped and time.monotonic() < deadline:
        time.sleep(0.01)
    assert r.stopped and "pib-laptop-3" in r.stop_reason
    assert servo.writes == []                     # the sender froze the servos


def test_a_local_stop_reaches_the_robots_other_programs():
    r, _ = direct_robot()
    r.stop(reason="Space key")
    r.stop(reason="Space key")                    # second press: no second message
    ((topic, _type, message),) = r._ros.published
    assert topic == ESTOP_TOPIC and "Space key" in parse_estop_message(message)
