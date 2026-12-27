"""Trajectories, their files and frames, and the drawings made of them."""

import json
import math

import numpy as np
import pytest

import pib3
from pib3 import (
    HandPose,
    IKConfig,
    ImageConfig,
    Joint,
    PaperConfig,
    Sketch,
    Stroke,
    Trajectory,
    TrajectoryConfig,
    sketch_to_trajectory,
)
from pib3.backends.base import RobotBackend
from pib3.kinematics import ARM_JOINTS, DIRECTIONS, WEBOTS_MIRRORED_JOINTS, _hand, hand_tool
from pib3.trajectory import URDF_TO_MOTOR_NAME, _interpolate_stroke_points, _map_to_3d, convert_waypoints

from .test_safety import MemoryBackend

#: An F: not the same upside down, nor in a mirror.
F = Sketch([
    Stroke([[0.3, 0.1], [0.3, 0.9]]),
    Stroke([[0.3, 0.1], [0.8, 0.1]]),
    Stroke([[0.3, 0.5], [0.65, 0.5]]),
])


def drawing(sketch=F, arm="left", grip="index_finger", ik=None, density=0.02, **paper):
    config = TrajectoryConfig(
        paper=PaperConfig(**paper), ik=IKConfig(arm=arm, grip_style=grip, **(ik or {})), point_density=density)
    return sketch_to_trajectory(sketch, config)


def on_paper(trajectory):
    """The way of the tip while it draws (mm)."""
    path = trajectory.hand_path()
    return path[np.abs(path[:, 2] - path[:, 2].min()) < 0.5]


# ==================== a trajectory ====================


def test_a_single_pose_is_a_trajectory():
    trajectory = Trajectory([Joint.ELBOW_LEFT, "wrist_left"], [0.1, 0.2])
    assert trajectory.joint_names == ["elbow_left", "wrist_left"]
    assert trajectory.waypoints.shape == (1, 2) and trajectory.waypoints.dtype == np.float64
    assert len(trajectory) == 1 and "1 waypoints, 2 joints" in repr(trajectory)


def test_nothing_is_a_trajectory_too():
    assert Trajectory(["elbow_left"], []).waypoints.shape == (0, 1)


@pytest.mark.parametrize("waypoints", [[[1, 2, 3]], [1, 2, 3], [[[1]]]])
def test_columns_and_joints_must_fit(waypoints):
    with pytest.raises(ValueError, match="one column per joint"):
        Trajectory(["elbow_left", "wrist_left"], waypoints)


def test_joints_may_be_named_as_in_programs():
    names = ["ELBOW_LEFT", "turn_head", " index_left", Joint.WRIST_LEFT, "no_motor"]
    assert Trajectory(names, np.zeros((1, 5))).joint_names == [
        "elbow_left", "turn_head_motor", "index_left_stretch", "wrist_left", "no_motor"]
    motors = RobotBackend.MOTOR_NAMES
    assert Trajectory(motors, np.zeros((1, len(motors)))).joint_names == motors


def test_an_unknown_frame_is_an_error():
    with pytest.raises(ValueError, match="model, robot, webots"):
        Trajectory(["elbow_left"], [[0.0]], coordinate_frame="world")


def test_the_duration_follows_from_the_rate():
    trajectory = Trajectory(["elbow_left"], np.zeros((50, 1)))
    assert trajectory.duration() == 2.5
    assert trajectory.duration(rate_hz=50) == 1.0
    with pytest.raises(ValueError, match="rate_hz must be positive"):
        trajectory.duration(rate_hz=0)


# ==================== frames ====================


def test_a_drawing_turns_webots_motors_the_other_way():
    trajectory = Trajectory(list(ARM_JOINTS["left"]), [np.radians([10, 20, 30, 40, 50, 6])], coordinate_frame="model")
    assert np.degrees(trajectory.to_webots_format()[0]) == pytest.approx([-10, -20, -30, 40, 50, -6])
    assert trajectory.to_robot_format()[0].tolist() == [1000, 2000, 3000, 4000, 5000, 600]


def test_angles_made_by_hand_are_passed_on():
    """The course's programs count on that: what they write is what the motors get."""
    names = list(ARM_JOINTS["right"])
    trajectory = Trajectory(names, [np.radians([10, 20, 30, 40, 50, 6])])
    assert trajectory.coordinate_frame == "webots"
    assert (trajectory.to_webots_format() == trajectory.waypoints).all()
    assert trajectory.to_robot_format()[0].tolist() == [1000, 2000, 3000, 4000, 5000, 600]


def test_fingers_keep_how_far_they_are_open():
    """Webots counts them from open (0) to closed (90 degrees), the robot from -90 to 90."""
    names = ["index_left_stretch"]
    for webots, robot in ((0.0, 90.0), (90.0, -90.0), (45.0, 0.0)):
        there = convert_waypoints(names, np.radians([[webots]]), "webots", "robot")
        assert np.degrees(there) == pytest.approx(robot, abs=1e-6)
        assert np.degrees(convert_waypoints(names, there, "robot", "webots")) == pytest.approx(webots, abs=1e-6)


def test_model_robot_and_back():
    names = [*ARM_JOINTS["left"], "turn_head_motor", "thumb_left_opposition"]
    q = np.random.default_rng(0).uniform(-0.5, 0.5, (4, len(names)))
    webots = convert_waypoints(names, q, "model", "webots")
    turned = [i for i, name in enumerate(names) if name in WEBOTS_MIRRORED_JOINTS]
    assert webots[:, turned] == pytest.approx(-q[:, turned])
    assert webots[:, 6] == pytest.approx(q[:, 6])
    assert (convert_waypoints(names, q, "model", "robot") == q).all()
    other = convert_waypoints(names, q, "model", "robot", mirrored=frozenset({"shoulder_vertical_left"}))
    assert other[:, 0] == pytest.approx(-q[:, 0]) and (other[:, 1:] == q[:, 1:]).all()


# ==================== files ====================


def test_a_file_gives_back_the_same(tmp_path):
    trajectory = drawing()
    trajectory.to_json(tmp_path / "f.json")
    loaded = Trajectory.from_json(tmp_path / "f.json")
    assert loaded.joint_names == trajectory.joint_names
    assert loaded.waypoints == pytest.approx(trajectory.waypoints)
    assert loaded.coordinate_frame == "model"
    assert loaded.metadata["paper_config"] == trajectory.metadata["paper_config"]
    assert "created_at" in loaded.metadata
    assert loaded.hand_path() == pytest.approx(trajectory.hand_path())


def test_a_drawing_of_an_older_pib3_is_labelled_and_says_so(tmp_path, caplog):
    """It holds the arm model's angles, but calls them Webots'."""
    names = [*ARM_JOINTS["left"], "index_left_stretch"]
    (tmp_path / "old.json").write_text(json.dumps({
        "format_version": "1.0", "unit": "radians", "coordinate_frame": "webots",
        "joint_names": names, "waypoints": [[0.1, 0.2, 0.3, 0.4, 0.5, 0.1, 0.0]],
        "metadata": {"source": "pib3", "tcp_link": 11, "success_rate": 1.0},
    }), encoding="utf-8")
    loaded = Trajectory.from_json(tmp_path / "old.json")
    assert "Compute the drawing again" in caplog.text
    assert loaded.coordinate_frame == "model"
    assert loaded.waypoints[0, :6].tolist() == [0.1, 0.2, 0.3, 0.4, 0.5, 0.1]
    assert loaded.to_webots_format()[0, 6] == pytest.approx(0.0), "the finger stays open"


def test_an_old_file_made_by_hand_stays_as_it_is(tmp_path, caplog):
    (tmp_path / "wave.json").write_text(json.dumps({
        "joint_names": ["elbow_left"], "waypoints": [[0.1], [0.2]]}), encoding="utf-8")
    loaded = Trajectory.from_json(tmp_path / "wave.json")
    assert loaded.coordinate_frame == "webots" and loaded.waypoints.tolist() == [[0.1], [0.2]]
    assert not caplog.text


@pytest.mark.parametrize("content, message", [
    ([1, 2], "JSON object"),
    ({"waypoints": [[1]]}, "joint_names"),
    ({"joint_names": ["elbow_left"]}, "waypoints"),
    ({"joint_names": "elbow_left", "waypoints": [[1]]}, "list of strings"),
    ({"joint_names": ["elbow_left"], "waypoints": [[1, 2]]}, "one column per joint"),
    ({"joint_names": ["elbow_left"], "waypoints": [["a"]]}, "f.json"),
    ({"joint_names": ["elbow_left"], "waypoints": [[1]], "unit": "degrees"}, "unit"),
    ({"joint_names": ["elbow_left"], "waypoints": [[1]], "coordinate_frame": "moon"}, "coordinate_frame"),
    ({"joint_names": ["elbow_left"], "waypoints": [[1]], "metadata": 3}, "metadata"),
])
def test_a_broken_file_says_what_is_wrong(tmp_path, content, message):
    (tmp_path / "f.json").write_text(json.dumps(content), encoding="utf-8")
    with pytest.raises(ValueError, match=message):
        Trajectory.from_json(tmp_path / "f.json")


# ==================== a drawing ====================


@pytest.mark.parametrize("arm", ["left", "right"])
@pytest.mark.parametrize("grip", ["index_finger", "pencil_grip"])
def test_pib_sees_its_drawing_upright(arm, grip):
    trajectory = drawing(arm=arm, grip=grip)
    assert trajectory.metadata["success_rate"] == 1.0
    path = on_paper(trajectory)
    assert path[:, 2] == pytest.approx(200, abs=0.1), "flat on the paper"
    # Top of the picture = far from pib = small x; left = pib's left = small y.
    size = 80 / 0.8 * 0.8
    x, y = path[:, 0], path[:, 1]
    assert np.ptp(x) == pytest.approx(0.8 * size, abs=0.5) and np.ptp(y) == pytest.approx(0.5 * size, abs=0.5)
    stem = np.abs(y - y.min()) < 0.5
    bar = np.abs(x - x.min()) < 0.5
    assert np.ptp(x[stem]) == pytest.approx(0.8 * size, abs=0.5), "the stem is on the left"
    assert np.ptp(y[bar]) == pytest.approx(0.5 * size, abs=0.5), "the long bar is at the top"


def test_the_picture_can_be_turned():
    straight, turned, around = (on_paper(drawing(rotation=angle)) for angle in (0, 90, 180))
    middle = (straight.max(axis=0) + straight.min(axis=0)) / 2
    assert np.ptp(turned[:, 1]) == pytest.approx(np.ptp(straight[:, 0]), abs=0.5)
    paper = drawing().metadata["paper_config"]
    centre = np.array([1000 * (paper["start_x"] + paper["size"] / 2), 1000 * paper["center_y"]])
    assert around[:, :2] == pytest.approx(2 * centre - straight[:, :2], abs=0.5)
    # Counter-clockwise: what was at the top is at the left then.
    assert _map_to_3d(0.5, 0.0, PaperConfig(0, 0.1, 0, 0, rotation=90))[1] < -0.03
    assert middle[2] == pytest.approx(200)


@pytest.mark.parametrize("arm", ["left", "right"])
@pytest.mark.parametrize("grip, heights", [
    ("index_finger", (0.0, 0.1, 0.25, 0.4)), ("pencil_grip", (0.1, 0.2, 0.3, 0.45)),
])
def test_pib3_finds_a_place_for_the_paper_at_every_height(arm, grip, heights):
    border = Sketch([Stroke([[0, 0], [1, 0], [1, 1], [0, 1]], closed=True)])
    for height in heights:
        trajectory = drawing(border, arm, grip, height_z=height, size=0.18, drawing_scale=1.0, density=0.05)
        assert trajectory.metadata["success_rate"] == 1.0, height
        assert trajectory.metadata["paper_config"]["height_z"] == height


@pytest.mark.parametrize("arm", ["left", "right"])
def test_the_finger_comes_from_above_and_the_arm_moves_smoothly(arm):
    trajectory = drawing(arm=arm)
    q = trajectory.waypoints[:, :6]
    down = _hand(arm, q, hand_tool(arm))[1] @ np.array(DIRECTIONS["down"])
    assert down.min() > np.cos(np.radians(40))
    assert np.degrees(np.abs(np.diff(q, axis=0)).max()) < 3, "at 20 waypoints per second: 60 degrees/s"


def test_the_pen_is_lifted_between_strokes():
    height = drawing(lift_height=0.02).hand_path()[:, 2]
    assert height.max() == pytest.approx(220, abs=0.1) and height[0] == pytest.approx(220, abs=0.1)
    assert height[-1] == pytest.approx(220, abs=0.1), "it does not stay on the paper"
    lowered = np.flatnonzero((height[1:] < 200.5) & (height[:-1] >= 200.5))
    assert len(lowered) == len(F)
    assert drawing(lift_height=0.0).hand_path()[:, 2] == pytest.approx(200, abs=0.1)


def test_a_longer_pen_keeps_the_hand_higher():
    for grip in ("index_finger", "pencil_grip"):
        trajectory = drawing(grip=grip, ik={"pen_length": 0.09})
        assert on_paper(trajectory)[:, 2] == pytest.approx(200, abs=0.1)
        without = trajectory.hand_path(pen_length=0)
        assert without[:, 2].min() > 250


def test_the_fingers_hold_the_pen():
    names = drawing().joint_names[6:]
    assert set(names) == {name for name in URDF_TO_MOTOR_NAME.values() if "left" in name} - set(ARM_JOINTS["left"])
    pointing = dict(zip(drawing().joint_names, drawing().waypoints[0]))
    assert pointing["index_left_stretch"] == pytest.approx(np.pi / 2), "open"
    assert pointing["middle_left_stretch"] == pytest.approx(-np.pi / 2), "closed"


def test_a_dot_and_a_closed_line_are_drawn():
    sketch = Sketch([Stroke([[0.5, 0.5]]), Stroke([[0.2, 0.2], [0.8, 0.2], [0.8, 0.8]], closed=True)])
    path = on_paper(drawing(sketch))
    corner = path[np.argmin(path[:, 0] + path[:, 1])]
    assert np.sum(np.linalg.norm(path - corner, axis=1) < 0.5) >= 2, "the line ends where it began"


def test_nothing_to_draw_is_an_error():
    for empty in (Sketch(), Sketch([Stroke(np.empty((0, 2)))])):
        with pytest.raises(ValueError, match="nothing to draw"):
            sketch_to_trajectory(empty)


def test_a_paper_out_of_reach_is_an_error():
    with pytest.raises(RuntimeError, match="reaches no point"):
        drawing(start_x=-2.0)


def test_a_paper_partly_out_of_reach_is_a_warning(caplog):
    trajectory = drawing(size=1.0, density=0.05)
    assert 0 < trajectory.metadata["fail_count"] < len(trajectory)
    assert "out of the left arm's reach" in caplog.text


@pytest.mark.parametrize("config, message", [
    (TrajectoryConfig(ik=IKConfig(arm="both")), "'left' or 'right'"),
    (TrajectoryConfig(ik=IKConfig(grip_style="fist")), "grip_style"),
    (TrajectoryConfig(paper=PaperConfig(size=0)), "PaperConfig.size"),
    (TrajectoryConfig(paper=PaperConfig(size=100)), "PaperConfig.size"),
    (TrajectoryConfig(paper=PaperConfig(drawing_scale=1.5)), "drawing_scale"),
    (TrajectoryConfig(paper=PaperConfig(lift_height=-0.01)), "lift_height"),
    (TrajectoryConfig(point_density=0), "point_density"),
])
def test_wrong_settings_get_a_message(config, message):
    with pytest.raises(ValueError, match=message):
        sketch_to_trajectory(F, config)


def test_the_progress_is_reported():
    seen = []
    trajectory = sketch_to_trajectory(F, progress_callback=lambda *now: seen.append(now))
    assert [n for n, _, _ in seen] == sorted(n for n, _, _ in seen)
    assert seen[-1] == (len(trajectory), len(trajectory), True)


def test_the_next_drawing_goes_on_where_the_last_one_ended():
    first = drawing()
    last = dict(zip(first.joint_names, first.waypoints[-1]))
    everything = np.zeros(36)
    for i, name in URDF_TO_MOTOR_NAME.items():
        everything[i] = last.get(name, 0.0)
    alone = sketch_to_trajectory(F)
    for before in (first, last, everything):
        second = sketch_to_trajectory(F, initial_q=before)
        assert second.metadata["success_rate"] == 1.0
        assert np.abs(second.waypoints[0] - first.waypoints[-1]).max() <= \
            np.abs(alone.waypoints[0] - first.waypoints[-1]).max() + 0.05
    for useless in (drawing(arm="right"), {"elbow_left": 0.3}, Trajectory(["elbow_left"], [])):
        assert sketch_to_trajectory(F, initial_q=useless).waypoints == pytest.approx(alone.waypoints)
    with pytest.raises(ValueError, match="initial_q"):
        sketch_to_trajectory(F, initial_q=np.zeros(5))


def test_a_picture_becomes_a_drawing(tmp_path):
    image = np.full((200, 200), 255, np.uint8)
    image[40:160, 60:64] = 0
    trajectory = pib3.generate_trajectory(
        image, tmp_path / "line.json", TrajectoryConfig(image=ImageConfig(margin=0.0)))
    path = on_paper(trajectory)
    assert np.ptp(path[:, 0]) == pytest.approx(0.6 * 80, abs=1.5) and np.ptp(path[:, 1]) < 1
    assert len(Trajectory.from_json(tmp_path / "line.json")) == len(trajectory)


# ==================== limits, and the way of the hand ====================


def test_validate_lists_what_the_motors_cannot_do():
    robot = MemoryBackend()
    trajectory = Trajectory(["elbow_left", "no_motor"], np.radians([[0, 0], [170, 0]]))
    (wrong,) = trajectory.validate(robot)
    assert (wrong["waypoint"], wrong["joint"]) == (1, "elbow_left")
    assert wrong["value"] == pytest.approx(math.radians(170)) and wrong["max"] < wrong["value"]
    assert drawing().validate(robot) == []


def test_the_way_of_the_hand_needs_the_whole_arm():
    with pytest.raises(ValueError, match="wrist_left"):
        Trajectory(["elbow_left"], [[0.0]]).hand_path()
    with pytest.raises(ValueError, match="arm must be 'left' or 'right'"):
        Trajectory(["elbow_left"], [[0.0]]).hand_path("both")
    by_hand = Trajectory(list(ARM_JOINTS["right"]), np.radians([[-90, 90, 0, -45, 0, 0]]))
    assert by_hand.hand_path()[0] == pytest.approx([-42.6, 225.4, -160.5], abs=1), "as measured in Webots"


# ==================== details ====================


def test_a_stroke_becomes_close_points():
    line = _interpolate_stroke_points(Stroke([[0.1, 0.2], [0.8, 0.9]]), density=0.1)
    assert line[0] == pytest.approx((0.1, 0.2)) and line[-1] == pytest.approx((0.8, 0.9))
    steps = np.linalg.norm(np.diff(line, axis=0), axis=1)
    assert steps.max() <= 0.12 and steps.min() > 0
    assert _interpolate_stroke_points(Stroke([[0.5, 0.5]])) == [(0.5, 0.5)]
    assert _interpolate_stroke_points(Stroke(np.empty((0, 2)))) == []


def test_every_joint_of_the_3d_model_has_a_motor():
    assert sorted(URDF_TO_MOTOR_NAME) == list(range(36))
    assert set(URDF_TO_MOTOR_NAME.values()) == set(MemoryBackend.MOTOR_NAMES)


def test_hand_poses_name_real_joints():
    for pose in HandPose:
        assert set(pose.value) <= set(MemoryBackend.MOTOR_NAMES)
