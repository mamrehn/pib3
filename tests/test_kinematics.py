"""The arm model, the solver and the paths of the hand, without a robot."""

import numpy as np
import pytest

import pib3
from pib3 import Joint, forward_kinematics, solve_ik, verify_ik
from pib3 import kinematics as k

ARMS = ("left", "right")

#: Measured in Webots at pib's 3D model: the angles of its motors (degrees)
#: and where the tip of the index finger was then (mm).
MEASURED = [
    ("left", [0, 0, 0, 0, 0, 0], [13.6, -715.4, 821.6]),
    ("left", [90, -90, 0, -45, 0, 0], [-42.0, -224.9, -160.4]),
    ("left", [-68, 89, 0, 0, 0, 0], [510.0, -221.5, 147.8]),
    ("left", [-43.9, 41.7, 31.7, -7.0, -0.5, -2.5], [530.5, -503.5, 327.5]),
    ("left", [31.5, -59.7, -6.6, 34.9, -32.5, 22.3], [-481.4, -261.0, 659.7]),
    ("left", [40.5, 6.8, 17.1, -13.3, 59.1, 18.0], [-40.0, -746.2, 783.3]),
    ("right", [0, 0, 0, 0, 0, 0], [13.8, 715.2, 822.1]),
    ("right", [-90, 90, 0, -45, 0, 0], [-42.6, 225.4, -160.5]),
    ("right", [-70, -90, 0, 0, 0, 0], [-143.8, 212.9, 1063.4]),
    ("right", [18.2, 34.6, -48.7, -27.4, 40.3, -3.4], [-189.3, 791.1, 682.4]),
    ("right", [48.2, -56.3, -56.9, 18.7, 52.7, -5.9], [524.7, 150.8, 272.3]),
    ("right", [-45.5, -20.1, 26.6, 34.0, 52.4, -3.9], [-346.8, 552.7, 666.8]),
]

#: The rest pose pib is delivered with, in degrees (pib-backend).
REST = {
    "shoulder_vertical_left": -68, "shoulder_horizontal_left": 89,
    "shoulder_vertical_right": -70, "shoulder_horizontal_right": -90,
}


def places(arm, count, seed=0):
    """Places around pib, most of them within the arm's reach."""
    side = -1 if arm == "left" else 1
    rng = np.random.default_rng(seed)
    return [np.array([rng.uniform(-500, 100), side * rng.uniform(-100, 600), rng.uniform(0, 900)])
            for _ in range(count)]


# ==================== the arm model ====================


@pytest.mark.parametrize("arm, webots, tip", MEASURED)
def test_the_model_is_pibs_arm(arm, webots, tip):
    model = [-angle if name in k.WEBOTS_MIRRORED_JOINTS else angle
             for name, angle in zip(k.ARM_JOINTS[arm], webots)]
    assert forward_kinematics(arm, model) == pytest.approx(tip, abs=1.0)


@pytest.mark.parametrize("arm", ARMS)
def test_the_model_is_that_of_the_pib_sdk(arm):
    pytest.importorskip("roboticstoolbox")
    from pib3.dh_model import PibLeft, PibRight

    robot = PibLeft() if arm == "left" else PibRight()
    for q in np.random.default_rng(1).uniform(-1.5, 1.5, (20, 6)):
        wrist = (robot.fkine(q) * robot.tool.inv()).A
        assert k._link_frames(arm, q[None])[-1][0] == pytest.approx(wrist, abs=1e-6)


def test_the_two_arms_are_mirror_images():
    left = forward_kinematics("left", [-60, 50, 10, 40, 20, 5])
    right = forward_kinematics("right", [60, -50, -10, 40, -20, 5])
    assert right == pytest.approx(left * [1, -1, 1], abs=25)      # pib is not quite symmetric


def test_angles_may_be_given_by_joint():
    angles = {Joint.SHOULDER_VERTICAL_LEFT: 10, Joint.SHOULDER_HORIZONTAL_LEFT: 20,
              "upper_arm_left_rotation": 30, "elbow_left": 40, "lower_arm_left_rotation": 50,
              "wrist_left": 5, "turn_head_motor": 77}
    assert forward_kinematics("left", angles) == pytest.approx(
        forward_kinematics("left", [10, 20, 30, 40, 50, 5]))
    del angles["elbow_left"]
    with pytest.raises(ValueError, match="elbow_left"):
        forward_kinematics("left", angles)
    with pytest.raises(ValueError, match="six joints"):
        forward_kinematics("left", [1, 2, 3])


@pytest.mark.parametrize("arm", ARMS)
@pytest.mark.parametrize("point", ["index_finger", "pencil_grip"])
def test_a_pen_makes_the_hand_longer(arm, point):
    pose = [-30, 40, 10, 50, 0, 0]
    ends = [forward_kinematics(arm, pose, point, pen_length=length) for length in (0, 80)]
    assert np.linalg.norm(ends[1] - ends[0]) == pytest.approx(80)


# ==================== one place ====================


@pytest.mark.parametrize("arm", ARMS)
def test_a_solution_brings_the_fingertip_there(arm):
    lower, upper = np.degrees(k.arm_limits(arm))
    reached = 0
    for place in places(arm, 60):
        solution = solve_ik(arm, place)
        if not solution:
            assert solution.reason
            continue
        reached += 1
        assert solution.reason == ""
        assert forward_kinematics(arm, solution.angles) == pytest.approx(place, abs=1.0)
        assert solution.position == pytest.approx(place, abs=1.0)
        assert (solution.angles_deg >= lower - 1e-6).all() and (solution.angles_deg <= upper + 1e-6).all()
        q = np.radians(solution.angles_deg)[None]
        assert not k._touches_body(arm, q, k.hand_tool(arm))[0]
    assert reached > 25


def test_the_same_question_gets_the_same_answer():
    first = solve_ik("left", [-350, -200, 400])
    k._sampled_poses.cache_clear()
    assert solve_ik("left", [-350, -200, 400]) == first


def test_it_says_why_a_place_is_out_of_reach():
    far = solve_ik("left", [-900, -200, 400])
    assert not far
    assert "out of the left arm's reach" in far.reason
    assert np.linalg.norm(np.array(far.position) - [-900, -200, 400]) == pytest.approx(far.error_mm, abs=0.1)
    assert "through pib's body" in solve_ik("left", [0, 0, 300]).reason
    assert "look like metres" in solve_ik("left", [-0.35, -0.2, 0.4]).reason


def test_no_tolerance_means_as_close_as_possible():
    solution = solve_ik("left", [-350, -200, 400], tolerance_mm=0)
    assert solution and solution.error_mm < 0.01
    assert verify_ik("left", [-350, -200, 400], config=pib3.IKConfig(tolerance=0))[2]


def test_the_finger_points_as_wished_as_far_as_the_arm_can():
    for place in places("right", 30, seed=3):
        free = solve_ik("right", place)
        for name in ("up", "forward", "down"):
            wished = np.array(k.DIRECTIONS[name])
            solution = solve_ik("right", place, pointing=name)
            assert bool(solution) == bool(free), "a wish must not put a place out of reach"
            if solution:
                assert np.dot(solution.direction, wished) >= np.dot(free.direction, wished) - 0.01
    up = solve_ik("left", [-300, -200, 700], pointing="up")
    assert up.direction[2] > 0.95
    same = solve_ik("left", [-300, -200, 700], pointing=[0, 0, 5])
    assert same.angles_deg == pytest.approx(up.angles_deg)


def test_the_arm_turns_little_if_it_is_there_already():
    here = np.array([-50.0, 40.0, 10.0, 50.0, 0.0, 0.0])
    beside = forward_kinematics("left", here) + [0, 0, 10]
    assert solve_ik("left", beside, start=here).angles_deg == pytest.approx(here, abs=10)


def test_where_the_arm_is_puts_no_place_out_of_reach():
    for place in places("left", 20, seed=4):
        free = bool(solve_ik("left", place))
        for start in ([-68, 89, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0], [80, -80, 80, 90, 80, 30]):
            for pointing in (None, "up"):
                assert bool(solve_ik("left", place, start=start, pointing=pointing)) == free


@pytest.mark.parametrize("arm", ARMS)
def test_the_arm_keeps_out_of_the_head(arm):
    """The camera is in there. Behind the head the hand may come only from its own side."""
    side = -1 if arm == "left" else 1
    assert "body" in solve_ik(arm, [0, -side * 200, 650]).reason
    reached = 0
    for x, y, z in np.random.default_rng(7).uniform([-350, -300, 600], [50, 300, 800], (40, 3)):
        solution = solve_ik(arm, [x, y, z])
        reached += solution.reached
        if solution:
            frames = k._link_frames(arm, np.radians(solution.angles_deg)[None])
            elbow, wrist, tip = frames[4][0, :3, 3], frames[5][0, :3, 3], np.array(solution.position)
            on_the_arm = [a + (b - a) * s for a, b in ((elbow, wrist), (wrist, tip))
                          for s in np.linspace(0, 0.9, 10)]
            in_the_head = [p for p in on_the_arm if np.hypot(p[0] - 7.6, p[1]) < 116 and 600 < p[2] < 806]
            assert not in_the_head, (x, y, z)
    assert reached > 10


def test_the_arm_goes_round_the_body():
    """Of several poses it takes one whose way does not lead through the torso."""
    rest = np.radians([-68, 89, 0, 0, 0, 0])
    tool, limits = k.hand_tool("left"), k.arm_limits("left")
    avoided = 0
    for place in places("left", 90, seed=2):
        found = k._solutions("left", place, tool, None, limits, rest)[0]
        if len(found):
            through = k._way_through_body("left", rest, found, tool)
            assert not through[0] or through.all()
            avoided += not through[0] and through.any()
    assert avoided


@pytest.mark.parametrize("arguments, message", [
    (("both", [-300, 0, 400]), "arm must be"),
    (("left", [-300, 0]), "three numbers"),
    (("left", [-300, 0, float("nan")]), "three numbers"),
    (("left", "here"), "three numbers"),
    (("left", [-300, 0, 400], "elbow"), "index_finger, palm, pencil_grip"),
    (("left", [-300, 0, 400], "palm", "north"), "forward, backward"),
    (("left", [-300, 0, 400], "palm", [0, 0, 0]), "must not be"),
])
def test_mistakes_get_a_message(arguments, message):
    with pytest.raises(ValueError, match=message):
        solve_ik(*arguments)


def test_a_pen_cannot_be_shorter_than_nothing():
    with pytest.raises(ValueError, match="pen_length"):
        solve_ik("left", [-300, -200, 400], pen_length=-5)


def test_verify_ik_answers_as_ever():
    angles, error, ok = verify_ik("left", [150, 0, 350])
    assert ok and error < 1 and len(angles) == 6
    assert verify_ik("left", [100, 200, 300]) == (None, float("inf"), False)


def test_the_sdks_tool_point_is_the_middle_of_the_hand():
    """``tool_offset=(0, 0, 0)`` asks for the same point as pib_sdk does."""
    pytest.importorskip("roboticstoolbox")
    from pib3.dh_model import PibLeft

    angles, _, ok = verify_ik("left", [-350, -200, 400], tool_offset=(0, 0, 0))
    assert ok
    assert PibLeft().fkine(np.radians(angles)).t == pytest.approx([-350, -200, 400], abs=2.5)


# ==================== the camera ====================


def test_what_the_camera_sees_is_in_front_of_pib():
    ahead = k.camera_to_base([0, 0, 500])
    assert ahead == pytest.approx([-591, 0, 643.6])
    assert k.camera_to_base([100, 0, 500])[1] < ahead[1]          # x counts to pib's left
    assert k.camera_to_base([0, 100, 500])[2] > ahead[2]          # y counts up
    assert k.base_to_camera(k.camera_to_base([10, 20, 300])) == pytest.approx([10, 20, 300])
    with pytest.raises(ValueError, match="point_camera"):
        k.camera_to_base([1, 2])


def test_the_camera_is_where_the_pib_sdk_says():
    pytest.importorskip("roboticstoolbox")
    from pib3.dh_model import CAMERA_TRANSFORM, SE3, camera_to_base

    for place in ([0, 0, 0], [100, -50, 700]):
        assert camera_to_base(place) == pytest.approx((CAMERA_TRANSFORM * SE3(place)).t, abs=1e-6)


# ==================== which way the shoulders turn ====================


def test_the_rest_pose_tells_how_a_robot_counts():
    radians = {name: np.radians(angle) for name, angle in REST.items()}
    assert k.joints_mirrored_in(radians) == {"shoulder_vertical_right"}
    radians["shoulder_vertical_right"] *= -1
    assert k.joints_mirrored_in(radians) == set()


def test_a_pose_that_shows_nothing_changes_nothing():
    assert k.joints_mirrored_in({}) == set()


# ==================== a path ====================


@pytest.mark.parametrize("arm", ARMS)
def test_the_hand_follows_a_path_without_jumps(arm):
    side = -1 if arm == "left" else 1
    turn = np.linspace(0, 2 * np.pi, 300)
    circle = np.stack([-350 + 60 * np.cos(turn), side * 250 + 60 * np.sin(turn), np.full(300, 400.0)], axis=1)
    done = []
    q, reached = k.solve_path(arm, circle, k.hand_tool(arm), progress=lambda n, ok: done.append((n, ok)))
    assert reached.all()
    assert k._hand(arm, q, k.hand_tool(arm))[0] == pytest.approx(circle, abs=0.1)
    assert np.degrees(np.abs(np.diff(q, axis=0)).max()) < 3
    assert done[-1] == (300, True)


def test_places_out_of_reach_are_marked():
    """The hand goes on where it can, and as close as it can elsewhere."""
    line = np.stack([np.linspace(-350, -1000, 100), np.full(100, -200.0), np.full(100, 400.0)], axis=1)
    q, reached = k.solve_path("left", line, k.hand_tool("left"))
    assert reached[:20].all() and not reached[-20:].any()
    away = k._hand("left", q, k.hand_tool("left"))[0][-1]
    assert np.linalg.norm(away - [-13, -219, 480]) > 550, "the arm is stretched towards the line"


def test_paths_without_anything_to_reach():
    q, reached = k.solve_path("left", np.empty((0, 3)), k.hand_tool("left"))
    assert q.shape == (0, 6) and len(reached) == 0
    q, reached = k.solve_path("left", [[-2000, 0, 0], [-2000, 0, 10]], k.hand_tool("left"))
    assert q.shape == (2, 6) and not reached.any()
    away = np.linalg.norm(k._hand("left", q, k.hand_tool("left"))[0] - [-2000, 0, 0], axis=1)
    assert away == pytest.approx(solve_ik("left", [-2000, 0, 0]).error_mm, abs=10), "stretched towards it"


def test_a_path_begins_where_the_arm_is():
    start = np.radians([-50, 40, 10, 50, 0, 0])
    begin = k._hand("left", start[None], k.hand_tool("left"))[0][0]
    q, reached = k.solve_path("left", [begin, begin + [0, 0, 5]], k.hand_tool("left"), start=start)
    assert reached.all()
    assert np.degrees(np.abs(q[0] - start).max()) < 10


def test_the_public_names():
    assert pib3.solve_ik is k.solve_ik and pib3.IKSolution is k.IKSolution
