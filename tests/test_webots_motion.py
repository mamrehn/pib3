"""The simulated robot moves like the real one, without Webots.

Speeds and ramps are those of the servos, timeouts and playback count
simulated time, and a program that is started in an unusual way (a saved
world, a second ``Webots()``, no ``connect()``) still works or says why not.
"""

import gc
import math
import sys
import threading
import time

import numpy as np
import pytest

import pib3
from pib3 import EmergencyStopError, Joint, Trajectory
from pib3.backends.hints import already_hinted, reset_hints
from pib3.backends.robot import RealRobotBackend
from pib3.backends.webots import JOINT_TO_WEBOTS_MOTOR, WebotsBackend
from pib3.kinematics import ARM_JOINTS, WEBOTS_MIRRORED_JOINTS

from .fake_webots import TIMESTEP, controller_module


@pytest.fixture
def controller(monkeypatch):
    """The ``controller`` module of a program that has just been started."""
    reset_hints()
    module = controller_module()
    monkeypatch.setitem(sys.modules, "controller", module)
    return module


def make_sim(**options):
    return WebotsBackend(**{"stop_button": False, "estop_keys": False, **options})


@pytest.fixture
def sim(controller):
    backend = make_sim()
    backend.connect()
    return backend


def motor(sim, joint):
    return sim._robot.devices[JOINT_TO_WEBOTS_MOTOR[Joint(joint).value]]


# ==================== starting ====================


def test_a_robot_that_starts_elsewhere_is_moved_to_zero(monkeypatch, caplog):
    # Webots saves the joint angles with the world. pib3 used to drive such a
    # joint to the mirrored angle.
    monkeypatch.setitem(sys.modules, "controller", controller_module(
        start={"shoulder_vertical_left": 0.5, "head_horizontal": -0.4, "index_left_proximal": 1.0}))
    sim = make_sim()
    sim.connect()
    assert sim.get_joint(Joint.SHOULDER_VERTICAL_LEFT, unit="rad") == pytest.approx(0, abs=0.01)
    assert sim.get_joint(Joint.TURN_HEAD, unit="rad") == pytest.approx(0, abs=0.01)
    assert sim._robot.devices["index_left_proximal"].sensor.value == pytest.approx(0, abs=0.01)
    assert "saved with moved joints (turn_head_motor, shoulder_vertical_left)" in caplog.text


def test_connecting_again_changes_nothing(sim):
    sim.set_joint(Joint.TURN_HEAD, 80)
    steps = sim._robot.steps
    sim.connect()
    with sim:
        assert sim.get_joint(Joint.TURN_HEAD, timeout=0) == pytest.approx(80, abs=2)
    assert sim._robot.steps == steps


def test_a_second_object_continues_the_same_motion(controller):
    def helper():
        first = make_sim()
        first.connect()
        first.set_joint(Joint.TURN_HEAD, 100, async_=True)
    helper()                                 # its object is gone afterwards
    gc.collect()
    second = make_sim()
    second.connect()
    assert second.get_joint(Joint.TURN_HEAD) == pytest.approx(100, abs=0.5)
    # ramped, not at the proto's 20 rad/s
    trace = motor(second, Joint.TURN_HEAD).trace
    fastest = max(abs(b - a) for a, b in zip(trace, trace[1:])) / (TIMESTEP / 1000)
    assert math.degrees(fastest) <= 150 + 1e-6


def test_the_programs_own_robot_object_is_used(controller):
    own = controller.Robot()
    sim = make_sim()
    sim.connect()
    assert sim._robot is own and len(sim._motors) == 26


def test_a_stop_latches_every_object(controller):
    first, second = make_sim(), make_sim()
    first.connect()
    second.connect()
    second.set_joint(Joint.TURN_HEAD, 100, async_=True)
    first.stop(reason="Space key")
    assert second.stopped and second.stop_reason == "Space key"
    with pytest.raises(EmergencyStopError):
        second.set_joint(Joint.TURN_HEAD, 0)


def test_forgetting_to_connect_is_an_error_not_silence():
    sim = make_sim()
    trajectory = Trajectory(joint_names=["elbow_left"], waypoints=np.zeros((3, 1)))
    for call in (sim.step, sim.go_home, sim.get_joints, sim.camera.get_frame,
                 sim.ai.get_detections, lambda: sim.sleep(1),
                 lambda: sim.get_joint(Joint.TURN_HEAD),
                 lambda: sim.set_joint(Joint.TURN_HEAD, 50),
                 lambda: sim.run_trajectory(trajectory),
                 lambda: sim.set_joints_sequence([{Joint.TURN_HEAD: 50}])):
        with pytest.raises(ConnectionError, match="with pib3.Webots"):
            call()


def test_outside_webots_the_error_says_what_to_do(monkeypatch):
    monkeypatch.setitem(sys.modules, "controller", None)
    with pytest.raises(ImportError, match="started by Webots"):
        make_sim().connect()


# ==================== speed and ramp ====================


def test_speed_is_honoured_and_capped_at_the_motor_maximum(sim):
    elbow, wrist = motor(sim, Joint.ELBOW_LEFT), motor(sim, Joint.WRIST_LEFT)
    elbow.stuck = wrist.stuck = True                       # far from the target
    wrist.vmax = 1.0
    sim.set_joints({"elbow_left": 1.5, "wrist_left": 0.5}, unit="rad", async_=True, speed=90)
    for _ in range(60):
        sim.step()
    assert elbow.velocity == pytest.approx(math.radians(90))
    assert wrist.velocity <= 1.0


def test_the_default_motion_is_that_of_the_real_robot(sim):
    elbow = motor(sim, Joint.ELBOW_LEFT)
    elbow.stuck = True
    sim.set_joint(Joint.ELBOW_LEFT, 1.5, unit="rad", async_=True)
    for _ in range(60):
        sim.step()
    assert elbow.velocity == pytest.approx(math.radians(150), rel=0.02)
    assert WebotsBackend.DEFAULT_SPEED == RealRobotBackend.DEFAULT_SPEED
    assert WebotsBackend.DEFAULT_ACCELERATION == RealRobotBackend.DEFAULT_MOTION_ACCELERATION / 100
    assert WebotsBackend.DEFAULT_DECELERATION == RealRobotBackend.DEFAULT_MOTION_DECELERATION / 100


def test_the_head_stops_at_the_target_without_overshooting(sim):
    head = motor(sim, Joint.TURN_HEAD)
    assert sim.set_joint(Joint.TURN_HEAD, 0.0)
    for goal in [40.0, 50.0, 60.0, 100.0, 40.0]:
        head.trace = []
        first = head.sensor.value
        assert sim.set_joint(Joint.TURN_HEAD, goal)            # blocking
        here = sim.get_joint(Joint.TURN_HEAD, timeout=0)
        assert here == pytest.approx(goal, abs=2.0)            # arrived when it says so
        # Never beyond the goal. (A blocking move counts as arrived within
        # the 2 % tolerance, as on the robot, so the next one may start while
        # the head still creeps on and brakes that first.)
        goal_rad = sim._percent_to_radians("turn_head_motor", goal)
        if goal_rad > first:
            assert max(head.trace) <= goal_rad + 1e-9
        else:
            assert min(head.trace) >= goal_rad - 1e-9


def test_a_move_takes_as_long_as_on_the_robot(sim):
    # 0 % -> 40 % of the head is 72 deg: at 150 deg/s^2 up and down the
    # servo never reaches 150 deg/s, the triangle takes 2 * sqrt(72 / 150) s.
    sim.set_joint(Joint.TURN_HEAD, 0.0)
    t0 = sim._robot.getTime()
    sim.set_joint(Joint.TURN_HEAD, 40.0)
    assert sim._robot.getTime() - t0 == pytest.approx(2 * math.sqrt(72 / 150), abs=0.25)
    # and the speed never exceeds what the robot allows
    trace = motor(sim, Joint.TURN_HEAD).trace
    fastest = max(abs(b - a) for a, b in zip(trace, trace[1:])) / 0.032
    assert math.degrees(fastest) <= 150 + 1e-6


def test_a_target_moved_closer_is_passed_and_approached_again(sim):
    # A control loop sends a new target the joint cannot stop for in time:
    # like the servo it brakes with its deceleration, passes it, comes back.
    head = motor(sim, Joint.TURN_HEAD)
    sim.set_joint(Joint.TURN_HEAD, 0.0)
    sim.set_joint(Joint.TURN_HEAD, 100.0, async_=True)
    for _ in range(35):                       # ~1.1 s: at full speed, mid-way
        sim.step()
    here = sim.get_joint(Joint.TURN_HEAD, timeout=0)
    assert 30.0 < here < 80.0
    assert sim.set_joint(Joint.TURN_HEAD, here)              # blocking: waits until back
    assert sim.get_joint(Joint.TURN_HEAD, timeout=0) == pytest.approx(here, abs=2.0)
    assert max(head.trace) > sim._percent_to_radians("turn_head_motor", here)   # it did pass


def test_the_old_instant_motors_are_still_there(controller):
    sim = make_sim(realistic_motion=False)
    sim.connect()
    sim.set_joint(Joint.INDEX_LEFT, 0.5, unit="rad", async_=True)
    assert motor(sim, Joint.INDEX_LEFT).velocity == pytest.approx(20.0)
    assert sim._robot.devices["index_left_proximal"].target == pytest.approx(0.5)


def test_both_segments_of_a_finger_move_together(sim):
    sim.set_joint(Joint.INDEX_LEFT, 0)       # 0 % = closed
    outer, inner = motor(sim, Joint.INDEX_LEFT), sim._robot.devices["index_left_proximal"]
    assert outer.trace[-1] == inner.trace[-1] == pytest.approx(math.pi / 2, abs=0.04)


def test_the_simulated_wrist_reaches_less_than_the_real_one(sim, caplog):
    # 100 % is +90 deg on the robot. The proto ends at +30: say so once and
    # come back at once, instead of waiting for an angle that never comes.
    t0 = sim._robot.getTime()
    assert sim.set_joint(Joint.WRIST_LEFT, 100) is False
    assert sim._robot.getTime() - t0 < 1.5
    assert already_hinted("clamp-wrist_left") and "66.6667 %" in caplog.text
    assert sim.get_joint(Joint.WRIST_LEFT, unit="deg") == pytest.approx(30, abs=1)
    assert sim.set_joint(Joint.WRIST_LEFT, 20, unit="deg")


# ==================== simulated time ====================


def test_timeouts_count_simulated_time(sim):
    # A slow laptop: every step takes long in real time. The blocking move
    # must still wait for the joint instead of giving up after 3 wall seconds.
    real_step = sim._robot.step

    def slow_step(ms):
        time.sleep(0.004)
        return real_step(ms)

    sim._robot.step = slow_step
    sim.set_joint(Joint.TURN_HEAD, 0.0)
    assert sim.set_joint(Joint.TURN_HEAD, 100.0, timeout=0.5) is False   # 0.5 s simulated
    assert sim.set_joint(Joint.TURN_HEAD, 100.0)


@pytest.mark.parametrize("rate_hz", [5, 20, 30, 50, 120])
def test_a_trajectory_takes_as_long_as_its_rate_says(sim, rate_hz):
    # The waypoints used to be stretched to whole time steps: 50 Hz ran at 31.
    n = 4 * rate_hz + 1
    column = 0.5 * np.sin(np.linspace(0, 2 * np.pi, n))
    trajectory = Trajectory(joint_names=["elbow_left"], waypoints=column[:, None])
    seen = []
    t0 = sim._robot.getTime()
    assert sim.run_trajectory(trajectory, rate_hz=rate_hz, approach_speed=0,
                              progress_callback=lambda i, total: seen.append((i, total)))
    assert sim._robot.getTime() - t0 == pytest.approx(n / rate_hz, abs=TIMESTEP / 1000)
    assert seen == [(i + 1, n) for i in range(n)]
    assert motor(sim, Joint.ELBOW_LEFT).target == pytest.approx(column[-1], abs=1e-6)
    assert max(motor(sim, Joint.ELBOW_LEFT).trace) == pytest.approx(0.5, abs=0.06)


def test_a_sequence_runs_in_simulated_time(sim):
    t0 = sim._robot.getTime()
    began = time.monotonic()
    assert sim.set_joints_sequence(
        [{Joint.TURN_HEAD: p} for p in (40, 60, 40, 60, 50)], rate_hz=2)
    assert sim._robot.getTime() - t0 == pytest.approx(4 / 2, abs=0.1)
    assert time.monotonic() - began < 1.0
    assert min(motor(sim, Joint.TURN_HEAD).trace) < math.radians(-15)    # it moved


def test_sleep_lets_the_simulation_go_on(sim):
    sim.set_joint(Joint.TURN_HEAD, 100, async_=True)
    t0 = sim._robot.getTime()
    assert sim.sleep(2.0) is True
    assert sim._robot.getTime() - t0 == pytest.approx(2.0, abs=TIMESTEP / 1000)
    assert sim.get_joint(Joint.TURN_HEAD, timeout=0) == pytest.approx(100, abs=0.5)


def test_sleep_ends_with_a_stop_or_the_simulation(sim):
    robot = sim._robot
    timer = threading.Timer(0.05, sim.stop)
    robot.step = lambda ms, step=robot.step: (time.sleep(0.005), step(ms))[1]
    timer.start()
    assert sim.sleep(60) is False
    assert robot.getTime() < 10 and not sim._pending_halt
    before = robot.getTime()
    assert sim.sleep(0.5) is False                 # stopped before: time goes on
    assert robot.getTime() - before == pytest.approx(0.5, abs=TIMESTEP / 1000)
    sim.resume()
    robot.quits_after = robot.steps + 3
    assert sim.sleep(60) is False


def test_the_arm_goes_on_moving_while_pib_speaks(sim, monkeypatch):
    monkeypatch.setattr(sim, "_speak_with_piper",
                        lambda *a, **k: time.sleep(0.4) or True)
    sim.set_joint(Joint.TURN_HEAD, 100, async_=True)
    before, t0 = sim.get_joint(Joint.TURN_HEAD, timeout=0), sim._robot.getTime()
    assert sim.speak("Ich drehe jetzt den Kopf") is True
    assert sim.get_joint(Joint.TURN_HEAD, timeout=0) > before + 3
    # no faster than real time, although this simulation could
    assert sim._robot.getTime() - t0 == pytest.approx(0.4, abs=0.15)


def test_an_instant_read_does_not_step(sim):
    motor(sim, Joint.ELBOW_LEFT).sensor.value = 0.3
    steps = sim._robot.steps
    assert sim.get_joint(Joint.ELBOW_LEFT, unit="rad", timeout=0) == pytest.approx(0.3)
    assert sim.get_joints([Joint.ELBOW_LEFT], unit="rad", timeout=0) == {
        "elbow_left": pytest.approx(0.3)}
    assert sim._robot.steps == steps


def test_reading_waits_until_the_joints_rest(sim):
    sim.set_joints({Joint.TURN_HEAD: 90, Joint.ELBOW_LEFT: 80}, async_=True)
    pose = sim.get_joints([Joint.TURN_HEAD, Joint.ELBOW_LEFT])
    assert pose == {"turn_head_motor": pytest.approx(90, abs=0.1),
                    "elbow_left": pytest.approx(80, abs=0.1)}


def test_a_program_ends_when_webots_does(sim):
    sim._robot.quits_after = sim._robot.steps + 5
    assert sim.set_joint(Joint.TURN_HEAD, 100) is False
    assert sim.step() is False


# ==================== camera ====================


def test_the_first_image_needs_no_step(sim):
    """It was None, although the same program works on the robot."""
    steps = sim._robot.steps
    assert sim.camera.get_frame(timeout=0) is None       # nothing rendered yet, and no wait
    assert sim._robot.steps == steps
    assert sim.camera.get_frame().to_numpy().shape == (36, 64, 3)
    assert sim._robot.steps == steps + 1


def test_the_first_objects_need_no_step(sim):
    assert sim.ai.get_detections(timeout=0) == [] and sim._robot.steps == 2
    assert [thing.label for thing in sim.ai.get_detections(latest_only=True)] == ["ball"]
    assert sim.camera.get_frame().frame_id == 1
    assert sim._robot.steps == 3                         # later calls do not wait
    sim.ai.stop()
    sim.ai.set_model("recognition")
    assert len(sim.ai.get_detections()) == 1


def test_a_loop_over_frames_needs_no_step(sim):
    brightness = []
    for frame in sim.camera.frames():
        brightness.append(int(frame.to_numpy()[0, 0, 0]))
        if len(brightness) == 5:
            break
    assert brightness == list(range(brightness[0], brightness[0] + 5))
    assert frame.frame_id == 5 and sim.camera.get_frame() is frame      # no step in between
    assert sim.camera.get_frame(new=True, timeout=0) is None            # nor a wait
    assert sim.camera.get_frame(new=True).frame_id == 6


def test_two_loops_over_frames_both_get_every_image(sim):
    video, search = sim.camera.frames(), sim.camera.frames()
    for n in range(1, 4):
        assert next(video).frame_id == next(search).frame_id == n


def test_the_loop_over_frames_ends_with_webots(sim):
    sim._robot.quits_after = sim._robot.steps + 4
    assert len(list(sim.camera.frames())) == 4


def test_drawing_on_an_image_changes_nobody_elses(sim):
    image = sim.camera.get_frame().to_numpy()
    image[:] = 255
    assert sim.camera.get_frame().to_numpy().max() < 255


# ==================== emergency stop ====================


def test_a_stop_from_another_thread_is_applied_on_the_main_thread(sim):
    elbow = motor(sim, Joint.ELBOW_LEFT)
    elbow.stuck, elbow.sensor.value = True, 0.25
    sim.set_joint(Joint.ELBOW_LEFT, 1.0, unit="rad", async_=True)
    t = threading.Thread(target=sim.stop)
    t.start()
    t.join()
    assert sim._pending_halt
    assert elbow.target == pytest.approx(1.0)            # untouched yet
    sim.step()
    assert elbow.target == pytest.approx(0.25)           # frozen here
    assert not sim._pending_halt


def test_the_stop_key_works_in_the_3d_view(controller):
    sim = make_sim(estop_keys=True)
    sim.connect()
    assert not sim.estop_armed                           # connecting arms nothing
    elbow = motor(sim, Joint.ELBOW_LEFT)
    elbow.stuck = True
    sim.set_joint(Joint.ELBOW_LEFT, 0.5, unit="rad", async_=True)
    keyboard = sim._robot.keyboard
    assert sim.estop_armed and keyboard.enabled_with == TIMESTEP
    assert sim.estop_keys == ("space",)
    assert sim._stop_triggers() == ["click", "space3d"]  # what the STOP window lists
    assert sim.STOP_EFFECT == "sim"
    elbow.sensor.value = 0.2
    keyboard.queue = [ord("A"), 32]                      # some key, then Space
    sim.step()
    assert sim.stopped and "Space" in sim.stop_reason
    assert elbow.target == pytest.approx(0.2)            # frozen
    with pytest.raises(EmergencyStopError, match="emergency stop"):
        sim.set_joint(Joint.ELBOW_LEFT, 0.9, unit="rad", async_=True)


def test_the_stop_ends_a_trajectory_and_a_move(controller):
    sim = make_sim(estop_keys=True)
    sim.connect()
    sim.set_joint(Joint.TURN_HEAD, 50)
    robot = sim._robot

    def press_space_after(steps):
        def step(ms, original=type(robot).step, at=robot.steps + steps):
            if robot.steps == at:
                robot.keyboard.queue.append(32)
            return original(robot, ms)
        robot.step = step

    press_space_after(10)
    trajectory = Trajectory(joint_names=["elbow_left"], waypoints=np.linspace(0, 1, 100)[:, None])
    assert sim.run_trajectory(trajectory, approach_speed=0) is False
    assert robot.steps * TIMESTEP < 3000
    sim.resume()
    press_space_after(5)
    assert sim.set_joint(Joint.TURN_HEAD, 100) is False
    assert abs(sim.get_joint(Joint.TURN_HEAD, timeout=0)) < 90


def test_the_stop_key_can_be_switched_off(sim):
    sim.set_joint(Joint.ELBOW_LEFT, 0.5, unit="rad", async_=True)
    assert sim._robot.keyboard.enabled_with is None


# ==================== rest pose ====================


def test_go_home_lets_the_arms_hang(sim):
    assert sim.go_home()
    pose = sim.get_joints(["shoulder_vertical_left", "elbow_left", "turn_head_motor"], unit="deg")
    assert pose == {"shoulder_vertical_left": pytest.approx(90, abs=3),
                    "elbow_left": pytest.approx(-45, abs=3),
                    "turn_head_motor": pytest.approx(0, abs=3)}


# ==================== hands ====================


@pytest.mark.parametrize("arm, place", [("left", [-400, -200, 500]), ("right", [-350, 250, 650])])
def test_the_hand_goes_to_a_place(sim, arm, place):
    assert sim.move_hand(arm, place)
    assert sim.get_hand_position(arm) == pytest.approx(place, abs=5)
    # Independent of pib3's own way back: Webots' angles, measured at the 3D model.
    names = ARM_JOINTS[arm]
    webots = np.degrees([motor(sim, name).target for name in names])
    model = [-a if name in WEBOTS_MIRRORED_JOINTS else a for name, a in zip(names, webots)]
    assert pib3.forward_kinematics(arm, model) == pytest.approx(place, abs=1)


def test_where_the_hand_is(sim):
    """The arms hang: measured in Webots."""
    sim.go_home()
    sim.sleep(1)
    assert sim.get_hand_position("left") == pytest.approx([-42.0, -224.9, -160.4], abs=3)
    assert sim.get_hand_position("right") == pytest.approx([-42.6, 225.4, -160.5], abs=3)
    palm = sim.get_hand_position("right", "palm")
    assert palm[2] == pytest.approx(-160.5 + 120, abs=15), "the palm is above the fingertip"


def test_a_place_out_of_reach_moves_nothing(sim):
    before = motor(sim, "elbow_left").target
    with pytest.raises(ValueError, match="out of the left arm's reach.*x counts backwards"):
        sim.move_hand("left", [900, -200, 400])
    with pytest.raises(ValueError, match="through pib's body"):
        sim.move_hand("left", [0, 0, 300])
    with pytest.raises(ValueError, match=r"get to \[-0.35, -0.2, 0\]: these look like metres"):
        sim.move_hand("left", [-0.35, -0.2, -0.0])
    for wrong in (dict(arm="lft"), dict(point="nose"), dict(pointing="north"), dict(xyz_mm=[1, 2])):
        with pytest.raises(ValueError):
            sim.move_hand(**{"arm": "left", "xyz_mm": [-400, -200, 500], **wrong})
    assert motor(sim, "elbow_left").target == before


def test_a_small_step_of_the_hand_is_a_small_step_of_the_arm(sim):
    names = ARM_JOINTS["left"]
    sim.move_hand("left", [-400, -200, 500])
    before = np.degrees([motor(sim, name).target for name in names])
    sim.move_hand("left", [-400, -200, 520])
    after = np.degrees([motor(sim, name).target for name in names])
    assert np.abs(after - before).max() < 12


def test_a_drawing_is_the_same_in_webots(sim):
    """The arm model's angles, turned to how Webots' motors count."""
    sketch = pib3.Sketch([pib3.Stroke([[0.2, 0.2], [0.8, 0.2], [0.8, 0.7]])])
    drawing = pib3.sketch_to_trajectory(sketch, pib3.TrajectoryConfig(point_density=0.04))
    way = []

    def look(done, total):
        way.append(sim.get_hand_position("left", timeout=0))

    assert sim.run_trajectory(drawing, progress_callback=look)
    sim.sleep(0.5)                       # the arm is a little behind
    assert sim.get_hand_position("left") == pytest.approx(drawing.hand_path()[-1], abs=3)
    ink = np.array(way)[np.array(way)[:, 2] < 201.5]
    assert np.ptp(ink[:, 0]) == pytest.approx(0.5 * 80, abs=3) and np.ptp(ink[:, 1]) == pytest.approx(0.6 * 80, abs=3)
    assert motor(sim, "index_left_stretch").target == pytest.approx(0.0, abs=1e-6), "stretched"


def test_an_unknown_joint_in_a_trajectory_is_an_error(sim):
    with pytest.raises(ValueError, match="elbow_left"):
        sim.run_trajectory(pib3.Trajectory(["elbow_lft"], [[0.1]]))
    assert sim.run_trajectory(pib3.Trajectory(["elbow_left"], [])) is True


def test_diagnose_works_at_any_time(controller, capsys):
    sim = make_sim()
    assert "connected" in sim.diagnose()
    sim.connect()
    sim.step()
    text = sim.diagnose()
    assert "simulation time" in text and text in capsys.readouterr().out


def test_pib3_webots_is_this_class():
    assert pib3.Webots is WebotsBackend
