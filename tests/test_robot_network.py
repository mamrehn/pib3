"""The real robot backend over real sockets.

These tests run pib3 with the real ``roslibpy`` and ``tinkerforge`` packages
against ``FakeRobot``, which answers on local ports like the robot does. They
cover what a stand-in for those packages cannot show: several listeners on
one topic, callbacks that use the robot, a second connection in one process,
a lost connection, and two programs that share one robot.
"""

import base64
import logging
import socket
import threading
import time

import cv2
import numpy as np
import pytest

import pib3.backends.audio as audio_module
import pib3.backends.camera as camera_module
from pib3 import (
    CameraFrame,
    EmergencyStopError,
    Joint,
    LowLatencyConfig,
    RobotConfig,
    ServiceError,
    Trajectory,
    forward_kinematics,
    solve_ik,
)
from pib3.backends.hints import reset_hints
from pib3.backends.robot import RealRobotBackend
from pib3.backends.rosbridge import RosConnection
from pib3.config import DEFAULT_HOST
from pib3.kinematics import ARM_JOINTS
from pib3.safety import broadcast_stop, freeze_robot_servos

from .fake_robot import FakeRobot, wait_until

ELBOW = Joint.ELBOW_LEFT


@pytest.fixture
def pib():
    reset_hints()
    with FakeRobot() as robot:
        yield robot


def program(pib, mode="direct", **options):
    """A pib3 program connected to ``pib``; the caller closes it."""
    low_latency = LowLatencyConfig(tinkerforge_port=pib.tinkerforge_port, api_port=pib.api_port)
    backend = RealRobotBackend(
        host=pib.host, port=pib.port, motor_mode=mode, low_latency=low_latency,
        **{"estop_keys": False, "stop_button": False, **options})
    backend.connect()
    return backend


@pytest.fixture
def robot(pib):
    backend = program(pib)
    yield backend
    backend.disconnect()


@pytest.fixture
def ros_robot(pib):
    backend = program(pib, "ros")
    yield backend
    backend.disconnect()


# ==================== what is wrong? ====================


def test_a_robot_without_motor_power_says_so(pib, robot, caplog):
    """The servos take every command then, and nothing moves."""
    assert robot.motors_powered is None
    pib.report_motor_power(False)
    assert wait_until(lambda: robot.motors_powered is False)
    assert "Motor current" not in caplog.text        # nothing was to move yet
    robot.set_joint(ELBOW, 10, unit="deg", async_=True)
    pib.report_motor_power(False)
    robot.set_joint(ELBOW, 20, unit="deg", async_=True)
    assert caplog.text.count("The motors have no power") == 1
    pib.report_motor_power(True)
    assert wait_until(lambda: robot.motors_powered)


def test_the_power_hint_comes_when_the_robot_reports_after_the_command(pib, robot, caplog):
    robot.set_joint(ELBOW, 10, unit="deg", async_=True)
    assert "no power" not in caplog.text
    pib.report_motor_power(False)
    assert wait_until(lambda: "The motors have no power" in caplog.text)


def test_diagnose_finds_nothing_wrong_with_a_healthy_robot(pib, robot, capsys):
    pib.report_motor_power(True)
    pib.ros.services["/get_camera_image"] = lambda _args: {
        "image_base64": base64.b64encode(b"x" * 4096).decode()}
    pib.ros.services["/list_models"] = lambda _args: {
        "models": [{"model_id": "yolo26s_coco_512x288", "available": True, "active": True}]}
    text = robot.diagnose()
    assert text in capsys.readouterr().out
    assert "->" not in text, text                    # no advice needed
    for expected in ("direct, to the servo bricklets", "motor current              on",
                     "not active", "4 kB", "yolo26s_coco_512x288", "16000 Hz"):
        assert expected in text


def test_diagnose_names_the_way_out(pib, robot):
    pib.report_motor_power(False)
    robot.stop("test")
    text = robot.diagnose()
    assert "motor current              OFF" in text and "robot.resume()" in text
    assert "NO IMAGE" in text


def test_diagnose_works_without_a_connection():
    assert "robot.connect()" in RealRobotBackend(host="127.0.0.1").diagnose()


# ==================== connection ====================


def test_connecting_again_after_a_disconnect(pib):
    """roslibpy's own terminate() makes a second connection impossible."""
    for _ in range(3):
        backend = program(pib)
        assert backend.is_connected and backend.low_latency_available
        backend.disconnect()
        assert not backend.is_connected


def test_connect_twice_keeps_the_connection(pib, robot):
    ros = robot.ros
    robot.connect()
    assert robot.ros is ros


def test_two_robots_in_one_program(pib):
    with FakeRobot() as other:
        first, second = program(pib), program(other)
        try:
            first.set_joint(ELBOW, 10, unit="deg", async_=True)
            second.set_joint(ELBOW, 20, unit="deg", async_=True)
            assert wait_until(lambda: other.channel("elbow_left").targets == [2000])
            assert wait_until(lambda: pib.channel("elbow_left").targets == [1000])
            first.disconnect()
            assert second.is_connected
        finally:
            first.disconnect()
            second.disconnect()


def test_a_failed_connection_says_what_is_wrong():
    refused = RealRobotBackend(host="127.0.0.1", port=1, timeout=2)
    with pytest.raises(ConnectionError, match="nothing answers on port 1"):
        refused.connect()
    unknown = RealRobotBackend(host="no-such-pib.invalid", timeout=2)
    with pytest.raises(ConnectionError, match="finds no address for the name"):
        unknown.connect()


def test_the_address_can_come_from_the_environment(monkeypatch):
    monkeypatch.setenv("PIB3_HOST", " pib-07 ")
    assert RealRobotBackend().host == "pib-07"
    assert RobotConfig().host == "pib-07"
    assert RealRobotBackend(host="10.0.0.5").host == "10.0.0.5"
    monkeypatch.delenv("PIB3_HOST")
    assert RealRobotBackend().host == RobotConfig().host == DEFAULT_HOST


def test_a_program_without_an_address_hears_how_to_give_one(monkeypatch):
    monkeypatch.delenv("PIB3_HOST", raising=False)
    monkeypatch.setattr("pib3.config.DEFAULT_HOST", "127.0.0.1")
    monkeypatch.setattr("pib3.backends.robot.DEFAULT_HOST", "127.0.0.1")
    with pytest.raises(ConnectionError, match=r"nothing answers.*Robot\(host=...\).*PIB3_HOST"):
        RealRobotBackend(port=1, timeout=2).connect()


def test_a_server_that_is_not_rosbridge_is_reported(pib):
    backend = RealRobotBackend(host=pib.host, port=pib.api_port, timeout=1.5)
    with pytest.raises(ConnectionError, match="not rosbridge"):
        backend.connect()
    assert not backend.is_connected


def test_using_the_robot_before_connect_says_so():
    backend = RealRobotBackend(host="127.0.0.1")
    path = Trajectory(joint_names=["elbow_left"], waypoints=np.zeros((2, 1)))
    for call in (backend.get_camera_image, backend.go_home, backend.get_joints,
                 backend.camera.get_frame,
                 lambda: backend.speak("Hallo"),
                 lambda: backend.play_audio([0.0] * 100),
                 lambda: backend.record_audio(0.1),
                 lambda: backend.get_joint(ELBOW),
                 lambda: backend.set_joint(ELBOW, 50, async_=True),
                 lambda: backend.run_trajectory(path)):
        with pytest.raises(ConnectionError, match="connect()"):
            call()


def test_disconnect_leaves_no_thread_behind(pib):
    program(pib).disconnect()                 # roslibpy's event loop stays, once
    before = set(threading.enumerate())
    backend = program(pib)
    backend.subscribe_imu(print)
    backend.camera.get_frame(timeout=0.05)
    backend.speak("Hallo.")
    backend.disconnect()

    def left():
        return [t.name for t in threading.enumerate()
                if t not in before and not t.name.startswith("fake-")
                and t.name not in ("pib3 speech", "pib3 audio")]    # idle daemons
    assert wait_until(lambda: not left()), left()


def test_a_lost_connection_comes_back_with_its_subscriptions(pib, ros_robot):
    got = []
    ros_robot.subscribe_imu(got.append)
    assert wait_until(lambda: pib.ros.subscribers("/imu") == 1)

    pib.ros.drop_clients()

    assert wait_until(lambda: not ros_robot.is_connected)
    with pytest.raises(ConnectionError, match="reconnects by itself"):
        ros_robot.get_camera_image()
    # A control loop survives the gap.
    assert ros_robot.set_joint(ELBOW, 50, async_=True) is False
    assert ros_robot.get_joints([ELBOW], timeout=0) == {}
    assert wait_until(lambda: ros_robot.is_connected and pib.ros.subscribers("/imu") == 1,
                      timeout=8)
    pib.ros.publish("/imu", {"n": 1})
    assert wait_until(lambda: got == [{"n": 1}])


def test_a_waiting_call_ends_when_the_connection_breaks(pib, ros_robot):
    pib.ros.services["/slow"] = lambda args: time.sleep(5) or {}
    threading.Timer(0.2, pib.ros.drop_clients).start()
    start = time.monotonic()
    with pytest.raises(ServiceError, match="lost") as error:
        ros_robot.ros.call("/slow", timeout=30)
    assert time.monotonic() - start < 2 and error.value.answered is False


def test_from_config_passes_every_field(pib):
    config = RobotConfig(host=pib.host, port=pib.port, estop_keys=False, stop_button=False,
                         ai_owner="group-3",
                         low_latency=LowLatencyConfig(enabled=False, api_port=pib.api_port))
    backend = RealRobotBackend.from_config(config)
    assert backend.ai_owner == "group-3" and not backend.low_latency_enabled
    backend.low_latency_enabled = False
    config.low_latency.api_port = 1            # the backend has its own copy
    assert backend._low_latency_config.api_port == pib.api_port


# ==================== topics and services ====================


def test_listeners_on_one_topic_are_independent(pib, ros_robot):
    first, second = [], []
    a = ros_robot.subscribe_imu(first.append)
    b = ros_robot.subscribe_imu(second.append)
    assert wait_until(lambda: pib.ros.subscribers("/imu") == 1)     # one for both
    pib.ros.publish("/imu", {"n": 1})
    assert wait_until(lambda: first and second)

    a.unsubscribe()
    pib.ros.publish("/imu", {"n": 2})

    assert wait_until(lambda: second == [{"n": 1}, {"n": 2}])
    assert first == [{"n": 1}] and not a.is_subscribed and b.is_subscribed
    b.unsubscribe()
    assert wait_until(lambda: pib.ros.subscribers("/imu") == 0)


def test_a_callback_may_move_the_robot(pib, ros_robot):
    """A service answer arrives on the thread roslibpy would call back on."""
    result = []
    ros_robot.subscribe_imu(
        lambda message: result.append(ros_robot.set_joint(ELBOW, 10, unit="deg", async_=True)))
    assert wait_until(lambda: pib.ros.subscribers("/imu"))
    pib.ros.publish("/imu", {})
    assert wait_until(lambda: result == [True]) and pib.targets["elbow_left"] == 1000


def test_a_slow_callback_gets_the_newest_image(pib, ros_robot):
    got, busy = [], threading.Event()

    def slow(jpeg):
        got.append(jpeg)
        busy.wait(5)

    sub = ros_robot.subscribe_camera_image(slow)
    assert wait_until(lambda: pib.ros.subscribers("/camera_topic"))
    for n in range(20):
        pib.ros.publish("/camera_topic", {"data": base64.b64encode(b"%d" % n).decode()})
        if n == 0:
            assert wait_until(lambda: got)
    assert wait_until(lambda: sub.dropped == 18)
    busy.set()
    assert wait_until(lambda: got == [b"0", b"19"])


def test_a_broken_callback_is_reported_once_and_keeps_running(pib, ros_robot, caplog):
    calls = []

    def broken(message):
        calls.append(message)
        raise KeyError("x")

    ros_robot.subscribe_imu(broken)
    assert wait_until(lambda: pib.ros.subscribers("/imu"))
    for n in range(3):
        pib.ros.publish("/imu", {"n": n})
    assert wait_until(lambda: len(calls) == 3)
    assert caplog.text.count("The callback for /imu raised an error") == 1


def test_a_subscription_can_end_itself_and_works_with_with(pib, ros_robot):
    got = []

    def once(message):
        got.append(message)
        subscription.unsubscribe()

    subscription = ros_robot.subscribe_imu(once)
    assert wait_until(lambda: pib.ros.subscribers("/imu"))
    pib.ros.publish("/imu", {"n": 1})
    pib.ros.publish("/imu", {"n": 2})
    assert wait_until(lambda: pib.ros.subscribers("/imu") == 0)
    assert got == [{"n": 1}]

    with ros_robot.subscribe_doa_angle(got.append) as inner:
        assert wait_until(lambda: pib.ros.subscribers("/doa_angle"))
    assert not inner.is_subscribed


def test_service_errors_tell_a_refusal_from_silence(pib, ros_robot):
    with pytest.raises(ServiceError, match="does not exist") as missing:
        ros_robot.ros.call("/no_such_service")
    assert missing.value.answered is True

    pib.ros.services["/slow"] = lambda args: time.sleep(1) or {}
    with pytest.raises(ServiceError, match="no answer within 0.2 s") as silent:
        ros_robot.ros.call("/slow", timeout=0.2)
    assert silent.value.answered is False
    assert pib.ros.calls[-1][2] == 0.2                    # rosbridge was told


def test_calls_do_not_wait_for_each_other(pib, ros_robot):
    pib.ros.services["/slow"] = lambda args: time.sleep(1.0) or {}
    pib.ros.services["/quick"] = lambda args: {"ok": True}
    slow = threading.Thread(target=ros_robot.ros.call, args=("/slow",))
    slow.start()
    start = time.monotonic()
    assert ros_robot.ros.call("/quick") == {"ok": True}
    assert time.monotonic() - start < 0.5
    slow.join()


# ==================== camera and AI ====================


def send_image(pib, brightness):
    ok, jpeg = cv2.imencode(".jpg", np.full((36, 64, 3), brightness, np.uint8))
    assert ok
    pib.ros.publish("/camera_topic", {"data": base64.b64encode(jpeg.tobytes()).decode()})


def test_a_loop_over_frames_gets_each_image_once(pib, ros_robot, caplog):
    seen = []
    images = threading.Thread(target=lambda: [
        (wait_until(lambda: len(seen) == n), send_image(pib, 40 * n)) for n in range(5)])
    frames = ros_robot.camera.frames(timeout=0.5)
    ros_robot.camera._ensure_subscribed()
    assert wait_until(lambda: pib.ros.subscribers("/camera_topic"))
    images.start()
    for frame in frames:
        seen.append(round(float(frame.to_numpy().mean()) / 40))
        assert frame.age < 1
    images.join()
    assert seen == [0, 1, 2, 3, 4]
    assert "No new camera image" in caplog.text            # then the camera went silent


def test_two_loops_over_frames_both_get_every_image(pib, ros_robot):
    """One shows the video, the other looks for something: they took images from each other."""
    camera = ros_robot.camera
    camera._ensure_subscribed()
    assert wait_until(lambda: pib.ros.subscribers("/camera_topic"))
    video, search = camera.frames(timeout=2), camera.frames(timeout=2)
    for n in range(1, 4):
        send_image(pib, 40 * n)
        assert next(video).frame_id == n
        assert next(search).frame_id == n
    assert camera.get_frame(new=True, timeout=0) is None       # the loops had them all


def test_a_camera_that_stopped_shows_no_old_image(pib, ros_robot, monkeypatch):
    monkeypatch.setattr(camera_module, "STREAM_STALE_SECONDS", 0.2)
    camera = ros_robot.camera
    assert camera.get_frame(timeout=0) is None
    assert wait_until(lambda: pib.ros.subscribers("/camera_topic"))
    send_image(pib, 10)
    first = camera.get_frame(timeout=2)
    assert camera.get_frame(timeout=0) is first
    time.sleep(0.3)
    assert camera.get_frame(timeout=0) is None
    threading.Timer(0.1, send_image, (pib, 200)).start()
    assert camera.get_frame(timeout=2).frame_id == 2


def test_an_image_can_be_saved(pib, ros_robot, tmp_path):
    frames = CameraFrame.from_numpy(np.full((36, 64, 3), 77, np.uint8))
    for name in ("Foto von Jörg.jpg", "größe.png"):
        frames.save(tmp_path / name)
        data = np.fromfile(tmp_path / name, np.uint8)
        assert abs(cv2.imdecode(data, cv2.IMREAD_COLOR).mean() - 77) < 2
    with pytest.raises(ValueError, match=".jpg or .png"):
        frames.save(tmp_path / "bild.xyz")


# ==================== motors ====================


@pytest.mark.parametrize("motor_table", ["controller", "bricklet_pins", None])
def test_every_motor_moves_its_own_servo(motor_table):
    """With pib-api's new and old motor table, and by discovery without it."""
    with FakeRobot(motor_table=motor_table) as pib:
        backend = program(pib)
        try:
            assert backend.low_latency_available
            for n, name in enumerate(backend.MOTOR_NAMES):
                backend.set_joint(name, n, unit="deg", async_=True)
            assert wait_until(lambda: pib.channel(backend.MOTOR_NAMES[-1]).targets)
            assert [pib.channel(name).target for name in backend.MOTOR_NAMES] == [
                100 * n for n in range(26)]
            assert not pib.ros.calls                       # nothing went through ROS
        finally:
            backend.disconnect()


@pytest.mark.parametrize("motor_table", ["controller", "bricklet_pins"])
def test_direct_mode_and_ros_mode_drive_the_servo_alike(motor_table):
    with FakeRobot(motor_table=motor_table) as pib:
        pib.configure("elbow_left", invert=True)
        pib.configure("turn_head_motor", rotation_range_min=-3000, rotation_range_max=6000,
                      invert=(motor_table == "controller"))
        positions = {"elbow_left": 40.0, "turn_head_motor": -50.0, "wrist_left": 15.0}
        targets = {}
        for mode in ("direct", "ros"):
            backend = program(pib, mode)
            backend.set_joints(positions, unit="deg", async_=True)
            assert wait_until(lambda: pib.channel("wrist_left").targets)
            time.sleep(0.05)
            targets[mode] = {name: pib.channel(name).target for name in positions}
            backend.disconnect()
        assert targets["direct"] == targets["ros"]
        assert targets["ros"]["elbow_left"] == -4000


def test_a_blocking_move_returns_when_the_joint_is_there(pib, robot):
    pib.brickd.requests.clear()
    start = time.monotonic()
    assert robot.set_joint(ELBOW, 30, unit="deg")
    assert 0.8 < time.monotonic() - start < 1.3             # 2 * sqrt(30 / 150) s
    assert robot.get_joint(ELBOW, unit="deg") == pytest.approx(30, abs=0.01)


def test_go_home_is_the_robots_own_rest_pose(pib, robot):
    """Not 0 degrees for every joint: the arms point sideways there."""
    assert robot.go_home(speed=2000)
    for name, position in pib.poses["Startup/Resting"].items():
        assert pib.channel(name).position == pytest.approx(position, abs=20), name
    degrees = robot.get_joints("left_arm", unit="deg")
    assert degrees["shoulder_vertical_left"] == pytest.approx(-68, abs=0.3)
    assert degrees["shoulder_horizontal_left"] == pytest.approx(89, abs=0.3)
    assert robot.home_percent["shoulder_vertical_left"] == pytest.approx(100 * 22 / 180)
    assert robot.home_percent["turn_head_motor"] == pytest.approx(50)


def test_go_home_follows_a_rest_pose_changed_in_cerebra(pib, ros_robot):
    pib.poses["Startup/Resting"]["elbow_left"] = 4000
    assert ros_robot.go_home(async_=True)
    wait_until(lambda: pib.targets["elbow_left"] == 4000)


def test_a_robot_without_a_rest_pose_goes_to_zero_and_says_so(pib, robot, caplog):
    pib.poses.clear()
    robot.set_joint(ELBOW, 40, unit="deg", speed=2000)
    assert robot.go_home(speed=2000)
    assert robot.get_joint(ELBOW, unit="deg") == pytest.approx(0, abs=0.3)
    assert "stretch both arms out sideways" in caplog.text


# ==================== hands ====================


@pytest.mark.parametrize("mode", ["direct", "ros"])
def test_the_hand_goes_to_a_place(pib, mode):
    """This robot counts the right shoulder the other way than the arm model, as its rest pose shows."""
    backend = program(pib, mode)
    try:
        backend.go_home(speed=2000)
        for arm, place in (("left", [-400, -200, 500]), ("right", [-400, 200, 500])):
            assert backend.move_hand(arm, place, speed=2000)
            names = ARM_JOINTS[arm]
            motors = [pib.channel(name).position / 100 for name in names]
            model = [-a if name == "shoulder_vertical_right" else a for name, a in zip(names, motors)]
            assert forward_kinematics(arm, model) == pytest.approx(place, abs=8)
            assert backend.get_hand_position(arm) == pytest.approx(place, abs=8)
    finally:
        backend.disconnect()


@pytest.mark.parametrize("mode", ["direct", "ros"])
def test_the_first_move_of_the_hand_keeps_out_of_the_body(pib, mode):
    """Right after connecting: with motor_mode="ros", the robot must be asked where the arm is."""
    behind_pib = [84.9, 49.4, 52.4, 57.5, 17.5, 25.1]
    for name, angle in zip(ARM_JOINTS["left"], behind_pib):
        pib.move(name, 100 * angle)
        pib.channel(name).place(int(100 * angle))
    backend = program(pib, mode)
    try:
        with pytest.raises(ValueError, match="On the direct way .* through pib's body"):
            backend.move_hand("left", [-300, -100, 300], speed=2000)
    finally:
        backend.disconnect()


def test_a_robot_that_does_not_know_its_arm_gets_a_hint(pib, caplog):
    del pib.ros.services["/get_joint_position"]
    backend = program(pib, "ros")
    try:
        begin = time.monotonic()
        assert backend.move_hand("left", [-400, -200, 500], async_=True)
        asked = time.monotonic() - begin
        assert "cannot check whether the arm gets past pib's body" in caplog.text
        begin = time.monotonic()
        assert backend.move_hand("left", [-400, -200, 520], async_=True)
        assert time.monotonic() - begin < 0.8 * asked, "it knows its last target now"
    finally:
        backend.disconnect()


def test_a_drawing_turns_the_right_shoulder_of_this_robot(pib, robot):
    names = list(ARM_JOINTS["right"])
    trajectory = Trajectory(names, np.radians([[10, 20, 30, 40, 50, 6]]), coordinate_frame="model")
    assert robot.run_trajectory(trajectory, approach_speed=2000)
    assert [pib.channel(name).target for name in names] == [-1000, 2000, 3000, 4000, 5000, 600]
    by_hand = Trajectory(names, trajectory.waypoints)
    assert robot.run_trajectory(by_hand, approach_speed=2000)
    assert pib.channel(names[0]).target == 1000, "what a program writes goes to the motor"


def test_a_trajectory_may_name_joints_as_programs_do(pib, robot):
    """These names passed the check, but their columns were left out."""
    trajectory = Trajectory(["elbow_left", "wrist_left"], np.radians([[20, 30]]))
    trajectory.joint_names = ["ELBOW_LEFT", "turn_head"]
    assert robot.run_trajectory(trajectory, approach_speed=0)
    assert [pib.channel(name).target for name in ("elbow_left", "turn_head_motor")] == [2000, 3000]


def test_no_speed_is_so_small_that_it_means_full_speed(pib, robot):
    """The servo bricklets take a velocity of 0 for "no limit"."""
    robot.set_joint(ELBOW, 80, unit="deg", speed=0.001, async_=True)
    channel = pib.channel("elbow_left")
    assert wait_until(lambda: channel.target == 8000) and channel.velocity == 1
    robot.default_speed = 0.001
    assert robot.run_trajectory(Trajectory(["wrist_left"], [[0.5]]), approach_speed=0)
    assert pib.channel("wrist_left").velocity == 1


def test_a_robot_whose_shoulders_fit_the_model_is_not_turned(pib, caplog):
    pib.poses["Startup/Resting"]["shoulder_vertical_right"] = 7000
    backend = program(pib)
    try:
        assert "as in pib3's arm model" in backend.diagnose()
        assert backend.move_hand("right", [-400, 200, 500], speed=2000, async_=True)
        shoulder = solve_ik("right", [-400, 200, 500], start=[0] * 6).angles["shoulder_vertical_right"]
        assert pib.channel("shoulder_vertical_right").target == pytest.approx(100 * shoulder, abs=100)
    finally:
        backend.disconnect()


def test_without_a_rest_pose_the_directions_are_a_guess(pib, robot, caplog):
    pib.poses.clear()
    assert robot.move_hand("right", [-400, 200, 500], speed=2000, async_=True)
    assert "Watch the first movement" in caplog.text
    assert "unknown" in robot.diagnose()


def test_diagnose_names_the_joints_that_are_converted(pib, robot):
    assert "converted for shoulder_vertical_right" in robot.diagnose()


def test_reading_all_joints_takes_one_request_per_bricklet(pib, robot):
    pib.channel("elbow_left").place(1234)
    pib.brickd.requests.clear()
    joints = robot.get_joints(unit="deg")
    assert len(joints) == 26 and joints["elbow_left"] == pytest.approx(12.34)
    assert len(pib.brickd.requests) == 3


def test_joint_groups_work_everywhere(pib, robot):
    assert set(robot.get_joints("left_arm")) == {
        "shoulder_vertical_left", "shoulder_horizontal_left", "upper_arm_left_rotation",
        "elbow_left", "lower_arm_left_rotation", "wrist_left"}
    assert robot.set_motor_settings("head", velocity=7000)
    assert pib.settings["turn_head_motor"]["velocity"] == 7000
    assert pib.settings["tilt_forward_motor"]["velocity"] == 7000


def test_connecting_does_not_speed_up_another_programs_move(pib):
    """Two groups share a pib: one homes slowly while the other connects."""
    first = program(pib)
    first.set_joint(ELBOW, 40, unit="deg", speed=10, async_=True)
    channel = pib.channel("elbow_left")
    assert wait_until(lambda: channel.velocity == 1000)
    second = program(pib)
    try:
        second.get_joints()
        time.sleep(0.1)
        assert channel.velocity == 1000
        assert channel.speed <= 1000
    finally:
        second.disconnect()
        assert channel.velocity == 1000            # not its joint, not its business
        first.disconnect()


def test_the_servos_get_cerebras_speed_back_at_the_end(pib):
    """The robot's own programs do not set a speed with each move."""
    pib.channel("turn_head_motor").velocity = 1234         # someone else's business
    backend = program(pib)
    backend.set_joint(ELBOW, 5, unit="deg", speed=20)
    backend.set_joint(Joint.WRIST_LEFT, 60, unit="deg", speed=20, async_=True)
    assert wait_until(lambda: pib.channel("wrist_left").speed)
    backend.disconnect()
    elbow, wrist, head = (pib.channel(n) for n in ("elbow_left", "wrist_left", "turn_head_motor"))
    assert wait_until(lambda: (elbow.velocity, elbow.acceleration, elbow.deceleration)
                      == (16000, 10000, 5000))
    assert wrist.velocity == 2000                  # still moving: must not speed up
    assert head.velocity == 1234


def test_motor_settings_change_only_what_is_named(pib, robot):
    before = dict(pib.settings["elbow_left"])
    assert robot.set_motor_settings(ELBOW, velocity=8000)
    assert pib.settings["elbow_left"] == {**before, "velocity": 8000}
    assert robot.get_motor_settings(ELBOW)["elbow_left"]["velocity"] == 8000
    with pytest.raises(TypeError, match="Unknown motor setting"):
        robot.set_motor_settings(ELBOW, speed=8000)


def test_settings_nobody_can_read_are_not_overwritten_with_zeros(caplog):
    with FakeRobot(motor_table=None) as pib:
        backend = program(pib, "ros")
        before = dict(pib.settings["elbow_left"])
        assert backend.set_motor_settings(ELBOW, velocity=8000) is False
        assert pib.settings["elbow_left"] == before
        assert "use_defaults=True" in caplog.text
        assert backend.set_motor_settings(ELBOW, velocity=8000, use_defaults=True)
        assert pib.settings["elbow_left"]["velocity"] == 8000
        assert pib.settings["elbow_left"]["pulse_width_max"] == 2500
        backend.disconnect()


def test_ros_mode_waits_as_long_as_the_robot_needs(pib, ros_robot):
    pib.configure("elbow_left", velocity=6000, acceleration=20000, deceleration=20000)
    start = time.monotonic()
    assert ros_robot.set_joint(ELBOW, 40, unit="deg")
    channel = pib.channel("elbow_left")
    assert channel.position == pytest.approx(4000, abs=60)      # there, not on its way
    assert time.monotonic() - start < 1.6


def test_looking_for_the_bricklets_does_not_change_how_motors_move(pib, ros_robot):
    assert sorted(ros_robot.discover_servo_bricklets()) == sorted(pib.uids.values())
    assert not ros_robot.low_latency_available
    assert ros_robot.set_joint(ELBOW, 10, unit="deg", async_=True)
    assert pib.targets["elbow_left"] == 1000, "through ROS, as the program wants"


def test_positions_of_several_joints_in_one_message(pib, ros_robot):
    """One point per joint, as pib's nodes send them, or one point for all, as usual in ROS."""
    names = ["elbow_left", "wrist_left"]
    assert wait_until(lambda: pib.ros.subscribers("/joint_trajectory"))
    for points in ([[1000.0], [2000.0]], [[3000.0, 4000.0]]):
        pib.ros.publish("/joint_trajectory", {
            "joint_names": names, "points": [{"positions": p, "velocities": []} for p in points]})
        expected = [value / 100 for point in points for value in point]
        assert wait_until(lambda: list(ros_robot.get_joints(names, unit="deg", timeout=0).values())
                          == pytest.approx(expected))


def test_without_bricklets_the_motors_move_through_ros(caplog):
    with FakeRobot(bricklets=False) as pib:
        backend = program(pib)
        assert not backend.low_latency_available
        assert "Falling back to ROS" in caplog.text
        assert backend.set_joint(ELBOW, 10, unit="deg", async_=True)
        assert pib.targets["elbow_left"] == 1000
        backend.stop()
        assert "finishes" in caplog.text                   # says what the stop cannot do
        backend.disconnect()


# ==================== emergency stop ====================


def test_stop_freezes_a_running_move_at_once(pib, robot):
    robot.set_joint(ELBOW, 90, unit="deg", async_=True)
    channel = pib.channel("elbow_left")
    assert wait_until(lambda: channel.position > 1000)

    robot.stop(reason="test")
    assert wait_until(lambda: channel.speed == 0 and channel.position == channel.target,
                      timeout=0.1)
    held = channel.position
    time.sleep(0.2)

    assert channel.position == channel.target == held < 4000
    with pytest.raises(EmergencyStopError):
        robot.set_joint(ELBOW, 0)
    robot.resume()
    assert robot.set_joint(ELBOW, held / 100 + 1, unit="deg")


def test_going_on_right_after_a_stop(pib, robot):
    """The robot sends a program's own stop message back; that must not stop it again."""
    other = program(pib)
    try:
        robot.set_joint(ELBOW, 5, unit="deg", speed=2000)
        robot.stop()
        robot.resume()
        assert wait_until(lambda: other.stopped), "everybody else stays stopped"
        time.sleep(0.1)
        assert not robot.stopped
        assert robot.set_joint(ELBOW, 10, unit="deg", speed=2000)
        other.stop()                                    # a stop of its own still counts
        other.resume()
        other.stop("somebody else")
        assert wait_until(lambda: robot.stopped) and "somebody else" in robot.stop_reason
    finally:
        other.disconnect()


def test_stop_reaches_every_program_on_the_robot(pib, robot):
    other = program(pib)
    observer = program(pib)
    try:
        other.set_joint(Joint.WRIST_LEFT, 90, unit="deg", async_=True)
        assert wait_until(lambda: pib.channel("wrist_left").position > 200)

        robot.set_joint(ELBOW, 5, unit="deg", async_=True)
        robot.stop(reason="Space key")

        assert wait_until(lambda: other.stopped and observer.stopped)
        assert "Space key" in other.stop_reason
        channel = pib.channel("wrist_left")
        assert wait_until(lambda: channel.speed == 0) and channel.target < 9000
    finally:
        other.disconnect()
        observer.disconnect()


def test_stop_interrupts_a_command_that_waits_for_the_robot(pib, ros_robot):
    pib.ros.services["/apply_joint_trajectory"] = lambda args: time.sleep(3) or {}
    results = []
    mover = threading.Thread(target=lambda: results.append(ros_robot.set_joint(ELBOW, 10)))
    mover.start()
    assert wait_until(lambda: pib.ros.calls)
    start = time.monotonic()
    ros_robot.stop()
    mover.join(1)
    assert results == [False] and time.monotonic() - start < 0.5


def test_the_teachers_tool_freezes_and_latches(pib, robot):
    robot.set_joint(ELBOW, 90, unit="deg", speed=100, async_=True)
    channel = pib.channel("elbow_left")
    assert wait_until(lambda: channel.position > 500)

    assert freeze_robot_servos(pib.host, pib.tinkerforge_port, discovery_time=0.3) >= 1
    assert channel.speed == 0 and channel.target < 9000
    # Its ramp is the student's again, or later moves would stop with a jerk.
    assert wait_until(lambda: (channel.velocity, channel.deceleration) == (10000, 15000))

    assert broadcast_stop(pib.host, pib.port, source="teacher")
    assert wait_until(lambda: robot.stopped) and "teacher" in robot.stop_reason


def test_relaxing_switches_every_servo_off(pib):
    assert pib.channel("elbow_left").enabled
    assert freeze_robot_servos(pib.host, pib.tinkerforge_port, relax=True,
                               discovery_time=0.3) == 30
    assert not pib.channel("elbow_left").enabled


# ==================== sound ====================


def test_long_audio_reaches_the_robot_in_pieces(pib, robot):
    """rosbridge cuts the connection at 10 MB: half a minute of sound."""
    robot._robot_audio_player = None
    audio = (3000 * np.sin(np.arange(40 * 8000) / 20)).astype(np.int16)      # 40 s
    assert robot.play_audio(audio, sample_rate=8000, block=False)
    robot._robot_audio_player._hurry.set()                                   # do not wait
    assert wait_until(lambda: sum(s for _, s in pib.audio.heard) > 39.9, timeout=15)
    assert sum(s for _, s in pib.audio.heard) == pytest.approx(40, abs=0.01)
    assert max(s for _, s in pib.audio.heard) <= 5.0 and robot.is_connected


def test_stop_audio_silences_the_robot(pib, robot):
    robot.play_audio(np.ones(30 * 16000, dtype=np.int16), block=False)
    assert wait_until(lambda: pib.audio.heard)
    robot.stop_audio()
    heard = len(pib.audio.heard)
    time.sleep(0.5)
    assert len(pib.audio.heard) == heard and heard <= 2


def test_a_sound_after_a_stop_waits_for_the_piece_that_plays(pib, robot):
    """The robot cannot break off a piece, so the next sound begins only after it."""
    pib.audio.speed = 1.0
    robot.play_audio(np.ones(2 * 16000, dtype=np.int16), block=False)
    assert wait_until(lambda: robot._robot_audio_player and robot._robot_audio_player._ends)
    start = time.monotonic()
    robot.stop_audio()
    robot.stop_audio()                                     # twice changes nothing
    assert robot.play_audio(np.ones(1600, dtype=np.int16)) is True
    assert 1.5 < time.monotonic() - start < 4
    assert wait_until(lambda: len(pib.audio.heard) == 2 and pib.audio.silent, timeout=2.0)


def test_blocking_audio_can_be_stopped_from_another_thread(pib, robot):
    threading.Timer(0.3, robot.stop_audio).start()
    start = time.monotonic()
    assert robot.play_audio(np.ones(20 * 16000, dtype=np.int16)) is False
    assert time.monotonic() - start < 10


def test_audio_can_be_stopped_while_it_is_prepared(pib, robot, monkeypatch):
    """The stop came to nothing then, and the sound was played to its end."""
    prepare = audio_module.resample_audio

    def interrupted(*args):
        robot.stop_audio()
        return prepare(*args)

    monkeypatch.setattr(audio_module, "resample_audio", interrupted)
    assert robot.play_audio(np.ones(20 * 16000, dtype=np.int16)) is False
    assert not pib.audio.heard


def test_a_long_speech_is_heard_once(pib, robot):
    """rosbridge used to give up after 5 s; pib3 then said it all again."""
    pib.ros.service_timeout = 0.2
    pib.audio.speed = 10.0
    text = "Guten Tag. Ich bin pib und stehe hier im Foyer der Schule."
    assert robot.speak(text) is True
    assert [s for _, s in pib.audio.heard] == [
        "Guten Tag.", "Ich bin pib und stehe hier im Foyer der Schule."]
    (request,) = pib.audio.speech
    assert request["language"] == "de" and request["join"] is True


def test_texts_are_spoken_in_order_without_blocking(pib, robot):
    start = time.monotonic()
    for text in ("Eins.", "Zwei.", "Drei."):
        assert robot.speak(text, block=False)
    assert time.monotonic() - start < 0.1
    assert wait_until(lambda: len(pib.audio.heard) == 3)
    assert [text for _, text in pib.audio.heard] == ["Eins.", "Zwei.", "Drei."]


def test_a_program_that_ends_still_says_its_last_words(pib):
    with program(pib) as backend:
        backend.speak("Auf Wiedersehen.", block=False)
    assert wait_until(lambda: pib.audio.heard == [("speech", "Auf Wiedersehen.")])


def test_a_program_that_crashes_does_not_go_on_talking(pib):
    pib.audio.synthesis_time = 1.0                  # the robot prepares for seconds
    start = time.monotonic()
    with pytest.raises(ZeroDivisionError), program(pib) as backend:
        for number in range(5):
            backend.speak(f"Satz {number}. " * 4, block=False)
        backend.play_audio(np.zeros(44100 * 20, np.int16), 44100, block=False)
        time.sleep(0.2)
        1 / 0
    assert time.monotonic() - start < 2.5
    assert len(pib.audio.speech) == 1


def test_stop_audio_ends_a_text_the_robot_still_prepares(pib, robot):
    """It prepares sentence by sentence, so clearing its queue once is not enough."""
    pib.audio.speed, pib.audio.synthesis_time = 1.0, 0.1
    robot.speak("Das ist der erste Satz. " * 8, block=False)             # 13 s
    assert wait_until(lambda: pib.audio.heard)
    robot.stop_audio()
    assert wait_until(lambda: pib.audio.silent, timeout=3)

    robot.speak("Und weiter.")                             # and it can speak again
    assert pib.audio.heard[-1] == ("speech", "Und weiter.")


def test_the_robots_voice_can_be_chosen(pib, robot):
    assert robot.speak("Hello.", language="en", voice="M2")
    assert pib.audio.speech[-1]["gender"] == "M2" and pib.audio.speech[-1]["language"] == "en"


def test_the_volume_is_that_of_the_robot(pib, robot, caplog):
    assert robot.set_volume(42.4) is True and pib.audio.volume == 42
    with pytest.raises(ValueError, match="from 0 to 100"):
        robot.set_volume(200)
    pib.ros.services["/set_volume"] = lambda _args: {"successful": False}
    assert robot.set_volume(10) is False and "could not change its volume" in caplog.text
    with pytest.raises(ConnectionError, match="connect"):
        RealRobotBackend().set_volume(50)


def test_without_the_robots_voice_piper_speaks(monkeypatch):
    with FakeRobot(audio=False) as pib:
        backend = program(pib)
        spoken = []
        monkeypatch.setattr(backend, "_speak_with_piper",
                            lambda text, output, voice, language: spoken.append((text, language)) or True)
        assert backend.speak("Hallo.") is True and spoken == [("Hallo.", "de")]
        assert backend.speak("Hallo.", use_robot_tts=True) is False and len(spoken) == 1
        # An English text must not be read by a German voice.
        assert backend.speak("Hello.", language="en") and spoken[-1] == ("Hello.", "en")
        backend.disconnect()


def test_recording_has_the_length_asked_for(pib, robot):
    audio = robot.record_audio(2.0)
    assert audio.dtype == np.int16 and len(audio) == 32000
    assert list(audio[:3]) == [0, 1, 2]                    # nothing missing at the start
    assert len(robot.record_audio(1.0, sample_rate=8000)) == 8000
    assert wait_until(lambda: pib.ros.subscribers("/audio_stream") == 0)


def test_a_microphone_with_another_rate_is_converted(pib, robot):
    pib.microphone.rate = 48000
    assert robot.get_mic_configuration()["sample_rate"] == 48000
    assert len(robot.record_audio(1.0)) == 16000


def test_recording_without_a_microphone_says_so(caplog):
    with FakeRobot(audio=False) as pib:
        backend = program(pib)
        backend._recorder().START_TIMEOUT = 0.2
        assert backend.record_audio(1.0) is None
        assert "sends no sound" in caplog.text
        backend.disconnect()


# ==================== tools ====================


def test_diagnose_from_the_command_line(pib, capsys):
    from pib3.tools.diagnose import main

    assert main(["--host", pib.host, "--port", str(pib.port)]) == 0
    assert "pib3 diagnose" in capsys.readouterr().out
    assert main(["--host", pib.host, "--port", "1"]) == 1
    assert "Cannot reach the robot" in capsys.readouterr().out


def test_list_topics_prints_the_robots_topics(pib, capsys):
    from pib3.tools import list_topics
    assert list_topics.main(["--host", pib.host, "--port", str(pib.port), "-f", "imu"]) == 0
    out = capsys.readouterr().out
    assert "/imu" in out and "sensor_msgs/msg/Imu" in out and "/camera_topic" not in out
    assert list_topics.main(["--host", pib.host, "--port", "1"]) == 1


def test_a_connection_can_be_used_on_its_own(pib):
    ros = RosConnection(pib.host, pib.port)
    ros.open()
    ros.publish("/hello", "std_msgs/msg/String", {"data": "Hallo"})
    assert wait_until(lambda: pib.ros.published == [("/hello", {"data": "Hallo"})])
    ros.close()
    ros.close()
    with pytest.raises(ConnectionError):
        ros.call("/x")


def test_nothing_listens_on_the_wrong_interface():
    """The stand-in must not open ports to the network."""
    with FakeRobot() as pib:
        addresses = {pib.ros._server._listener.getsockname()[0],
                     pib.brickd._server._listener.getsockname()[0],
                     pib._api.server_address[0]}
        assert addresses == {"127.0.0.1"}
        assert socket.gethostbyname("localhost") == "127.0.0.1"
        logging.getLogger(__name__).debug("checked %s", addresses)
