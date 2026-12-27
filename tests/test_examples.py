"""Every example program runs.

The examples are what people copy, so a broken one costs a class an hour. Those
for the real robot run here as they are, against ``FakeRobot``; those for
Webots run on the simulated controller of ``fake_webots``. No window opens and
nothing makes a sound.
"""

import re
import runpy
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np
import pytest

import pib3
from pib3 import LowLatencyConfig
from pib3.backends.hints import reset_hints

from .fake_robot import FakeRobot
from .fake_webots import controller_module
from .test_audio import sound  # noqa: F401 (a fixture: a sound card that is silent)

EXAMPLES = Path(__file__).parent.parent / "examples"


@pytest.fixture
def pib(monkeypatch, tmp_path):
    """A robot with a camera, and ``pib3.Robot`` that finds it."""
    reset_hints()
    monkeypatch.chdir(tmp_path)                  # the examples write files
    for name in ("imshow", "destroyAllWindows"):
        monkeypatch.setattr(cv2, name, lambda *args: None)
    monkeypatch.setattr(cv2, "waitKey", lambda *args: -1)
    with FakeRobot(camera=True) as robot:
        ports = LowLatencyConfig(tinkerforge_port=robot.tinkerforge_port, api_port=robot.api_port)

        def connect(host=None, port=9090, **options):
            return real(host=robot.host, port=robot.port, low_latency=ports, estop_keys=False,
                        stop_button=False, **options)

        real = pib3.Robot
        monkeypatch.setattr(pib3, "Robot", connect)
        yield robot


def run(monkeypatch, name, *arguments):
    monkeypatch.setattr(sys, "argv", [name, *arguments])
    return runpy.run_path(str(EXAMPLES / name), run_name="__main__")


def test_the_list_of_examples_is_complete():
    text = (EXAMPLES / "README.md").read_text(encoding="utf-8")
    assert set(re.findall(r"\]\((\w+\.py)\)", text)) == {file.name for file in EXAMPLES.glob("*.py")}


@pytest.mark.parametrize("demo, head", [
    ("read", []),                                # moves nothing
    ("move", [3600, -3600, 0]),                  # 70 % is right (positive), 30 % left
    ("pose", [2700, 0]),
    ("wave", []),
])
def test_basic_joint_control(pib, monkeypatch, capsys, demo, head):
    run(monkeypatch, "basic_joint_control.py", "--demo", demo)
    out = capsys.readouterr().out
    assert pib.channel("turn_head_motor").targets == head
    assert "did not get there" not in out
    assert demo != "read" or "all joints: 26" in out


def test_camera_ai_and_imu(pib, monkeypatch, capsys):
    for demo in ("camera", "ai", "imu"):
        run(monkeypatch, "camera_ai_imu_example.py", "--demo", demo, "--duration", "1.2")
    out = capsys.readouterr().out
    assert Path("camera.jpg").stat().st_size > 500
    assert "person (90%) at x=0.79" in out                       # 20 degrees to the right
    assert "9.81 m/s²" in out
    assert not any(pib.camera.owners.values())                   # every model released


def test_the_head_follows_a_person(pib, monkeypatch, capsys):
    """The loop turns the right way, settles, and does not swing."""
    pib.camera.person = -30.0
    heads, main = [], None
    real_sleep = time.sleep

    def watch():
        while main is None or main.is_alive():
            heads.append(pib.head())
            real_sleep(0.05)

    main = threading.Thread(target=run, args=(
        monkeypatch, "camera_ai_imu_example.py", "--demo", "tracking", "--duration", "6"))
    main.start()
    watch()
    furthest = min(heads)
    assert -33.0 < furthest < -26.0, f"the head got to {furthest} degrees"
    assert pib.head() == pytest.approx(0.0, abs=1.0)             # and back at the end


def test_model_demo(pib, monkeypatch, capsys):
    run(monkeypatch, "model_switching_demo.py", "--duration", "0.6")
    out = capsys.readouterr().out
    assert "nose at" in out and "hand, index" in out and "FAILED" not in out
    assert not any(pib.camera.owners.values())


def test_model_monitor(pib, monkeypatch, capsys):
    pib.camera.owners[pib3.AIModel.HAND.value].add("somebody")
    run(monkeypatch, "monitor_ai_model.py", "--seconds", "1.5")
    assert "running" in capsys.readouterr().out


def test_trajectory_playback(pib, monkeypatch, capsys):
    run(monkeypatch, "trajectory_playback.py", "--play", "--rate", "60")     # no file: the head
    assert "80 of 80" in capsys.readouterr().out

    picture = np.full((200, 200), 255, np.uint8)
    cv2.circle(picture, (100, 100), 40, 0, 3)
    cv2.imwrite("circle.png", picture)
    run(monkeypatch, "trajectory_playback.py", "circle.png")
    out = capsys.readouterr().out
    assert "1 strokes. circle_preview.png" in out and "saved as circle.json" in out
    assert "22 cm in front of pib and 44 cm to its left, 56 cm above" in out
    preview = cv2.imread("circle_preview.png", cv2.IMREAD_GRAYSCALE)
    assert preview.min() == 0 and preview.mean() > 200
    run(monkeypatch, "trajectory_playback.py", "circle.json", "--play", "--rate", "100")
    assert "Done." in capsys.readouterr().out


def test_hand_positions(pib, monkeypatch, capsys):
    run(monkeypatch, "hand_positions.py", "left", "-350", "-200", "400")            # needs no robot
    out = capsys.readouterr().out
    assert "Within reach" in out and "elbow_left" in out
    assert not pib.channel("elbow_left").targets
    run(monkeypatch, "hand_positions.py", "left", "-900", "-200", "400")
    assert "cannot get there: out of the left arm's reach" in capsys.readouterr().out

    run(monkeypatch, "hand_positions.py", "right", "-350", "200", "400", "--move", "--speed", "400")
    assert "right index_finger: x  -350   y   200   z   400 mm" in capsys.readouterr().out
    run(monkeypatch, "hand_positions.py")
    assert "right index finger: x  -350   y   200   z   400 mm" in capsys.readouterr().out
    with pytest.raises(SystemExit):
        run(monkeypatch, "hand_positions.py", "left", "-350")


def test_scan_and_draw(pib, monkeypatch, capsys):
    pib.camera.person = -60.0                    # in view at the start already
    real = pib3.backends.base.RobotBackend.sleep
    monkeypatch.setattr(pib3.backends.base.RobotBackend, "sleep",
                        lambda self, seconds: real(self, seconds / 4))
    run(monkeypatch, "scan_and_draw.py", "--no-draw")
    assert "person: 90%" in capsys.readouterr().out


def test_imu_visualization(pib, monkeypatch, capsys):
    pytest.importorskip("matplotlib").use("Agg")
    run(monkeypatch, "imu_visualization.py", "--duration", "0.6")
    assert "gravity" in capsys.readouterr().out



def test_audio_on_this_computer(sound, monkeypatch, capsys):       # noqa: F811
    for demo in ("tone", "record"):
        with pytest.raises(SystemExit) as end:
            run(monkeypatch, "audio_play_speak_and_record.py", "--demo", demo, "--seconds", "0.5")
        assert end.value.code == 0
    assert len(sound.played) == 2 and "loudest 999" in capsys.readouterr().out


def test_audio_on_the_robot(pib, monkeypatch, capsys):
    for demo in ("tone", "speak", "record"):
        with pytest.raises(SystemExit) as end:
            run(monkeypatch, "audio_play_speak_and_record.py", "--on", "robot", "--demo", demo,
                "--seconds", "0.5")
        assert end.value.code == 0, capsys.readouterr().out
    assert [kind for kind, _ in pib.audio.heard].count("speech") == 1
    assert ("speech", "Hallo von pib3") in pib.audio.heard


# ==================== Webots ====================


@pytest.fixture
def world(monkeypatch, tmp_path):
    """The ``controller`` module; ``world(steps)`` ends the program after that many."""
    reset_hints()
    module = controller_module()
    monkeypatch.setitem(sys.modules, "controller", module)
    monkeypatch.chdir(tmp_path)
    real = pib3.Webots
    monkeypatch.setattr(pib3, "Webots", lambda: real(stop_button=False, estop_keys=False))

    def quit_after(steps):
        init = module.Robot.__init__

        def patched(self):
            init(self)
            self.quits_after = steps
        monkeypatch.setattr(module.Robot, "__init__", patched)
    return quit_after


def test_webots_camera_view(world, monkeypatch, capsys):
    world(600)
    run(monkeypatch, "webots_camera_view.py")
    out = capsys.readouterr().out
    assert Path("view.png").exists()
    # The ball is 20 degrees to the right: the head ends there.
    last = [line for line in out.splitlines() if line.startswith("ball:")][-1]
    assert float(last.split("head=")[1].split()[0]) == pytest.approx(50 + 20 / 1.8, abs=1.0)


def test_webots_controller_template(world, monkeypatch, capsys):
    world(300)
    run(monkeypatch, "webots_my_controller_template.py")
    assert "ball at x=0.84" in capsys.readouterr().out


def test_webots_drawing_controller(world, monkeypatch, capsys, tmp_path):
    picture = np.full((200, 200), 255, np.uint8)
    cv2.circle(picture, (100, 100), 40, 0, 3)
    cv2.imwrite(str(tmp_path / "drawing.png"), picture)
    copy = tmp_path / "webots_drawing_controller.py"             # as in a Webots project
    copy.write_text((EXAMPLES / copy.name).read_text(encoding="utf-8"), encoding="utf-8")
    monkeypatch.setattr(sys, "argv", [copy.name])
    runpy.run_path(str(copy), run_name="__main__")
    assert "Done." in capsys.readouterr().out
    assert (tmp_path / "drawing.json").exists()
