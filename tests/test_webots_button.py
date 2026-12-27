"""The emergency-stop button in the Webots world, without Webots."""

import sys
import threading

import pytest

from pib3 import EmergencyStopError, Joint
from pib3.backends.webots import WebotsBackend
from pib3.backends.webots_button import WorldStopButton
from pib3.safety import StopButton

from .fake_webots import controller_module


@pytest.fixture
def windows(monkeypatch):
    """STOP windows that would have opened."""
    opened = []
    monkeypatch.setattr(StopButton, "start",
                        lambda self, timeout=8.0, wait=True: opened.append(self) or True)
    monkeypatch.setattr(StopButton, "close", lambda self: None)
    return opened


def world(monkeypatch, **options):
    module = controller_module(**{"buttons": True, **options})
    monkeypatch.setitem(sys.modules, "controller", module)
    return module


def start(**options):
    sim = WebotsBackend(**options)
    sim.connect()
    return sim


def standing(sim):
    button, = [b for b in sim._robot.buttons.values() if b.stands]
    return button


def test_a_click_stops_the_robot_and_no_window_opens(monkeypatch, windows, caplog):
    world(monkeypatch)
    sim = start()
    assert standing(sim).look == "aus"                    # nothing to stop yet
    sim.set_joint(Joint.TURN_HEAD, 100, async_=True)
    assert standing(sim).look == "scharf" and not windows
    assert "the red button next to the robot in the 3D view" in caplog.text
    sim.step()
    assert not sim.stopped
    sim._robot.click()
    sim.step()
    assert sim.stopped and sim.stop_reason == "STOP button"
    assert standing(sim).look == "gestoppt"
    with pytest.raises(EmergencyStopError):
        sim.set_joint(Joint.TURN_HEAD, 0)
    sim.disconnect()
    assert standing(sim).look == "gestoppt"               # still says why nothing moves


def test_every_further_click_counts(monkeypatch, windows):
    # Webots keeps the button selected, so a second click on it is no news.
    world(monkeypatch)
    sim = start()
    sim.set_joint(Joint.TURN_HEAD, 60, async_=True)
    for _ in range(4):
        sim._robot.click()
        sim.step()
        assert sim.stopped
        sim.resume()
        sim.step()
        assert not sim.stopped and standing(sim).look == "scharf"


def test_a_click_before_the_program_moves_does_not_stop_it(monkeypatch, windows):
    # The selection survives a reset of the simulation.
    world(monkeypatch)
    sim = start()
    sim._robot.click()
    assert sim.set_joint(Joint.TURN_HEAD, 60)
    sim._robot.click()
    sim.step()
    assert sim.stopped


def test_the_button_shows_a_stop_with_the_space_key(monkeypatch, windows):
    world(monkeypatch)
    sim = start()
    sim.set_joint(Joint.TURN_HEAD, 60, async_=True)
    sim._robot.keyboard.queue.append(32)
    sim.step()
    assert sim.stop_reason == "Space key" and standing(sim).look == "gestoppt"


def test_a_stop_from_another_thread_shows_on_the_next_step(monkeypatch, windows):
    world(monkeypatch)
    sim = start()
    sim.set_joint(Joint.TURN_HEAD, 60, async_=True)
    for call, look in ((sim.stop, "gestoppt"), (sim.resume, "scharf")):
        before = standing(sim).look
        thread = threading.Thread(target=call)
        thread.start()
        thread.join()
        assert standing(sim).look == before               # Webots' API is not thread-safe
        sim.step()
        assert standing(sim).look == look


def test_the_button_goes_dark_when_the_program_ends(monkeypatch, windows):
    world(monkeypatch)
    sim = start()
    sim.set_joint(Joint.TURN_HEAD, 60)
    sim.disconnect()
    assert standing(sim).look == "aus"


@pytest.mark.parametrize("options", [{"buttons": False}, {"supervisor": False}])
def test_a_world_without_a_usable_button_gets_the_window(monkeypatch, windows, options):
    world(monkeypatch, **options)
    sim = start()
    sim.set_joint(Joint.TURN_HEAD, 60, async_=True)
    assert len(windows) == 1
    sim.step()
    assert not sim.stopped


def test_the_programs_own_robot_gets_the_window(monkeypatch, windows):
    module = world(monkeypatch)
    module.Robot()
    sim = start()
    sim.set_joint(Joint.TURN_HEAD, 60, async_=True)
    assert len(windows) == 1


def test_a_robot_class_of_the_course_is_kept(monkeypatch, windows):
    module = world(monkeypatch)

    class Stage(module.Supervisor):
        pass

    module.Robot = Stage
    sim = start()
    assert type(sim._robot) is Stage
    assert WorldStopButton.find(sim._robot) is not None


def test_no_button_when_switched_off(monkeypatch, windows):
    world(monkeypatch)
    sim = start(stop_button=False)
    sim.set_joint(Joint.TURN_HEAD, 60, async_=True)
    assert standing(sim).look == "aus" and not windows
