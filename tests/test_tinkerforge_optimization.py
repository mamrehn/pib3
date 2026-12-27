"""Direct motor control: what goes to the servo bricklets, and how often.

Runs the real ``tinkerforge`` package against the bricklets of ``FakeRobot``.
"""

import pytest

from pib3 import Joint, LowLatencyConfig
from pib3.backends.robot import RealRobotBackend

from .fake_robot import FakeRobot, wait_until

SET_ENABLE, SET_MOTION_CONFIGURATION = 2, 8


@pytest.fixture
def pib():
    with FakeRobot() as robot:
        yield robot


@pytest.fixture
def robot(pib):
    backend = RealRobotBackend(
        host=pib.host, port=pib.port, estop_keys=False, stop_button=False,
        low_latency=LowLatencyConfig(tinkerforge_port=pib.tinkerforge_port, api_port=pib.api_port))
    backend.connect()
    yield backend
    backend.disconnect()


def count(pib, function):
    return sum(1 for _uid, called in pib.brickd.requests if called == function)


def test_configuration_expansion(pib, robot):
    """configure_servo_channel() also sets the period and the degree range."""
    channel = pib.channel("elbow_left")
    assert robot.configure_servo_channel("elbow_left", period=20000, velocity=4000,
                                         degree_min=-10000, degree_max=10000)
    assert wait_until(lambda: channel.period == 20000)
    assert wait_until(lambda: channel.velocity == 4000)
    assert channel.degree == (-10000, 10000) and channel.pulse_width == (700, 2500)
    assert robot.configure_servo_channel("no_such_motor") is False


def test_enable_caching(pib, robot):
    """A channel is switched on once and gets its speed once, not with every command."""
    for position in range(10):
        robot.set_joint(Joint.ELBOW_LEFT, position, unit="deg", async_=True)
    assert wait_until(lambda: len(pib.channel("elbow_left").targets) == 10)
    assert count(pib, SET_ENABLE) == 1
    assert count(pib, SET_MOTION_CONFIGURATION) == 1


def test_cache_clearing(pib, robot):
    """After a reconnect the servos are switched on again: the robot may have restarted."""
    channel = pib.channel("elbow_left")
    robot.set_joint(Joint.ELBOW_LEFT, 1, unit="deg", async_=True)
    assert wait_until(lambda: channel.targets)
    robot.disconnect()
    channel.enabled = False
    robot.connect()
    robot.set_joint(Joint.ELBOW_LEFT, 2, unit="deg", async_=True)
    assert wait_until(lambda: channel.enabled)
