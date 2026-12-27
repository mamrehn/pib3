"""Webots' ``controller`` module without Webots.

The robot has the motors of pib3's ``pib.proto``, with their limits. They
follow Webots' position control: towards the target at
``min(P * error, velocity)``.
"""

import math
import re
from pathlib import Path
from types import SimpleNamespace

import pib3

PROTO = Path(pib3.__file__).parent / "resources" / "pib.proto"
TIMESTEP = 32


class Sensor:
    def __init__(self, value=0.0):
        self.value = value
        self.enabled = False

    def enable(self, period):
        self.enabled = True

    def getValue(self):
        return self.value


class Motor:
    P = 10.0

    def __init__(self, lo=-3.0, hi=3.0, vmax=20.0, start=0.0, stuck=False):
        self.lo, self.hi, self.vmax = lo, hi, vmax
        self.sensor = Sensor(start)
        self.target, self.velocity = start, vmax
        self.stuck = stuck               # the joint does not follow
        self.trace = []

    def getMinPosition(self):
        return self.lo

    def getMaxPosition(self):
        return self.hi

    def getMaxVelocity(self):
        return self.vmax

    def setVelocity(self, velocity):
        self.velocity = velocity

    def setPosition(self, position):
        self.target = position

    def getPositionSensor(self):
        return self.sensor

    def advance(self, dt):
        if self.stuck:
            return
        error = self.target - self.sensor.value
        speed = min(self.P * abs(error), self.velocity)
        self.sensor.value += math.copysign(min(speed * dt, abs(error)), error)
        self.trace.append(self.sensor.value)


class Camera:
    """The camera in the head.

    It renders one grey image per time step, whose brightness counts the
    steps, and recognizes one ball in the direction ``ball`` (degrees,
    positive: to the robot's right).
    """

    WIDTH, HEIGHT = 64, 36
    FIELD_OF_VIEW = 56.0                 # degrees, measured in Webots

    def __init__(self, robot):
        self.robot = robot
        self.enabled_at = None
        self.recognizes_since = None
        self.ball = 20.0

    def enable(self, period):
        self.enabled_at = self.robot.steps

    def disable(self):
        self.enabled_at = None

    def getWidth(self):
        return self.WIDTH

    def getHeight(self):
        return self.HEIGHT

    def getImage(self):
        if self.enabled_at is None or self.robot.steps == self.enabled_at:
            raise ValueError("NULL pointer access")      # as Webots before its first image
        return bytes([self.robot.steps % 256]) * (self.WIDTH * self.HEIGHT * 4)

    def hasRecognition(self):
        return True

    def recognitionEnable(self, period):
        self.recognizes_since = self.robot.steps

    def recognitionDisable(self):
        self.recognizes_since = None

    def getRecognitionObjects(self):
        if self.recognizes_since in (None, self.robot.steps):
            return []                                    # as Webots until the next step
        head = math.degrees(self.robot.devices["head_horizontal"].sensor.value)
        x = 0.5 + (self.ball - head) / self.FIELD_OF_VIEW
        if not 0.0 <= x <= 1.0:
            return []
        return [SimpleNamespace(getPositionOnImage=lambda: (x * self.WIDTH, self.HEIGHT / 2),
                                getSizeOnImage=lambda: (6, 6), getModel=lambda: "ball")]


class Field:
    def __init__(self, value):
        self.value = value

    def getSFVec3f(self):
        return list(self.value)

    def setSFVec3f(self, value):
        self.value = list(value)


class Button:
    """One of the two ``Notaus`` nodes of a world, with the fields of its PROTO."""

    def __init__(self, number, z):
        self.number = number
        self.fields = {"translation": Field([-0.85, 0.95, z]), "aus": Field([0, 0, 0]),
                       "scharf": Field([0, 0, -10]), "gestoppt": Field([0, 0, -10])}

    def getId(self):
        return self.number

    def getField(self, name):
        return self.fields.get(name)

    @property
    def stands(self):
        return self.fields["translation"].value[2] == 0

    @property
    def look(self):
        look, = [name for name in ("aus", "scharf", "gestoppt") if self.fields[name].value[2] == 0]
        return look


class Keyboard:
    def __init__(self):
        self.queue = []
        self.enabled_with = None

    def enable(self, period):
        self.enabled_with = period

    def disable(self):
        self.enabled_with = None

    def getKey(self):
        return self.queue.pop(0) if self.queue else -1


def proto_motors():
    """The motors pib.proto declares: name -> (minimum, maximum) in radians."""
    text = re.sub(r"#.*", "", PROTO.read_text(encoding="utf-8"))
    return {name: (float(lo), float(hi)) for name, lo, hi in re.findall(
        r'RotationalMotor\s*\{\s*name "([^"]+)".*?minPosition (\S+)\s+maxPosition (\S+)',
        text, re.S)}


def controller_module(start=None, buttons=False, supervisor=True):
    """A fresh ``controller`` module, as each Webots program gets one.

    Args:
        start: Angles (radians) of motors that are not at zero when the
            program starts, as in a world saved after the robot had moved.
        buttons: The world has the emergency-stop button to click.
        supervisor: The world file says ``supervisor TRUE``.
    """
    class Robot:
        created = None

        def __init__(self):
            if Robot.created:                # Webots prints an error and leaves
                return                       # an object without devices
            Robot.created = self
            self.motors = [Motor(lo, hi, start=(start or {}).get(name, 0.0))
                           for name, (lo, hi) in proto_motors().items()]
            self.devices = dict(zip(proto_motors(), self.motors))
            self.devices["camera"] = Camera(self)
            self.keyboard = Keyboard()
            self.steps = 0
            self.quits_after = None          # steps until Webots ends the program

        def getBasicTimeStep(self):
            return float(TIMESTEP)

        def getDevice(self, name):
            return self.devices.get(name)

        def getKeyboard(self):
            return self.keyboard

        def getTime(self):
            return self.steps * TIMESTEP / 1000.0

        def step(self, ms):
            if self.quits_after is not None and self.steps >= self.quits_after:
                return -1
            assert ms % TIMESTEP == 0
            for _ in range(int(ms) // TIMESTEP):
                self.steps += 1
                for motor in self.motors:
                    motor.advance(TIMESTEP / 1000.0)
            return 0

    class Supervisor(Robot):
        def __init__(self):
            super().__init__()
            self.selected = None
            self.buttons = {"NOTAUS": Button(7, 0), "NOTAUS_2": Button(8, -10)} if buttons else {}

        def getSupervisor(self):
            return supervisor

        def getFromDef(self, name):
            return self.buttons.get(name)

        def getSelected(self):
            return self.selected

        def click(self):
            """What Webots does on a click on the button that stands there."""
            self.selected, = [b for b in self.buttons.values() if b.stands]

    return SimpleNamespace(Robot=Robot, Supervisor=Supervisor)
