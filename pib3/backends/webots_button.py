"""The emergency-stop button that stands in a Webots world.

A world that has the nodes ``DEF NOTAUS`` and ``DEF NOTAUS_2`` gets a real button
instead of the STOP window: a click on it in the 3D view stops the robot, and it
shows whether the stop is armed. The robot has to be a supervisor
(``supervisor TRUE``).

A click is noticed by the selection: Webots selects the object under the mouse,
and that stays until the next step, however slow the simulation is. The mouse
device only tells what happens at the moment of the step and misses most short
clicks. But the selection cannot be cleared, it even survives a reset, and a
second click on a selected object changes nothing. So the button exists twice,
one of them under the floor: the one that is not selected comes up.

Both are PROTOs with a Solid as root and one SFVec3f field per look (``LOOKS``),
the place of the parts that make this look: at the origin, or under the floor.
pib3 only moves things. It never adds, removes or regenerates a node: Webots
R2025a selects a node that is regenerated, and crashes if that one is removed.
"""

import threading
from typing import Any, List, Optional

#: DEF names of the button and its twin in the world file.
BUTTON_DEFS = ("NOTAUS", "NOTAUS_2")

#: The looks of the button, each a field of the PROTO.
LOOKS = OFF, ARMED, STOPPED = "aus", "scharf", "gestoppt"

_DOWN = -10.0                                # metres: under the floor


class WorldStopButton:
    """The world's button, used like :class:`pib3.safety.StopButton`."""

    description = "the red button next to the robot in the 3D view"

    def __init__(self, robot: Any, nodes: List[Any]):
        self._robot = robot
        self._ids = [node.getId() for node in nodes]
        self._places = [node.getField("translation") for node in nodes]
        self._looks = [{look: node.getField(look) for look in LOOKS} for node in nodes]
        x, y, z = max((place.getSFVec3f() for place in self._places), key=lambda p: p[2])
        self._up, self._down = [x, y, z], [x, y, z + _DOWN]
        self._current = 0                    # the one that stands in the world
        self._shown: Optional[str] = None
        self._wanted: Optional[str] = None
        self.running = False

    @classmethod
    def find(cls, robot: Any) -> Optional["WorldStopButton"]:
        """The button of this world, or None if there is none that works."""
        if not hasattr(robot, "getSelected") or not robot.getSupervisor():
            return None                      # e.g. the program's own controller.Robot()
        nodes = [robot.getFromDef(name) for name in BUTTON_DEFS]
        if any(node is None or node.getField(look) is None
               for node in nodes for look in LOOKS):
            return None
        return cls(robot, nodes)

    def arm(self) -> None:
        """Light the button and wait for clicks."""
        self.running = True
        self._current = 1 if self._selected() == self._ids[0] else 0
        for i, place in enumerate(self._places):
            place.setSFVec3f(self._up if i == self._current else self._down)
        self._show(ARMED)

    def pressed(self) -> bool:
        """Whether the button was clicked. Call it on the controller's thread."""
        if self._wanted == ARMED:
            self.arm()
        elif self._wanted is not None:
            self._show(self._wanted)
        return self._shown == ARMED and self._selected() == self._ids[self._current]

    def notify_stopped(self, reason: str = "") -> None:
        if threading.current_thread() is threading.main_thread():
            self._show(STOPPED)
        else:
            self._wanted = STOPPED           # Webots' API is not thread-safe

    def notify_resumed(self) -> None:
        if threading.current_thread() is threading.main_thread():
            self.arm()
        else:
            self._wanted = ARMED

    def close(self) -> None:
        """The program ends. A stop stays visible: it is why nothing moves."""
        self.running = False
        if self._shown != STOPPED:
            self._show(OFF)

    def _selected(self) -> Optional[int]:
        node = self._robot.getSelected()
        return None if node is None else node.getId()

    def _show(self, look: str) -> None:
        self._wanted = None
        self._shown = look
        for fields in self._looks:           # both, so that swapping them stays unseen
            for name, field in fields.items():
                field.setSFVec3f([0.0, 0.0, 0.0 if name == look else _DOWN])
