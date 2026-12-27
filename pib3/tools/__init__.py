"""Helper tools for pib3 package.

This module contains preprocessing and utility tools:
- proto_converter: Convert Webots .proto files to URDF format
- calibrate_joints: Interactive joint limit calibration tool
- estop: Teacher's emergency stop for one or more robots (``pib3-estop``)
- stop_button: The on-screen STOP window (started by ``robot.show_stop_button()``)

Run calibration tool:
    python -m pib3.tools.calibrate_joints --host 172.26.34.149 --group left_hand
"""

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from .proto_converter import convert_proto_to_urdf

__all__ = ["convert_proto_to_urdf"]


def __getattr__(name: str):
    # Imported when it is used: "python -m pib3.tools.proto_converter" would
    # find itself loaded already, and Python warns about that.
    if name == "convert_proto_to_urdf":
        from .proto_converter import convert_proto_to_urdf
        return convert_proto_to_urdf
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
