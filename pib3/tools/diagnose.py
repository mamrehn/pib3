"""Check a robot from the command line: connection, motors, camera, AI, sound.

    pib3-diagnose --host 172.26.34.149
    python -m pib3.tools.diagnose --host 172.26.34.149      (the same)

It moves nothing and needs a few seconds. Every line that names a problem also
says what to do about it. Without ``--host`` it checks the robot that the
environment variable ``PIB3_HOST`` names.
"""

import argparse
from typing import List, Optional

from ..config import default_host


def main(argv: Optional[List[str]] = None) -> int:
    """Run the check; returns 1 if the robot cannot be reached."""
    parser = argparse.ArgumentParser(
        prog="pib3-diagnose", description="Check a robot; nothing moves.")
    parser.add_argument("--host", default=default_host(),
                        help="Robot IP address (default: PIB3_HOST, here %(default)s)")
    parser.add_argument("--port", type=int, default=9090,
                        help="rosbridge port (default: %(default)s)")
    args = parser.parse_args(argv)

    from ..backends.robot import RealRobotBackend

    robot = RealRobotBackend(host=args.host, port=args.port, estop_keys=False, stop_button=False)
    try:
        robot.connect()
    except ConnectionError as exc:
        print(exc)
        return 1
    try:
        robot.diagnose()
    finally:
        robot.disconnect()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
