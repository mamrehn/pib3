#!/usr/bin/env python3
"""
Move the joints of the real robot: read, move, wait, slow down, save a pose.

Usage:
    python basic_joint_control.py --host 172.26.34.149
    python basic_joint_control.py --demo read       # moves nothing
    python basic_joint_control.py --demo wave

Without --host the robot named by the environment variable PIB3_HOST is used.
Stop everything at any time with the space bar or with the STOP window.

The same calls work in Webots; there the script runs as a controller with
``pib3.Webots()`` instead of ``Robot(...)`` (see webots_my_controller_template.py).
"""

import argparse
import json
from pathlib import Path

from pib3 import EmergencyStopError, Joint, Robot

ARM = [Joint.SHOULDER_VERTICAL_LEFT, Joint.SHOULDER_HORIZONTAL_LEFT, Joint.ELBOW_LEFT]


def demo_read(robot):
    """Read joints. Percent of the joint's range is the default unit."""
    print("\n=== Read ===")
    print(f"head: {robot.get_joint(Joint.TURN_HEAD):.1f} %"
          f" = {robot.get_joint(Joint.TURN_HEAD, unit='deg'):.1f} deg")

    for name, percent in robot.get_joints(ARM).items():
        print(f"  {name:28s} {percent:5.1f} %")
    print(f"all joints: {len(robot.get_joints())}")


def demo_move(robot):
    """Move one joint, several joints, with and without waiting."""
    print("\n=== Move ===")

    # Blocking is the default: the call returns when the joint is there.
    # A larger value turns the head to pib's right, a smaller one to its left.
    print("head to the right ...")
    if not robot.set_joint(Joint.TURN_HEAD, 70):
        print("  it did not get there in time")
    print("head to the left, slowly ...")
    robot.set_joint(Joint.TURN_HEAD, 30, speed=30)          # 30 degrees per second

    # async_=True only sends the command. The program goes on at once, for
    # example to look for the next object in the camera image.
    print("head back to the middle, without waiting ...")
    robot.set_joint(Joint.TURN_HEAD, 50, async_=True)
    robot.sleep(1.0)          # like time.sleep(), but an emergency stop ends it

    print("elbow and wrist together ...")
    robot.set_joints({Joint.ELBOW_LEFT: 60, Joint.WRIST_LEFT: 60})
    robot.set_joints({Joint.ELBOW_LEFT: 50, Joint.WRIST_LEFT: 50})


def demo_pose(robot):
    """Save a pose to a file and come back to it."""
    print("\n=== Save and restore a pose ===")
    file = Path("saved_pose.json")
    file.write_text(json.dumps(robot.get_joints([Joint.TURN_HEAD, Joint.ELBOW_LEFT]), indent=2),
                    encoding="utf-8")

    robot.set_joints({Joint.TURN_HEAD: 65, Joint.ELBOW_LEFT: 65})
    print("moved away; now back to the pose in", file)
    robot.set_joints(json.loads(file.read_text(encoding="utf-8")))
    file.unlink()


def demo_wave(robot):
    """Wave with the left forearm."""
    print("\n=== Wave ===")
    for percent in (70, 40, 70, 40, 50):
        robot.set_joint(Joint.ELBOW_LEFT, percent, speed=90)


DEMOS = {"read": demo_read, "move": demo_move, "pose": demo_pose, "wave": demo_wave}


def main():
    parser = argparse.ArgumentParser(description="Move the joints of the real robot.")
    parser.add_argument("--host", help="address of the robot (default: PIB3_HOST)")
    parser.add_argument("--port", type=int, default=9090, help="rosbridge port")
    parser.add_argument("--demo", choices=[*DEMOS, "all"], default="all")
    args = parser.parse_args()

    try:
        with Robot(host=args.host, port=args.port) as robot:
            print(f"Connected to {robot.host}.")
            for name, demo in DEMOS.items():
                if args.demo in (name, "all"):
                    demo(robot)
    except ConnectionError as exc:
        print(exc)
    except EmergencyStopError as exc:
        print(f"\nStopped: {exc}")


if __name__ == "__main__":
    main()
