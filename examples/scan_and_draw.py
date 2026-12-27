#!/usr/bin/env python3
"""
Look around, pick something, draw it: sense, plan, act.

1. Sense: the head turns, the AI notes what it sees and where the head pointed.
2. Plan:  a small icon of one of these things becomes an arm trajectory.
3. Act:   the arm draws it with a pen in the closed fist.

Usage:
    python scan_and_draw.py --host 172.26.34.149
    python scan_and_draw.py --no-draw        # only look around

Without --host the robot named by the environment variable PIB3_HOST is used.

The sheet of paper lies where pib3 puts it by itself; `trajectory.metadata`
says where. Set `config.paper` to the place of your own sheet (see "Custom
Configurations" in the documentation), and try a new drawing in Webots first.
"""

import argparse
import random
from pathlib import Path

import cv2
import numpy as np

import pib3
from pib3 import AIModel, EmergencyStopError, Joint, Robot, TrajectoryConfig


def look_around(robot):
    """Turn the head from left to right. Returns {label: (confidence, head)}."""
    found = {}
    robot.set_joint(Joint.TURN_HEAD, 10)               # small values: left
    robot.set_joint(Joint.TURN_HEAD, 90, speed=20, async_=True)
    for _ in range(40):                                # 8 seconds
        head = robot.get_joint(Joint.TURN_HEAD)
        # latest_only: older results belong to where the head was before.
        for thing in robot.ai.get_detections(timeout=0.2, latest_only=True):
            if thing.confidence > found.get(thing.label, (0.5,))[0]:
                found[thing.label] = (thing.confidence, head)
        robot.sleep(0.2)
    robot.set_joint(Joint.TURN_HEAD, 50)
    return found


def icon(label):
    """A simple picture of the thing, black on white."""
    image = np.full((200, 200), 255, np.uint8)
    if label == "person":
        cv2.circle(image, (100, 50), 25, 0, 3)
        for start, end in (((100, 75), (100, 130)), ((55, 95), (145, 95)),
                           ((100, 130), (65, 185)), ((100, 130), (135, 185))):
            cv2.line(image, start, end, 0, 3)
    elif label in ("cup", "wine glass", "bowl"):
        cv2.polylines(image, [np.array([[50, 50], [65, 160], [135, 160], [150, 50]])], True, 0, 3)
    elif label in ("bottle", "vase"):
        cv2.polylines(image, [np.array([[85, 20], [115, 20], [115, 60], [135, 90], [135, 180],
                                        [65, 180], [65, 90], [85, 60]])], True, 0, 3)
    elif label in ("tv", "laptop", "cell phone", "book", "keyboard"):
        cv2.rectangle(image, (35, 60), (165, 145), 0, 3)
    else:
        cv2.circle(image, (100, 100), 60, 0, 3)
    return image


def main():
    parser = argparse.ArgumentParser(description="Look around, pick something, draw it.")
    parser.add_argument("--host", help="address of the robot (default: PIB3_HOST)")
    parser.add_argument("--no-draw", action="store_true", help="only look around")
    args = parser.parse_args()

    try:
        with Robot(host=args.host) as robot:
            print(f"Connected to {robot.host}. Starting the AI model ...")
            if not robot.ai.set_model(AIModel.YOLO26S):
                return                                 # the log says why
            found = look_around(robot)
            robot.ai.stop()
            for label, (confidence, head) in found.items():
                print(f"  {label}: {confidence:.0%}, seen with the head at {head:.0f} %")
            if not found:
                print("  nothing recognized")
            if args.no_draw:
                return

            label = random.choice(list(found) or ["circle"])
            file = Path(f"icon_{label.replace(' ', '_')}.png")
            cv2.imwrite(str(file), icon(label))
            print(f"Drawing: {label} ({file}). Computing the arm trajectory ...")
            config = TrajectoryConfig()
            config.ik.grip_style = "pencil_grip"       # the pen is in the closed fist
            trajectory = pib3.generate_trajectory(file, config=config)
            print(trajectory)
            if robot.run_trajectory(trajectory):
                print("Done.")
    except ConnectionError as exc:
        print(exc)
    except EmergencyStopError as exc:
        print(f"\nStopped: {exc}")


if __name__ == "__main__":
    main()
