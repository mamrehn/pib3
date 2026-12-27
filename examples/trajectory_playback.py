#!/usr/bin/env python3
"""
From a picture to a drawing: compute an arm trajectory, save it, play it.

Usage:
    python trajectory_playback.py my_drawing.png             # compute and save only
    python trajectory_playback.py my_drawing.png --play --host 172.26.34.149
    python trajectory_playback.py my_drawing.json --play     # play a saved one
    python trajectory_playback.py --play                     # no file: shake the head

Without --host the robot named by the environment variable PIB3_HOST is used.
Watch a new drawing in Webots before the real arm draws it: there the script
is a controller with ``pib3.Webots()`` (see webots_drawing_controller.py).
"""

import argparse
from pathlib import Path

import numpy as np

import pib3
from pib3 import EmergencyStopError, Joint, Robot, Trajectory


def shake_head():
    """A trajectory without a picture: angles in radians, one row per time step."""
    time_axis = np.linspace(0, 2 * np.pi, 80)
    turn = np.radians(25) * np.sin(time_axis)
    return Trajectory(joint_names=[Joint.TURN_HEAD.value], waypoints=turn[:, np.newaxis])


def load(file):
    """A saved trajectory as it is; a picture becomes one (takes a while)."""
    if file is None:
        return shake_head()
    if file.suffix == ".json":
        return Trajectory.from_json(file)

    def show(done, total, reached):
        print(f"\r  arm poses: {done} of {total}", end="", flush=True)

    trajectory = pib3.generate_trajectory(file, progress_callback=show)
    print()
    target = file.with_suffix(".json")
    trajectory.to_json(target)
    print(f"saved as {target}")
    return trajectory


def main():
    parser = argparse.ArgumentParser(description="Compute, save and play arm trajectories.")
    parser.add_argument("file", type=Path, nargs="?", help="picture, or a saved .json trajectory")
    parser.add_argument("--play", action="store_true", help="play it on the robot")
    parser.add_argument("--host", help="address of the robot (default: PIB3_HOST)")
    parser.add_argument("--port", type=int, default=9090, help="rosbridge port")
    parser.add_argument("--rate", type=float, default=20.0, help="waypoints per second")
    args = parser.parse_args()

    trajectory = load(args.file)
    print(trajectory, f"- {len(trajectory) / args.rate:.0f} s at {args.rate:g} per second")
    if not args.play:
        return

    def show(done, total):
        print(f"\r  {done} of {total}", end="", flush=True)

    try:
        with Robot(host=args.host, port=args.port) as robot:
            print(f"Connected to {robot.host}. The space bar stops the robot.")
            outside = trajectory.validate(robot)
            if outside:
                print(f"{len(outside)} values are outside the joint limits and get clamped.")
            finished = robot.run_trajectory(trajectory, rate_hz=args.rate, progress_callback=show)
            print("\nDone." if finished else "\nNot finished.")
    except ConnectionError as exc:
        print(exc)
    except EmergencyStopError as exc:
        print(f"\nStopped: {exc}")


if __name__ == "__main__":
    main()
