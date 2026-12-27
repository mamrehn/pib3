#!/usr/bin/env python3
"""
Where are pib's hands, and how does one get to a place?

Usage:
    python hand_positions.py --host 172.26.34.149            # where both fingertips are
    python hand_positions.py left -350 -200 400              # within reach? (needs no robot)
    python hand_positions.py left -350 -200 400 --move       # go there, slowly
    python hand_positions.py left -350 -200 600 --pointing forward --move

A place is x, y, z in mm from the middle of pib's torso. x counts BACKWARDS, so
35 cm in front of pib is -350; y counts to pib's right, z up. The shoulders are
at z = 480, the bottom of pib's base is at z = -355.

Without --host the robot named by the environment variable PIB3_HOST is used.
In Webots the calls are the same: replace `Robot(...)` by `pib3.Webots()`.
"""

import argparse

from pib3 import EmergencyStopError, Robot, solve_ik
from pib3.kinematics import DIRECTIONS, HAND_POINTS


def show(what, place):
    print(f"{what}: x {place[0]:5.0f}   y {place[1]:5.0f}   z {place[2]:5.0f} mm")


def main():
    parser = argparse.ArgumentParser(description="Read and move the hands by their place.")
    parser.add_argument("arm", nargs="?", choices=("left", "right"), help="pib's own left or right")
    parser.add_argument("place", nargs="*", type=float, help="x y z in mm; x is negative in front of pib")
    parser.add_argument("--point", choices=HAND_POINTS, default="index_finger", help="what shall be there")
    parser.add_argument("--pointing", choices=DIRECTIONS, help="where the finger should point")
    parser.add_argument("--move", action="store_true", help="move the arm there")
    parser.add_argument("--speed", type=float, default=20.0, help="degrees per second (default: 20)")
    parser.add_argument("--host", help="address of the robot (default: PIB3_HOST)")
    args = parser.parse_args()
    if args.arm and len(args.place) != 3:
        parser.error("a place needs three numbers: x y z")

    if args.arm:
        solution = solve_ik(args.arm, args.place, args.point, args.pointing)
        if not solution:
            print(f"The {args.arm} hand cannot get there: {solution.reason}.")
            return
        print("Within reach. The arm model's angles:")
        for joint, degrees in solution.angles.items():
            print(f"  {joint:28} {degrees:6.1f}°")
        if not args.move:
            return

    try:
        with Robot(host=args.host) as robot:
            if args.arm:
                print("The arm takes the direct way: keep clear. The space bar stops it.")
                robot.move_hand(args.arm, args.place, args.point, args.pointing, speed=args.speed)
                show(f"{args.arm} {args.point}", robot.get_hand_position(args.arm, args.point))
            else:
                for arm in ("left", "right"):
                    show(f"{arm} index finger", robot.get_hand_position(arm))
    except (ConnectionError, ValueError) as exc:         # not found; no free way to the place
        print(exc)
    except EmergencyStopError as exc:
        print(f"Stopped: {exc}")


if __name__ == "__main__":
    main()
