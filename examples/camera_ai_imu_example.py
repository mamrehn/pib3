#!/usr/bin/env python3
"""
Camera, AI and motion sensor of the real robot.

Usage:
    python camera_ai_imu_example.py --host 172.26.34.149
    python camera_ai_imu_example.py --demo camera      # the live picture
    python camera_ai_imu_example.py --demo ai          # what the robot recognizes
    python camera_ai_imu_example.py --demo imu         # acceleration and rotation
    python camera_ai_imu_example.py --demo tracking    # the head follows a person

Without --host the robot named by the environment variable PIB3_HOST is used.
Camera and AI work the same way in Webots, see webots_camera_view.py. The
simulated pib has no motion sensor.
"""

import argparse
import time

import cv2

from pib3 import AIModel, EmergencyStopError, Joint, Robot


def demo_camera(robot, seconds):
    """Show the live picture in a window."""
    print("\n=== Camera ===")
    count, started = 0, time.monotonic()
    for frame in robot.camera.frames():           # every new image, until it stops
        count += 1
        image = frame.to_numpy()                  # height x width x 3, BGR
        cv2.putText(image, f"{frame.age * 1000:.0f} ms old", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
        cv2.imshow("pib3 camera (q: quit)", image)
        if cv2.waitKey(1) == ord("q") or time.monotonic() - started > seconds:
            frame.save("camera.jpg")              # the last one as a file
            break
    cv2.destroyAllWindows()
    print(f"{count} images in {time.monotonic() - started:.1f} s")


def demo_ai(robot, seconds):
    """Print what the camera recognizes, twice per second."""
    print("\n=== AI ===")
    print("models of this robot:", ", ".join(m.name for m in robot.ai.available_models()))
    # Returns when the robot reports the model running (a few seconds).
    if not robot.ai.set_model(AIModel.YOLO26S):
        return                                    # the log says why
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        # latest_only: what the camera sees now, not every image since the last call
        for thing in robot.ai.get_detections(timeout=1.0, latest_only=True):
            x, y = thing.bbox.center              # 0..1 across the image
            print(f"  {thing.label} ({thing.confidence:.0%}) at x={x:.2f}, y={y:.2f}")
        print(f"  -- {robot.ai.fps:.0f} results per second")
        robot.sleep(0.5)
    robot.ai.stop()


def demo_imu(robot, seconds):
    """Print acceleration and rotation five times per second (100 Hz arrive)."""
    print("\n=== Motion sensor ===")
    count = 0

    def on_imu(message):
        nonlocal count
        count += 1
        if count % 20 == 0:
            a, w = message["linear_acceleration"], message["angular_velocity"]
            print(f"  acceleration {a['x']:6.2f} {a['y']:6.2f} {a['z']:6.2f} m/s²   "
                  f"rotation {w['x']:6.2f} {w['y']:6.2f} {w['z']:6.2f} rad/s")

    with robot.subscribe_imu(on_imu):             # ends with the block
        robot.sleep(seconds)
    print(f"{count} samples")


def demo_tracking(robot, seconds):
    """Turn the head so that a person stays in the middle of the picture.

    The camera sits in the head: every turn moves the picture. So the program
    does not compute a position for the head. It corrects the current one a
    little with every result, until the person is in the middle.
    """
    print("\n=== Follow a person ===")
    gain = 8            # percent of the head's range per picture width of error
    dead_zone = 0.05    # an error below this is fine: the head would only tremble
    if not robot.ai.set_model(AIModel.YOLO26S):
        return
    robot.set_joint(Joint.TURN_HEAD, 50)
    end = time.monotonic() + seconds
    while time.monotonic() < end and not robot.stopped:
        people = [d for d in robot.ai.get_detections(timeout=1.0, latest_only=True)
                  if d.label == "person"]
        if people:
            nearest = max(people, key=lambda d: d.bbox.area)
            error = nearest.bbox.center[0] - 0.5  # > 0: the person is on the right
            head = robot.get_joint(Joint.TURN_HEAD)
            if abs(error) > dead_zone:
                # A larger value turns the head to the right.
                target = min(max(head + gain * error, 10), 90)
                robot.set_joint(Joint.TURN_HEAD, target, async_=True)
            print(f"  person at x={error + 0.5:.2f}, head at {head:.0f} %")
        robot.sleep(0.2)
    robot.ai.stop()
    robot.set_joint(Joint.TURN_HEAD, 50)


DEMOS = {"camera": demo_camera, "ai": demo_ai, "imu": demo_imu, "tracking": demo_tracking}


def main():
    parser = argparse.ArgumentParser(description="Camera, AI and motion sensor of the real robot.")
    parser.add_argument("--host", help="address of the robot (default: PIB3_HOST)")
    parser.add_argument("--port", type=int, default=9090, help="rosbridge port")
    parser.add_argument("--demo", choices=[*DEMOS, "all"], default="all")
    parser.add_argument("--duration", type=float, default=10.0, help="seconds per demo")
    args = parser.parse_args()

    try:
        with Robot(host=args.host, port=args.port) as robot:
            print(f"Connected to {robot.host}.")
            for name, demo in DEMOS.items():
                if args.demo in (name, "all"):
                    demo(robot, args.duration)
    except ConnectionError as exc:
        print(exc)
    except EmergencyStopError as exc:
        print(f"\nStopped: {exc}")


if __name__ == "__main__":
    main()
