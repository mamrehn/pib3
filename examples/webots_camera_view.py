#!/usr/bin/env python3
"""Get the camera image in Webots — the smallest useful example.

The simulated pib has a camera in its head, so it sees its own world. Because
the head moves the camera, "turn the head towards what you see" is a genuine
closed loop: the image changes as a result of the motion.

Run it as a WEBOTS CONTROLLER (Webots starts the file; `python this.py` will
not work):
    1. copy to  controllers/webots_camera_view/webots_camera_view.py
    2. set the pib robot's `controller` field to "webots_camera_view"
    3. press Play

For the detection part the world needs a Solid that opts into recognition —
`recognitionColors` is what makes it visible to the simulator, and `model`
becomes the label:

    Solid {
      translation 0 -0.6 1.0
      children [ Shape {
        appearance PBRAppearance { baseColor 1 0 0 roughness 1 metalness 0 }
        geometry Sphere { radius 0.06 }
      } ]
      name "testball"
      model "ball"
      recognitionColors [ 1 0 0 ]
    }

Something not working? Run examples/webots_camera_check.py — it diagnoses the
camera, the mounting and the recognition setup one step at a time.
"""

import pib3
from pib3 import Joint

# Raising TURN_HEAD turns the head to the right, so the image content moves
# LEFT: by 0.032 of the image width per percent (measured with
# examples/webots_camera_check.py). So the correction is ADDED: a target right
# of the centre (x > 0.5) needs a larger joint value. K = 31 would centre it
# in a single step; 20 leaves comfortable margin. In the course world the head
# never settles from K = 90 on.
GAIN = 20.0
DEAD_ZONE = 0.02     # in image units: ignore sub-2 % errors or the head jitters


def main():
    with pib3.Webots() as sim:
        # --- 1. a single image ---------------------------------------
        # new=True lets the simulation run until the camera has delivered an
        # image. Without it the very first call returns None: Webots needs a
        # step after switching a camera on.
        frame = sim.camera.get_frame(new=True)
        img = frame.to_numpy()                   # HxWx3, BGR — OpenCV order
        print(f"frame {frame.frame_id}: {img.shape[1]}x{img.shape[0]}")
        frame.save("view.png")

        # --- 2. what the robot sees -----------------------------------
        # "recognition" is the simulator's ground truth: exact boxes, no
        # model, confidence always 1.0. Swap in AIModel.YOLO26S to run a real
        # network on the same frames (pip install "pib3[sim] @ git+https://github.com/mamrehn/pib3.git").
        sim.ai.set_model("recognition")

        # --- 3. show it in the 3D window ------------------------------
        # Mirrors the camera onto the Display panel declared in pib.proto.
        # Call it once: Webots then keeps the panel filled by itself, so
        # anyone watching the simulation sees what the robot sees.
        if sim.camera.show_on_display():
            print(
                "Live view attached to the 'camera_display' Display.\n"
                "No panel in the 3D window? That is a UI toggle, not a code\n"
                "problem — the device exists and is being filled.\n"
                "  Quickest fix:  press Shift+F12  (Hide All Display Overlays)\n"
                "  It is ON by default, and it is a SEPARATE switch from the\n"
                "  camera overlays — hiding one does not affect the other.\n"
                "  Menu route: Overlays (top-level menu, not under View)\n"
                "              -> 'pib' Overlays -> Display Devices\n"
                "Drag the panel to move it, drag a corner to resize."
            )
        else:
            print("Could not attach the live view — running sim.diagnose():")
            sim.diagnose()

        # --- 4. close the loop ----------------------------------------
        # step() returns False when Webots shuts the controller down, so it
        # doubles as the loop condition. It is also what produces the next
        # image: without it you would re-read the same frame forever.
        step = 0
        while sim.step():
            step += 1
            # latest_only=True matters: the default returns EVERY buffered
            # frame, so a loop reading the first entry would keep acting on a
            # detection from before the head moved.
            objects = sim.ai.get_detections(latest_only=True)

            # Paint the boxes onto the live panel. Once per step and before
            # the `continue`: the camera only refreshes the background, and
            # each call wipes last step's boxes, so skipping it on an empty
            # step leaves the last box on the panel.
            sim.camera.draw_detections(objects)
            if not objects:
                continue

            biggest = max(objects, key=lambda d: d.bbox.area)
            x, _ = biggest.bbox.center            # 0..1 across the image
            error = x - 0.5                       # >0 means "target is right of centre"

            head = sim.get_joint(Joint.TURN_HEAD)
            if abs(error) > DEAD_ZONE:
                # From where the head IS. "50 + K * error" would only be right
                # for a camera that does not turn with the head, and adding to
                # the last target would run away: the head needs time to follow.
                target = min(max(head + GAIN * error, 0.0), 100.0)
                # async_=True is essential in a control loop: the blocking
                # form waits for the joint to arrive and stalls the
                # simulation, so no new frame would ever appear.
                sim.set_joint(Joint.TURN_HEAD, target, async_=True)

            if step % 30 == 0:                    # about once per second
                print(f"{biggest.label}: x={x:.2f}, head={head:.1f} %")


if __name__ == "__main__":
    main()
