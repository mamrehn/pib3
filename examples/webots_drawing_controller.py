#!/usr/bin/env python3
"""Watch pib draw a picture in Webots, before the real arm does it.

Run it as a WEBOTS CONTROLLER (Webots starts the file; `python this.py` will
not work):
    1. copy to  controllers/webots_drawing_controller/webots_drawing_controller.py
    2. put a picture next to it, named drawing.png (dark lines on white)
    3. set the pib robot's `controller` field to "webots_drawing_controller"
    4. press Play

The arm trajectory is saved as drawing.json. The real robot plays the same
file: `python trajectory_playback.py drawing.json --play`.
"""

from pathlib import Path

import pib3
from pib3 import PaperConfig, TrajectoryConfig

PICTURE = Path(__file__).with_name("drawing.png")

# pib3 puts the sheet of paper where the arm reaches it. To draw on a real
# table, give the sheet's place as well: start_x, center_y and height_z.
CONFIG = TrajectoryConfig(paper=PaperConfig(size=0.12, drawing_scale=0.85))


def main():
    with pib3.Webots() as sim:
        print(f"Computing the arm trajectory for {PICTURE.name} (takes a moment) ...")
        trajectory = pib3.generate_trajectory(PICTURE, config=CONFIG)
        trajectory.to_json(PICTURE.with_suffix(".json"))
        print(trajectory)
        print("sheet of paper (m):", trajectory.metadata["paper_config"])

        # The trajectory holds the hand's pose as well. run_trajectory moves
        # slowly to the start and then draws; Space in the 3D view stops it.
        if sim.run_trajectory(trajectory, rate_hz=30):
            print("Done.")
        sim.go_home()


if __name__ == "__main__":
    main()
