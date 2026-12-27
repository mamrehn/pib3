# Examples

Programs to run, read and change. Each one says at the top of the file what it
does and how to start it; `--help` lists its options.

## On the real robot

Set the environment variable `PIB3_HOST` to the address of your robot, or add
`--host 172.26.34.149`. Keep the space bar in reach: it stops the robot.

| Program | What it shows |
|---------|---------------|
| [`basic_joint_control.py`](basic_joint_control.py) | Read and move joints, wait, slow down, save a pose. `--demo read` moves nothing |
| [`hand_positions.py`](hand_positions.py) | Where both hands are, and how one gets to a place. Tells without a robot whether a place is within reach |
| [`trajectory_playback.py`](trajectory_playback.py) | From a picture to a drawing: compute it, look at it, play it |
| [`scan_and_draw.py`](scan_and_draw.py) | Look around, pick a thing, draw it |
| [`camera_ai_imu_example.py`](camera_ai_imu_example.py) | Live picture, detections, motion sensor; the head follows a person |
| [`model_switching_demo.py`](model_switching_demo.py) | The AI models one after the other, and two at once |
| [`monitor_ai_model.py`](monitor_ai_model.py) | Watch the AI models start, run and fail |
| [`imu_visualization.py`](imu_visualization.py) | The motion sensor as moving curves; needs `pip install matplotlib` |
| [`audio_play_speak_and_record.py`](audio_play_speak_and_record.py) | Play, speak and record, on the robot or on your computer |

## In Webots

Webots starts these programs itself, as the controller of the simulated pib.
[Webots Simulation](https://mamrehn.github.io/pib3/api/backends/webots/) shows how
to set up a project.

| Controller | What it shows |
|------------|---------------|
| [`webots_camera_view.py`](webots_camera_view.py) | The picture of the simulated camera, and what is in it |
| [`webots_drawing_controller.py`](webots_drawing_controller.py) | A drawing in the simulator, before the real arm does it |
| [`webots_my_controller_template.py`](webots_my_controller_template.py) | The skeleton of your own controller |
| [`webots_camera_check.py`](webots_camera_check.py) | Checks the simulated camera step by step, and names what to fix |
