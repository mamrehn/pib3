# Tests & Diagnostic Tools

For people who work **on** pib3. If you want to use it, start with the [`examples/`](../examples/) instead.

## The Tests

```bash
pip install -e ".[dev]"
pytest                      # everything, a few minutes
pytest -n auto              # in parallel, about a minute (pip install pytest-xdist)
pytest tests/test_safety.py # one file
```

They need neither a robot nor Webots, play no sound and open no window.

| File | What it checks |
|------|----------------|
| `test_backend_api.py` | Moving and reading joints: units, limits, speed, waiting |
| `test_robot_network.py` | The real robot's side over real sockets: lost connections, several programs, motors, audio, `diagnose()` |
| `test_robot_ai.py` | Camera, AI models and their results |
| `test_safety.py` | Emergency stop: keys, window, `pib3-estop` |
| `test_tinkerforge_optimization.py` | Direct control of the servos |
| `test_webots_motion.py`, `test_webots_camera.py`, `test_sim_hands.py` | Webots: movements, camera, AI, hands |
| `test_kinematics.py` | Where the hand is, and the angles that bring it somewhere |
| `test_image.py` | From a picture to strokes |
| `test_trajectory.py` | From strokes to the movement of an arm; files |
| `test_audio.py` | Playing, recording, speech |
| `test_proto_converter.py` | The URDF describes the same robot as the Webots proto |
| `test_examples.py` | Every program in `examples/` runs |
| `test_docs.py` | The code on the documentation pages and in the docstrings is valid |
| `test_installation.py` | `pyproject.toml` names every package that pib3 needs, and pib3 works without the extras |

Two helpers stand in for the hardware:

- **`fake_robot.py`** is a small pib on local ports: rosbridge, Tinkerforge's brick daemon with moving servos, pib-api, audio and camera. pib3 talks to it with the real network packages.
- **`fake_webots.py`** replaces Webots' `controller` module, with motors, sensors, camera and simulated time.

## Tools for a Real Robot

They move nothing, unless noted. `--host` may be left out if the environment variable `PIB3_HOST` names the robot.

| Command | What it does |
|---------|--------------|
| `python tests/diagnose_connection.py --host 172.26.34.149` | Checks connection, motors, camera and sound, and says what is wrong. The same as `pib3-diagnose` |
| `python tests/read_servo_calibration.py --host 172.26.34.149` | Prints the settings stored in the servo bricklets |
| `python tests/test_low_latency.py --host 172.26.34.149` | **Moves** the elbows (or `--motors hands`) by direct control, and measures how long it takes |
