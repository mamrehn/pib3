# Real Robot Backend

`pib3.Robot` controls a real pib over the network.

```python
from pib3 import Robot, Joint

with Robot(host="172.26.34.149") as robot:
    robot.set_joint(Joint.ELBOW_LEFT, 50.0)          # percent of its range
    print(robot.get_joint(Joint.ELBOW_LEFT, unit="deg"))

    frame = robot.camera.get_frame()
    frame.save("what_pib_sees.jpg")

    robot.speak("Hallo, ich bin pib!")
    robot.go_home()
```

Moving and reading joints, trajectories, the emergency stop and sound work on
the robot and in the simulation alike; they are described on the page
[Base Backend](base.md). This page has what only the real robot offers.

---

## Creating a robot

::: pib3.backends.robot.RealRobotBackend
    options:
      heading_level: 3
      show_source: false
      members: false

::: pib3.backends.robot.RealRobotBackend.from_config
    options:
      heading_level: 3
      show_source: false

### Direct or ROS

pib3 can move the motors in two ways:

| | `motor_mode="direct"` (default) | `motor_mode="ros"` |
|---|---|---|
| Path | straight to the servo bricklets | rosbridge, then the robot's motor node |
| Delay per command | about 5-20 ms | about 100-200 ms |
| Speed | `speed=` or `robot.default_speed` | the speed set in Cerebra; `speed=` has no effect |
| Emergency stop | freezes a running movement | a running movement goes on to its end |
| Needs | port 4223 of the robot | only rosbridge (port 9090) |

In direct mode pib3 reads the robot's own motor table (the one Cerebra edits)
when it connects: which servo hangs on which pin, which one turns the other way
round, and how far it may turn. Direct commands therefore move every joint
exactly as Cerebra does. If the bricklets cannot be reached, commands go
through ROS and a message says so. Details:
[Direct Motor Control](../../tutorials/low-latency-mode.md).

Camera, AI, sound and the emergency stop between programs always use ROS.

::: pib3.backends.robot.RealRobotBackend.low_latency_enabled
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.robot.RealRobotBackend.low_latency_available
    options:
      heading_level: 3
      show_source: false

---

## Camera

`robot.camera` fetches images and takes care of the subscription:

```python
frame = robot.camera.get_frame()            # one image, None if none arrives
for frame in robot.camera.frames():         # a video, until a stop or a pause
    image = frame.to_numpy()                # BGR array for OpenCV
```

All of it: [Camera Subsystem](../ai-camera-subsystems.md#camerasubsystem-robotcamera).
The camera only encodes images while someone fetches them.

The methods below are the layer underneath, for programs that want the images
of the robot as they come:

::: pib3.backends.robot.RealRobotBackend.subscribe_camera_image
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.robot.RealRobotBackend.get_camera_image
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.robot.RealRobotBackend.set_camera_config
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.robot.RealRobotBackend.set_camera_quality
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.robot.RealRobotBackend.set_camera_preview_size
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.robot.RealRobotBackend.set_camera_timer_period
    options:
      heading_level: 3
      show_source: false

### Distances

The camera measures distances with its two outer lenses **while no AI model
runs**; both together are too much for its processor.

```python
robot.ai.stop()
time.sleep(3)                                   # the camera starts again
print(robot.get_distance_at_px(320, 200))       # millimetres
```

::: pib3.backends.robot.RealRobotBackend.get_depth_frame
    options:
      heading_level: 4
      show_source: false

::: pib3.backends.robot.RealRobotBackend.get_distance_at_px
    options:
      heading_level: 4
      show_source: false

::: pib3.backends.robot.RealRobotBackend.subscribe_depth_visualization
    options:
      heading_level: 4
      show_source: false

### Faces

::: pib3.backends.robot.RealRobotBackend.subscribe_face_center
    options:
      heading_level: 4
      show_source: false

---

## AI Detection

`robot.ai` starts the models and turns their results into Python objects:

```python
from pib3 import AIModel

robot.ai.set_model(AIModel.HAND)
for hand in robot.ai.get_hand_landmarks():
    print(hand.handedness, hand.finger_angles.index)
```

All of it: [AI Subsystem](../ai-camera-subsystems.md#aisubsystem-robotai).

The methods below are the layer underneath. The camera runs the models of the
robot's model store. A program asks for a model and names itself as its
*owner*; the model runs as long as any owner wants it. The results of each
model arrive on a topic of their own (`detections/<model>`).

::: pib3.backends.robot.RealRobotBackend.ai_owner
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.robot.RealRobotBackend.get_available_ai_models
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.robot.RealRobotBackend.start_ai_model
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.robot.RealRobotBackend.stop_ai_model
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.robot.RealRobotBackend.set_ai_model
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.robot.RealRobotBackend.subscribe_ai_detections
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.robot.RealRobotBackend.get_ai_detections
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.robot.RealRobotBackend.subscribe_ai_status
    options:
      heading_level: 3
      show_source: false

One message of `subscribe_ai_detections()` looks like this:

```python
{"header": {"stamp": {"sec": 1790000000, "nanosec": 123000000}},
 "model_id": "yolo26s_coco_512x288",
 "frame_width": 1280, "frame_height": 720,
 "detections": [{"label": "person", "score": 0.92,
                 "x_min": 353, "y_min": 257, "x_max": 547, "y_max": 570,   # pixels
                 "keypoint_names": [], "keypoint_x": [], "keypoint_y": [],
                 "keypoint_z": [], "keypoint_score": [],
                 "scalar_names": [], "scalar_values": []}]}
```

`AIDetectionReceiver` and `parse_detection_message()` turn such messages into
the same objects `robot.ai` returns.

!!! note "Starting a model takes seconds"
    The camera builds its pipeline anew for every start and stop. pib3 tells
    the robot to take up to `timeout` seconds (90 by default). If no answer
    comes in that time, `start_ai_model()` asks the robot what it runs, and a
    model that runs counts as started.

---

## Motion sensor (IMU)

The camera contains an acceleration sensor and a gyroscope. They send 100
readings per second whenever the camera node runs. The axes follow ROS: x
forward, y to the left, z up, so a robot at rest reads about +9.8 m/s² on z.

::: pib3.backends.robot.RealRobotBackend.subscribe_imu
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.robot.RealRobotBackend.subscribe_imu_raw
    options:
      heading_level: 3
      show_source: false

The rate is fixed: `set_imu_frequency()` raises `NotImplementedError`. Take
every n-th reading for fewer.

---

## Speech and microphones

`speak()`, `play_audio()`, `record_audio()` and `set_volume()` are described on
the page [Audio System](../audio.md). Only the real robot has these:

::: pib3.backends.robot.RealRobotBackend.play_audio_from_speech
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.robot.RealRobotBackend.play_audio_from_file
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.robot.RealRobotBackend.subscribe_audio_stream
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.robot.RealRobotBackend.get_mic_configuration
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.robot.RealRobotBackend.subscribe_doa_angle
    options:
      heading_level: 3
      show_source: false

---

## Motor settings

The settings Cerebra shows for each motor: speed, range, pulse widths, direction.
The robot stores them, so a change applies to every program and stays after a
restart.

::: pib3.backends.robot.RealRobotBackend.get_motor_settings
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.robot.RealRobotBackend.set_motor_settings
    options:
      heading_level: 3
      show_source: false

---

## Topics and services pib3 has no method for

`robot.ros` is the connection to the robot's ROS system. Every method above that
subscribes to something returns a `Subscription`.

```python
reply = robot.ros.call("/get_joint_position", {"joint_name": "elbow_left"})

with robot.ros.subscribe("/doa_angle", "std_msgs/msg/Int32", print):
    robot.sleep(10)
```

::: pib3.backends.robot.RealRobotBackend.ros
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.rosbridge.RosConnection.call
    options:
      heading_level: 4
      show_source: false

::: pib3.backends.rosbridge.RosConnection.subscribe
    options:
      heading_level: 4
      show_source: false

::: pib3.backends.rosbridge.RosConnection.publish
    options:
      heading_level: 4
      show_source: false

::: pib3.backends.rosbridge.RosConnection.advertise
    options:
      heading_level: 4
      show_source: false

::: pib3.backends.rosbridge.Subscription
    options:
      heading_level: 4
      show_source: false

::: pib3.backends.rosbridge.ServiceError
    options:
      heading_level: 4
      show_source: false

Everything pib3 itself uses, with the layout of the messages:
[Robot ROS Interface](../../architecture/robot-interface.md).

---

## Default motion config

Every command in direct mode sets its speed: `speed=`, else
`robot.default_speed` (150 deg/s). How fast a joint speeds up and brakes comes
from these constants, until `configure_all_servo_channels()` changes it.

| Constant | Value | Meaning |
|----------|-------|---------|
| `Robot.DEFAULT_MOTION_VELOCITY` | `15000` | 150 °/s |
| `Robot.DEFAULT_MOTION_ACCELERATION` | `15000` | 150 °/s² |
| `Robot.DEFAULT_MOTION_DECELERATION` | `15000` | 150 °/s² |

A program changes speed and ramp only of the joints it moves, with its first
command, and gives them the values from Cerebra back when it disconnects.

::: pib3.backends.robot.RealRobotBackend.configure_all_servo_channels
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.robot.RealRobotBackend.configure_servo_channel
    options:
      heading_level: 3
      show_source: false

### A robot with a wiring of its own

::: pib3.backends.robot.RealRobotBackend.configure_motor_mapping
    options:
      heading_level: 4
      show_source: false

::: pib3.backends.robot.RealRobotBackend.discover_servo_bricklets
    options:
      heading_level: 4
      show_source: false

::: pib3.backends.robot.RealRobotBackend.discovered_servo_uids
    options:
      heading_level: 4
      show_source: false

::: pib3.backends.robot.build_motor_mapping
    options:
      heading_level: 4
      show_source: false

---

## Troubleshooting

::: pib3.backends.robot.RealRobotBackend.diagnose
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.robot.RealRobotBackend.motors_powered
    options:
      heading_level: 3
      show_source: false

| What happens | Why | What helps |
|---|---|---|
| `ConnectionError` when connecting | wrong address, robot off, or its ROS system still starts | the message says which of these it is; `ping <address>`; wait a minute after switching the robot on |
| `ConnectionError: ... not connected` on a movement | `connect()` was not called | `with Robot(...) as robot:` connects by itself |
| Joints do not move | the servos have no power (pib3 says so if the robot reports it) | switch on "Motor current" in Cerebra |
| `EmergencyStopError` | an emergency stop is active, perhaps from another program | make the robot safe, then `robot.resume()` |
| Joint stops short of its target | the target is outside the range of the joint | pib3 names the limit once; [Calibration](../../getting-started/calibration.md) |
| `speed=` has no effect | ROS mode | `motor_mode="direct"` |
| `get_joint()` returns `None` | the robot did not answer in time | look at the messages above it; raise `timeout=` |

`python -m pib3.tools.list_topics --host <address>` shows what the robot's ROS
system offers at the moment.
