# AI and Camera Subsystems

`robot.camera` fetches images, `robot.ai` runs AI models on them. Both work the
same on the real robot and in Webots (`sim.camera`, `sim.ai`).

```python
from pib3 import AIModel, Robot

with Robot(host="172.26.34.149") as robot:
    robot.camera.get_frame().save("what_pib_sees.jpg")

    robot.ai.set_model(AIModel.YOLO26S)
    while robot.sleep(0.05):                       # until Ctrl+C or a stop
        for thing in robot.ai.get_detections(latest_only=True):
            print(f"{thing.label}: {thing.confidence:.0%} at {thing.bbox.center}")
```

---

## AISubsystem (`robot.ai`)

Runs AI models on the robot's camera and returns their results as Python objects.

!!! warning "`latest_only=True` in loops"
    Without it the getters return the results of **every** image since the
    camera started, up to 100: one person appears a hundred times, and a loop that
    takes the first one acts on the oldest image. pib3 says so once.

::: pib3.backends.camera.AISubsystem.set_model
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.camera.AISubsystem.get_detections
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.camera.AISubsystem.get_hand_landmarks
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.camera.AISubsystem.get_poses
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.camera.AISubsystem.start_model
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.camera.AISubsystem.stop_model
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.camera.AISubsystem.stop
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.camera.AISubsystem.available_models
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.camera.AISubsystem.model
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.camera.AISubsystem.models
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.camera.AISubsystem.fps
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.camera.AISubsystem.avg_latency_ms
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.camera.AISubsystem.clear
    options:
      heading_level: 3
      show_source: false

### Several models at once

The camera has 16 processing cores. Each model takes a fixed number of them (see
the [table](#aimodel-enum)), so two or three models fit together:

```python
robot.ai.start_model(AIModel.YOLO26S)
robot.ai.start_model(AIModel.HAND)               # both run; HAND is the current one

things = robot.ai.get_detections(latest_only=True, model=AIModel.YOLO26S)
hands = robot.ai.get_hand_landmarks(latest_only=True)       # the current model
```

### Who runs which model

A program asks the robot for a model and names itself as its *owner*
(`pib3-<user>@<computer>-<machine>`, or `Robot(ai_owner="group-3")`). The model
runs as long as any owner wants it. That is why a script, Cerebra and the group
next to you do not switch each other's models off.

!!! note "Starting or stopping a model takes a few seconds"
    The camera builds its pipeline anew. Images and motion sensor pause, unless
    another owner already runs the model. While any model runs the camera
    measures no distances (see [Depth](#depth)).

---

## CameraSubsystem (`robot.camera`)

Fetches images. pib3 subscribes to the camera with the first call and
unsubscribes at the end.

::: pib3.backends.camera.CameraSubsystem.get_frame
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.camera.CameraSubsystem.frames
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.camera.CameraSubsystem.get_frames
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.camera.CameraSubsystem.frame_count
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.camera.CameraSubsystem.configure
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.camera.CameraSubsystem.stop
    options:
      heading_level: 3
      show_source: false

!!! warning "Keep the image 16:9"
    The camera sends 1280×720 by default. The AI models read the same image, and
    the camera refuses to feed them one of another shape, so use sizes such as
    1280×720 or 640×360. A new size restarts the camera's pipeline; quality and
    frame rate do not.

### Depth

The camera compares its two outer black-and-white lenses to measure distances
(about 0.8 m to 12 m). It does so while **no AI model runs**, because both
together are too much for its processor. After `robot.ai.stop()` distances are
back within a few seconds. A program therefore cannot ask for the distance of an
object while the detector runs; measure first, or stop the model.

::: pib3.backends.camera.CameraSubsystem.get_depth_frame
    options:
      heading_level: 4
      show_source: false

::: pib3.backends.camera.CameraSubsystem.get_distance_at_px
    options:
      heading_level: 4
      show_source: false

---

## AIModel Enum

Type-safe names for the models of the robot's model store (pib-backend, `models/manifest.yaml`). The enum value is the model id that `/list_models` reports and that cerebra shows.

```python
from pib3 import AIModel
```

| Enum value | Model id | Task | Cores |
|------------|----------|------|-------|
| `AIModel.YOLO26S` | `yolo26s_coco_512x288` | Object detection, 80 COCO classes (default) | 4 |
| `AIModel.YOLO26N` | `yolo26n_coco_512x288` | Object detection, faster and less accurate | 4 |
| `AIModel.POSE_YOLO` (also `POSE_YOLO26S`) | `yolo26s_pose_coco_512x288` | Body pose, 17 COCO keypoints (default) | 4 |
| `AIModel.POSE_YOLO26N` | `yolo26n_pose_coco_512x288` | Body pose, faster and less accurate | 4 |
| `AIModel.YOLO26M`, `AIModel.POSE_YOLO26M` | `yolo26m_coco_512x288`, `yolo26m_pose_coco_512x288` | More accurate, **laptop (simulation) only** | - |
| `AIModel.HAND` | `hand_tracking_fast` | Hand landmarks, 21 points per hand | 9 |
| `AIModel.FACE` | `face_detection_yunet_160x120` | Face boxes | 4 |
| `AIModel.EMOTION` | `emotion_recognition_crop` | Emotion (one probability per emotion in `det.scalars`) | 8 |
| `AIModel.HEAD_POSE` | `head_pose_estimation_crop` | Head `yaw`, `pitch`, `roll` in `det.scalars` | 8 |
| `AIModel.QR_CODE` | `qr_code_detection_384x384` | QR code boxes | 4 |

`AIModel.YOLO26M` and `POSE_YOLO26M` are in `LAPTOP_ONLY_MODELS`: on the OAK-D YOLO26m reached 4 results/s, so the robot's store does not have it, and `robot.ai` refuses them without asking the robot.

pib-backend withdrew the face mesh (`facemesh_crop`) and the 68 facial landmarks (`facial_landmarks_68_crop`) from its camera model list (PR-1957), so `AIModel` no longer names them.

!!! warning "Hand tracking speed is unknown"
    `AIModel.HAND` is `hand_tracking_fast`, which replaced the backend's two older hand chains (pib-backend PR-1961). It computes the hand crops on the camera, so no frame waits for the robot's computer; that wait is what held the oldest chain, `hand_tracking`, to **1.0 result/s** on a robot. Nobody has measured `hand_tracking_fast` on a camera yet, pib-backend included; its first version could not have run there at all (PR-1970 fixed the tensor access on the device). A hand-mirroring program needs several results per second: check `robot.ai.fps` on your robot before relying on it.

    The older chains `"hand_tracking_mp"` and `"hand_tracking"` still start as strings and publish on the shared topic `detections/hand_tracking`. The robot no longer lists them, so `available_models()` does not show them.

Any other model id works as a plain string; `robot.ai.available_models()` lists what the robot has. The model ids and core counts come from the backend's manifest and were not all measured by pib3; `available_models()` reports the numbers the robot itself uses.

!!! warning "The YOLO26 models come with pib-backend's b3 fork"
    The four YOLO26 models are Ultralytics builds (AGPL-3.0) at 512×288, the camera's 16:9. pib-backend's b3 fork (`mamrehn/pib-backend`, branch `b3-develop`) lists them and provisions them from its model release (`setup/setup-pib.sh --models`). On a robot without them, `set_model` returns `False` and logs the models the robot does offer, for example `yolov6n_coco_640x640` (pib-rocks' detector, 640×640, same COCO classes).

!!! note "Speed and accuracy on the OAK-D Lite"
    Measured with the camera node's own chain on an OAK-D Lite (laptop, USB 3); COCO accuracy (mAP50-95) is Ultralytics' figure at 640×640.

    | Model | Accuracy | Results/s | Age of a result |
    |-------|----------|-----------|-----------------|
    | `YOLO26S` | 48.6 | 12.6 | 0.22 s |
    | `YOLO26N` | 40.9 | 25.2 | 0.15 s |
    | `POSE_YOLO` | 63.0 | 11.6 | 0.25 s |
    | `POSE_YOLO26N` | 57.2 | 21.9 | 0.16 s |

    The camera itself parses the results, so the robot's Raspberry Pi only forwards them; these rates are the ceiling there. They were not measured on a robot.

!!! tip "Hidden keypoints"
    A pose model also places keypoints it cannot see, such as a wrist behind the back, and gives them a low `keypoint.confidence`. Check it before using a point: `if wrist.confidence > 0.5: ...`. Robots on an older backend send no confidences; pib3 then reports 1.0.

### Retired names

These were exposed by earlier versions of this SDK. `set_model()` remaps them with a `DeprecationWarning`, on the robot and in the simulation:

| Old name | Now uses |
|----------|----------|
| `"yolo26n"`, `"yolov6n"`, `"yolov10n"`, `"yolov8n"`, `"yolo11n"` | `AIModel.YOLO26N` |
| `"yolo26s"`, `"yolo11s"`, `"mobilenet-ssd"` | `AIModel.YOLO26S` |
| `"pose_yolo"`, `"pose_hrnet"`, `"pose"` | `AIModel.POSE_YOLO` |
| `"pose_yolov8"` | `AIModel.POSE_YOLO26N` |
| `"hand"` | `AIModel.HAND` |
| `"face"` | `AIModel.FACE` |
| `"yolov8n-seg"`, `"deeplabv3"`, `"fastsam"` | `"segmentation"` (simulation only) |

The robot never had segmentation, gaze, line or person-only models in this store; they were part of an earlier backend branch.

!!! note "Simulation"
    The Webots backend (`sim.ai`) has the same methods and runs ultralytics or MediaPipe on your laptop instead of the OAK-D: `YOLO26S` → `yolo26s.pt`, `YOLO26N` → `yolo26n.pt`, `YOLO26M` → `yolo26m.pt`, `POSE_YOLO` → `yolo26s-pose.pt`, `POSE_YOLO26N` / `POSE_YOLO26M` → `yolo26n-pose.pt` / `yolo26m-pose.pt`, `HAND` → MediaPipe, `"segmentation"` → `yolo26n-seg.pt` (simulation only, with `det.mask_rle`). Use s by default; n on a laptop that is too slow for it, m when you want more accuracy. On a laptop CPU one frame took 38 / 86 / 212 ms (n / s / m); `pib3.backends.sim_ai.inference_ms(model)` measures it on yours. Weights are loaded from `$PIB3_WEIGHTS_DIR`, the running script's folder or the working directory before ultralytics downloads them. It also takes a weights file name directly (`"yolo26l.pt"`) and `"recognition"` for Webots ground truth. Faces, emotion, head pose and QR codes have no simulated equivalent. Models run together, each inferring on every rendered frame.

---

## Type Reference

Positions are **normalized**: 0 to 1 across the width and the height of the
image, whatever its size. `to_pixels(width, height)` converts them.

::: pib3.backends.camera.Detection
    options:
      heading_level: 3
      show_source: false

```python
thing.label                     # "person"
thing.confidence                # 0.92
thing.bbox.center               # (0.5, 0.3)
thing.bbox.to_pixels(640, 480)  # (x1, y1, x2, y2)
thing.scalars["yaw"]            # head pose model: degrees
```

::: pib3.backends.camera.BoundingBox
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.camera.HandLandmarks
    options:
      heading_level: 3
      show_source: false
      members: [get_keypoint, wrist_position]

::: pib3.backends.camera.FingerAngles
    options:
      heading_level: 3
      show_source: false

```python
percent = hand.finger_angles.to_servo_values()     # {"index": 75.0, "middle": 80.0, ...}
robot.set_joint("index_left_stretch", percent["index"], async_=True)
```

::: pib3.backends.camera.PoseKeypoints
    options:
      heading_level: 3
      show_source: false
      members: [get_keypoint]

::: pib3.backends.camera.Keypoint
    options:
      heading_level: 3
      show_source: false

::: pib3.backends.camera.CameraFrame
    options:
      heading_level: 3
      show_source: false
      members: [to_numpy, save, to_jpeg, age, timestamp]

::: pib3.backends.camera.AIModelInfo
    options:
      heading_level: 3
      show_source: false
      members: false

---

## Without the subsystems

For a program with callbacks of its own the robot has
[`subscribe_ai_detections()`](backends/robot.md#ai-detection) and
[`subscribe_camera_image()`](backends/robot.md#camera). These two collect what
such a subscription delivers and hand it out with the same getters:

::: pib3.backends.camera.AIDetectionReceiver
    options:
      heading_level: 3
      show_source: false
      members: false

::: pib3.backends.camera.CameraFrameReceiver
    options:
      heading_level: 3
      show_source: false
      members: false

---

## Complete Example

pib imitates your fingers:

```python
from pib3 import AIModel, Robot

FINGERS = ("index", "middle", "ring", "pinky")

with Robot(host="172.26.34.149") as robot:
    if not robot.ai.set_model(AIModel.HAND):
        raise SystemExit("This robot cannot run the hand model.")

    while robot.sleep(0.05):                       # until Ctrl+C or a stop
        for hand in robot.ai.get_hand_landmarks(timeout=1.0, latest_only=True):
            side = hand.handedness.value           # "left", "right" or "unknown"
            if side == "unknown":
                continue
            percent = hand.finger_angles.to_servo_values()
            robot.set_joints(
                {f"{finger}_{side}_stretch": percent[finger] for finger in FINGERS},
                async_=True,
            )
```

---

## See Also

- [Camera, AI, and IMU Tutorial](../tutorials/camera-ai-imu.md) - step by step
- [Real Robot](backends/robot.md) - the layer underneath
- [Webots Simulation](backends/webots.md#simulated-perception) - the same in the simulation
