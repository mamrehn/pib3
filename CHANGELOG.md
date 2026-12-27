# Changelog

## Unreleased

- **The emergency-stop button can stand in the Webots world.** If a world has
  one (`DEF NOTAUS`, see *Safety and Emergency Stop*), a click on it in the 3D
  view stops pib, and the STOP window no longer covers the simulation. Every
  other world gets the window as before, and Space works in both.
- The STOP window looks like that button: a yellow box with a round red button.
- In Webots, pib3 creates the robot as a `Supervisor`. This changes nothing for
  a robot without `supervisor TRUE`.

## 0.4.0 (2026-12-27)

Existing programs keep working. What behaves differently is marked **changed**.

### `go_home()` is the robot's rest pose

- **Changed on the real robot:** `go_home()` moves to the robot's own rest
  pose, `Startup/Resting` in Cerebra: the one pib takes when its motor current
  is switched on. It used to move every joint to 0 degrees, the pose that
  Cerebra calls "Calibration": in pib's arm model both arms point sideways
  there. A robot without a stored rest pose still goes to 0, and pib3 says so.
- **Changed in Webots:** the arms hang down (`WebotsBackend.HOME_POSE_RAD`)
  instead of being raised in a V. The zero of `set_joint()` is unchanged.

### The hand goes where you say

- **`robot.move_hand("left", [-350, -200, 400])`** brings the fingertip, the
  palm or a pencil to a place, in mm from the middle of the torso, on the real
  robot and in Webots. `pointing="down"` says where the finger should point.
  The arm keeps out of pib's torso and head. `robot.get_hand_position("left")`
  tells where the hand is.
- **`solve_ik()`** and **`forward_kinematics()`** compute the same without a
  robot. The same question always gets the same answer, within milliseconds,
  and an unreachable place comes with the reason.
- The zero point and the axes are those of the pib SDK: x counts **backwards**.
  The page *Coordinate Systems* has a picture.

### Drawings

- **Changed:** what pib draws looks like the picture. Webots and the arm model
  count shoulders, upper arms and wrists in opposite directions, which pib3 did
  not know, and it led the wrist along the lines instead of the fingertip:
  drawings came out mirrored and distorted. The fingertip now stays within 1 mm
  of the lines, measured in Webots.
- **Compute saved drawings again.** pib3 warns when it reads a file from before.
- **Changed:** pib3 finds a place for the paper where the arm reaches all of
  it, up to 20 x 20 cm. `trajectory.metadata["paper_config"]` tells where it
  is; with `PaperConfig(start_x=..., center_y=...)` you decide.
- New: `PaperConfig(rotation=180)` for somebody who faces pib,
  `IKConfig(pen_length=...)`, `trajectory.duration()`,
  `trajectory.hand_path()`, and a `progress_callback` for
  `generate_trajectory()`.

### Pictures

- **Changed:** a drawn line becomes one stroke along its middle, in one go
  through crossings. It used to become its outline, so pib drew every line
  twice. A filled shape still becomes its outline;
  `ImageConfig(trace="outline")` does that with everything, as before.
- **Changed:** pib3 finds out by itself what is drawn (`threshold="auto"`): on
  photos with a shadow, with pale pencil lines, or light on a dark ground, in a
  frame, and right up to the border of the picture. If a photo shows the table
  around the sheet, the table is left out.
- `ImageConfig(crop=True)` lets the drawing fill the paper, and
  `sketch.to_image()` shows what pib is going to draw.
- Transparent pictures, 16-bit pictures and photos of a phone held upright come
  out right. A file that is damaged or no picture says so.

### More that is new

- **`robot.diagnose()` on the real robot**, and the command `pib3-diagnose`:
  prints what is wrong with the network, the motors and their power, the
  emergency stop, the camera, the AI models and the microphone, and what to do.
- **`PIB3_HOST`:** `Robot()` without an address, the tools and the examples use
  this environment variable. The old default address remains the last resort.
- **`robot.sleep(seconds)`** waits like `time.sleep()`, in Webots in simulated
  time, and ends early with `False` on an emergency stop:
  `while robot.sleep(0.05): ...`
- **Camera:** `frame.save("picture.jpg")`, `frame.age`, a loop over new images
  with `for frame in robot.camera.frames()`, `get_frame(new=True)`. A camera
  that stopped no longer hands out its last image forever (`max_age`).
- **AI results:** body and hand points have names (`pose.left_wrist`,
  `hand.get_keypoint("thumb_tip")`); `FingerAngles.to_joints()`
  turns the angles of a seen hand into positions for pib's fingers.
- **Sound:** `robot.stop_audio()`, `robot.set_volume(percent)`, and the voices
  of the robot, `speak(..., voice="F2")`. In Webots `speak()` takes the same
  arguments now; `language="en"` was an error there.
- **Editors know what `robot` is** after `with Robot(...) as robot:`. VS Code,
  PyCharm and Thonny suggest `robot.camera`, `robot.ai` and `sim.step()`, which
  they did not before. pib3 comes with its type annotations (`py.typed`).
- **Joint groups** wherever several joints are named:
  `robot.get_joints("left_arm")`, `robot.set_motor_settings("head", ...)`, and
  `robot.set_joints({"left_hand": 0, Joint.INDEX_LEFT: 100})` points at
  something.
- `robot.motors_powered`, `Robot(low_latency=...)`,
  `RealRobotBackend.from_config(...)`.
- **`robot.ros`** (`RosConnection`) for own topics and services: `subscribe`,
  `publish`, `call`. Failures raise `ServiceError`, which says whether the
  robot refused or did not answer. `subscribe_*()` return a `Subscription` that
  works with `with` and counts dropped messages.

### Real robot: connection

- A connection that breaks comes back by itself, with its subscriptions.
  `connect()` after `disconnect()` works, two robots in one program work, and
  `disconnect()` leaves no thread behind.
- "Cannot reach the robot" now says whether the address, the network or
  rosbridge is the reason. Commands before `connect()` raise `ConnectionError`
  instead of returning `False` silently.
- Several listeners on one topic no longer remove each other. A slow callback
  gets the newest image instead of a growing backlog, may move the robot, and
  is reported when it raises an error.

### Real robot: motors

- **Changed:** connecting no longer sets all 26 servos to 150 deg/s, and
  `disconnect()` restores the speeds set in Cerebra. Another program's running
  move keeps its speed.
- A blocking move returns when the joint has arrived, also in
  `motor_mode="ros"`, which used to return at once. An emergency stop
  interrupts a command that waits for the robot.
- `set_motor_settings()` changes only the settings you name. It used to
  overwrite the others with defaults, or with zeros.
- If the motors have no power, the first movement says so and names the switch.
- `run_trajectory()` left out joints that were named as in programs
  (`"turn_head"`, `"ELBOW_LEFT"`), without a word. It takes the same names as
  `set_joint()` now.
- A speed close to 0, such as `speed=0.004`, was rounded to 0, and the servos
  take 0 for "as fast as possible".
- `discover_servo_bricklets()` no longer switches a program from
  `motor_mode="ros"` to direct control.

### Emergency stop

- `robot.stop()` directly followed by `robot.resume()` works. The robot sends
  a program its own stop message back, and that stopped it again.
- The STOP window shows every reason, whatever characters it has, and cannot
  hang because of warnings that its window system prints.

### Real robot: sound

- Long recordings and texts arrive completely; texts are spoken once and in
  order. A blocking `speak()` waits until the text is over, and a program that
  ends still says its last words. A program that crashes stops talking.
- Recording works with microphones of other sample rates, has the length you
  asked for, and says so if there is no microphone.
- An emergency stop while a sound is still being prepared counts, too.
- Arrays read from 8- and 32-bit sound files play correctly. 32 bits turned
  into loud noise.
- A robot without a voice of its own reads an English text (`language="en"`)
  with an English voice, not with a German one.

### Webots

- Worlds that were saved with moved joints work: positions are absolute again,
  and left and right are no longer mirrored.
- Two robots in one world, and `disconnect()` followed by `connect()`, work.
- The first `sim.camera.get_frame()` and the first `sim.ai.get_detections()`
  wait for an image, as on the robot. They returned `None` and nothing unless
  the program had called `sim.step()` before.
- The simulated hand model works with mediapipe 1.x.

### Installation

- **344 MB less.** The Robotics Toolbox and `spatialmath` are the extra
  `toolbox` now; only `pib3.dh_model` needs them. `scipy` is no longer needed.
- **Python 3.15 works**, except for the extra `audio`, whose `piper-tts` has no
  release for it yet. New versions of Python are no longer locked out.
- From 2027-02-18 on, no new installation of pib3 would have worked: its
  settings name a licence file that is not there, which setuptools will treat
  as an error by then. The entry is gone.
- `pip install -U` never updated pib3 while its version number stayed the same,
  and pip's cache could hide a new version. The page *Installation* has the
  commands that work.

### Tools

- **Proto to URDF:** every joint in the URDF was turned by 1 radian, and the
  camera was missing. The file in the package is made anew. If your program
  adds that radian, remove it. Without arguments, `convert_proto_to_urdf()`
  converts the pib that pib3 brings along. A comma in a proto file no longer
  keeps the converter busy for ever.

### Examples and documentation

- Loops that turn the head towards something started from the last target and
  ran away, or turned the wrong way. They start from the measured position now.
- `trajectory_playback.py` never ran. It shows the drawing as a picture and says
  where the paper has to lie. New: `hand_positions.py`, and a list of all
  examples.
- Every example and every piece of code on the documentation pages is checked by
  the tests now, and nearly all pages are rewritten.

### Removed

Internal parts that pib3 no longer has, in case a program used them: in
`pib3.trajectory` the URDF solver with its lists of joints (`LEFT_ARM_JOINTS`,
...), in the robot classes `TRAJECTORY_SOURCE_LIMITS_FILE` and
`TRAJECTORY_FRAME_LIMITS`, in `pib3.dh_model` `get_shoulder_position()`, and in
`pib3.tools.proto_converter` the vector functions.

## 0.3.1 (2026-11-30)

### Webots: the simulated servos brake like the real ones

- **No more overshoot.** With `realistic_motion` (the default) the joints
  used Webots' `Motor.setAcceleration`, whose position controller does not
  brake in time: a head move from 0 % to 40 % reached 67 %, swung back to
  26 % and settled after about 3 s, and a move to 100 % went past the
  joint limit. pib3 now runs the servo bricklet's trapezoid itself (150 deg/s,
  150 deg/s² up, 150 deg/s² down, per basic time step, against the joint's
  sensor), and the joint stops at its target. A target that moves closer
  than the joint can stop is passed and approached again, as on the robot.
- **Blocking moves return when the joint has arrived.** `set_joint(...,
  async_=False)` returned `True` while the joint passed the target on its way
  out; readings right after it were wrong (in the course's week-2 table
  30.4° instead of −18°).
- **Timeouts count simulated time** in `set_joint`, `get_joint` and
  `get_joints`. A laptop that simulates slower than real time used to give
  up while the joint was still moving.
- Control loops tuned in the simulator change: the head-follow loop of the
  course settles up to K ≈ 62 (before: overshoot from K = 45, endless
  swinging from 90) and runs away from about K = 400.

## 0.3.0 (2026-10-28)

### Python 3.11 to 3.14 (breaking for 3.10)

`requires-python` is now `>=3.11,<3.15`. Tested on 3.11 and 3.14.

- **3.10 is no longer supported.** It reaches end of life in October 2026;
  pip refuses to install pib3 0.3.0 on it.
- **3.14 is supported.** `roboticstoolbox-python` has compiled wheels for it
  since 1.4.0, the new floor. The docs now send Windows users to 3.14 instead
  of 3.13.
- **3.15 stays out.** There pip installs roboticstoolbox's pure-Python wheel,
  which works but makes the IK about 25x slower.

### pib-backend's b3 fork: YOLO26s by default, keypoint confidence

pib3 now targets `mamrehn/pib-backend`, branch `develop` (the same commit as
`b3-develop`): pib-rocks' `develop` plus the YOLO26 models, keypoint confidences, a latency fix for the
YOLO detectors and the `/audio_playback` topic. Its model release carries the
blobs.

- **YOLO26s is the default.** `AIModel.YOLO26S` (detection) and
  `AIModel.POSE_YOLO` (pose, also `POSE_YOLO26S`) are the small models:
  COCO mAP 48.6 / 63.0 against 40.9 / 57.2 for nano, at about 12 results/s
  on the camera. `AIModel.YOLO26N` and the new `AIModel.POSE_YOLO26N` are the
  twice-as-fast nano fallbacks. **`POSE_YOLO` changed model** (nano to
  small). Old nano names (`"yolov6n"`, `"yolov8n"`, ...) map to `YOLO26N`, the
  others to `YOLO26S`.
- **`Keypoint.confidence` is real.** The robot sends `keypoint_score` per
  keypoint and the simulation passes ultralytics' values on; until now every
  keypoint read 1.0, so a check like "is the wrist visible?" always passed.
  A robot whose backend predates the field still reads 1.0.
- **`AIModel.HAND` is `hand_tracking_fast`.** pib-backend replaced its two
  hand chains with one that computes the hand crops on the camera
  (PR-1961). It needs 9 of the camera's 16 cores, publishes on
  `detections/hand_tracking_fast` and sends the same hand message. The robot
  no longer lists `hand_tracking_mp`, the old value; it still starts as a
  string, and the simulation still accepts it.
- **Model starts no longer time out after 5 s.** rosbridge gives up on a
  service call after 5 s unless the call names a timeout, and roslibpy
  never does; the camera answers only after its rebuild. `/start_model` and
  `/stop_model` now carry the caller's timeout, and the default for
  `set_model`, `start_model` and `stop_model` is 90 s, the value
  pib-backend asks clients for. A robot that never answers still makes
  pib3 look at `/list_models`, as before.
- **Withdrawn upstream:** `AIModel.FACE_MESH` and `AIModel.FACE_LANDMARKS`
  are gone; pib-backend took both models off its camera list (PR-1957).
- **A crashed script's model is released.** `set_model()` also releases this
  owner's hold on any other running model, and `stop_model(model)` asks the
  robot even for a model this run did not start. The robot keeps a hold until
  its owner releases it.
- **The default owner names the machine:** `pib3-<user>@<computer>-<hash of
  the network card>`, so virtual machines cloned from one image no longer
  share (and stop) each other's models.
- **A failed restart keeps a held model.** A second `start_model()` of a
  running model that fails (for example, the connection drops) no longer
  forgets the model while the robot keeps running it.
- **Simulation matches the robot's threshold:** detections below 0.5
  confidence are dropped, as in the robot's YOLO archives (was 0.25).
- Polling `/list_models` after a slow start no longer logs a warning per poll.
- **YOLO26m on the laptop.** `AIModel.YOLO26M` and `AIModel.POSE_YOLO26M` run
  in the simulation (`yolo26m.pt`, `yolo26m-pose.pt`) as the more accurate
  choice on request (s stays the default); they are `LAPTOP_ONLY_MODELS`, and `robot.ai`
  refuses them without asking the robot (4 results/s on the OAK-D).
  `pib3.backends.sim_ai.inference_ms(model)` measures one frame on this
  computer, to pick s, m or n.
- **Weights offline.** The simulation loads weights from `$PIB3_WEIGHTS_DIR`,
  the running script's folder or the working directory before ultralytics
  downloads them.

### Robot AI, camera and IMU follow pib-backend `develop` (breaking)

The camera node of pib-rocks' `pib-backend` `develop` has its own model
interface (a model store, `/start_model` with an owner, one `DetectionArray`
topic per model). pib3 used the interface of an older backend branch
(`ai_cam_topics`); it now speaks the upstream one.

- **`robot.ai` runs models by id.** `AIModel` values are the model ids of the
  store: `YOLO26S`, `YOLO26N`, `POSE_YOLO`, `POSE_YOLO26N`, `HAND`, `FACE`,
  `EMOTION`, `HEAD_POSE`, `QR_CODE`; any other id works as a string.
  `set_model()` stops this client's other models and starts the new one;
  `start_model()` / `stop_model()` run several at once; `models`,
  `available_models()` and a `model=` argument on the getters are new. Each
  start or stop rebuilds the camera pipeline (seconds).
- **Models are shared by owner.** A model runs while any client holds it, so
  scripts, cerebra and the web programs no longer switch each other's models.
  The owner is `pib3-<user>@<computer>-<machine>` (`Robot(ai_owner=...)`),
  stable on purpose so a crashed script's model is released by its next run.
  `disconnect()` releases every model.
- **A start that outlasts rosbridge's service timeout** (about 5 s, a rebuild
  takes longer) is no longer reported as failed: pib3 asks `/list_models`.
- **`Detection` carries keypoints and scalars** (`det.keypoints[i].name`,
  `det.scalars["yaw"]`), so face, emotion, head-pose and QR models come back as
  detections. Coordinates are normalized from the pixels the robot sends.
- **Finger angles are measured in pixel space.** On a 16:9 frame a 90° bend
  read 121° from normalized coordinates.
- **Simulation parity.** `sim.ai` has the same methods and runs models
  together. A failed `set_model` no longer leaves the old model selected with
  nothing behind it.
- **Removed**, with the replacement: `switch_ai_model()` →
  `start_ai_model()`; `set_ai_config()` (confidence and segmentation mode are
  baked into the model archive; the robot has no segmentation);
  `subscribe_current_ai_model()` → `subscribe_ai_status()`;
  `subscribe_camera_legacy()` / `subscribe_camera_errors()` (the topics are
  gone); `parse_ai_result()` → `parse_detection_message()`; `AiModelType`;
  `set_imu_frequency()` raises (the IMU streams at a fixed 100 Hz).
  `subscribe_ai_detections(callback)` is now
  `subscribe_ai_detections(model, callback)` and delivers `DetectionArray`
  messages. Old model names (`"yolov6n"`, `"yolo26n"`, `"pose"`, `"hand"`, ...)
  are remapped with a `DeprecationWarning`.
- **Camera and IMU topics** are the node's own: `/camera_topic`, `/imu`,
  `/quality_factor_topic`, `/timer_period_topic`, `/size_topic`. `"full"` IMU
  data is the whole `sensor_msgs/Imu` message. The frame is 1280×720; keep any
  resolution 16:9.
- **Depth** now exists only while no model runs; the docs say so.

What this needs and what is not verified:

- The robot must run `mamrehn/pib-backend` `develop` at e40178af or newer, with
  its model release installed (`./setup/setup-pib.sh --models`), and update in
  the develop channel; the release channel installs pib-rocks' releases, which
  lack the YOLO26 models. Older commits of the fork have a `hand_tracking_fast`
  that cannot run on the camera. A robot without a model answers
  `set_model(...)` with `False` and a list of what it has.
- pib3 does not need cerebra. `mamrehn/cerebra` `develop` draws the YOLO26 pose
  skeleton, hides the keypoints the model scores as not visible and names the
  YOLO26 models in its model list.
- Nothing here was run against a robot's camera node. Tested: the parsers with
  messages built by the backend's own code, the service and topic calls with a
  fake rosbridge, the models on an OAK-D Lite on a laptop. The hand chain
  `hand_tracking_fast` (`AIModel.HAND`) has not run on a camera yet, not even
  at pib-backend; the oldest chain, `hand_tracking`, measured 1.0 result/s
  on a robot.

## 0.2.0 (2026-10-05)

### Emergency stop that works on every laptop

- **The old Numpad-0 stop never fired.** `KeyCode.from_vk(96)` is a Windows
  key code, and pynput also compares the scan code (Windows) or X11 symbol
  (Linux), so it never matched a real key press. On macOS it matched **F5**
  instead. Keys are now matched per platform (`pib3.safety.key_names`).
- **Default keys: Space, Esc, Numpad-0, Pause.** Every laptop has Space and
  Esc.
- **`stop()` now stops.** It used to set a flag that only trajectories and
  sequences checked. A blocking `set_joint()`, `go_home()` or any
  fire-and-forget command kept moving, and later commands still went out.
  Now `stop()` freezes every servo where it is (deceleration briefly 0, so the
  bricklet does not brake through a 75° overshoot) and **latches**: further
  motion commands raise `pib3.EmergencyStopError` until `resume()`. Running
  waits, trajectories and sequences end at once.
- **No toggle.** Pressing the key again no longer resumes. A panicked double
  press used to restart the robot.
- **Ctrl+C freezes the robot** before the usual `KeyboardInterrupt`. Works
  everywhere, no permissions needed.
- **On-screen STOP window**, its own process, always on top. It opens when
  the stop arms and is the visible sign that it is armed; it lists the
  triggers that work on this computer (click, Space, Esc, Ctrl+C; in Webots
  "Space in the 3D view"), turns grey after a stop, and follows the system
  language (German/English, `PIB3_LANG`). It takes no focus and ignores
  Enter. `stop_button="auto"` shows it only where the keys cannot work.
- **Teacher's remote stop:** `pib3-estop --host <robot> [--host ...]
  [--window] [--relax]`. It freezes the servos via the robot's Tinkerforge
  daemon and latches the stop in every pib3 program connected to that robot.
- **The stop arms itself with a program's first motion command.** A program
  that only reads the camera (a camera station, or a perception script next to
  a robot another group drives) never grabs keys, and its Ctrl+C or crash does
  not freeze someone else's arm.
- **One stop halts the whole robot.** Every pib3 program connected to a robot
  latches when any of them stops (two groups drive the two arms of one pib).
  Programs that never moved latch without freezing again.
- **Webots has the stop too, for practice:** Space while the 3D view has focus,
  read from Webots' own keyboard device, so typing in the editor while the
  simulation runs never stops it and no permission is needed. Webots does not
  pass Esc to controllers (measured), so Space is the key in both worlds.
- A crash or Ctrl+C inside `with Robot(...)` freezes the motors, if this
  program moved them. Before, the bricklets finished the last move after the
  program had died.
- Ctrl+C keeps its meaning: the handler freezes the motors and then passes
  the signal on, so `KeyboardInterrupt` cancels the program as before (tested
  with a real SIGINT). Programs that never moved the robot are untouched, and
  the key hook never listens for Ctrl+C.

### Real robot

- **ROS motor mode moved only one joint per trajectory waypoint.** The
  robot's `motor_control` node zips `joint_names` with one point per joint;
  pib3 sent one point carrying all positions. Fixed
  (`joint_trajectory_message`). `set_joints()` in ROS mode now sends one
  request instead of one per joint (`go_home()`: 1 instead of 26 round trips).
- **Direct mode follows the robot's own motor table** (pib-api
  `GET :5000/motor`): exact bricklet UID and pin per motor (no stack-position
  heuristic, no hard-coded UIDs of one robot), the `invert` flags and the
  rotation ranges, applied exactly like the robot's ROS node does. Before,
  an inverted motor moved the other way than in Cerebra, and direct mode
  ignored the robot's ranges (e.g. head tilt ±45°). Falls back to
  auto-discovery when pib-api is unreachable.
- **Speed no longer depends on history.** Every command sets its velocity
  (`speed=` or `robot.default_speed`, 150 deg/s). Before, the slow
  `go_home()` (10 deg/s) stuck to every later move, including trajectories.
- `speed=0` (to the bricklet: full speed) and negative speeds raise.
- Docs no longer claim `get_joint()` reads a potentiometer: it reads the
  bricklet's commanded ramp position.

### Simulation (Webots)

- **The twin moves like the robot:** 150 deg/s, ramped with 150 deg/s², and
  `speed=` is honoured. The proto's motors turned at 20 rad/s (≈ 1150 deg/s)
  with no ramp, about eight times faster than the robot, and `speed` was
  ignored. `WebotsBackend(realistic_motion=False)` restores the old motors.
- `get_joint(..., timeout=0)` reads at once without stepping, like the robot.
  Control loops must start from this measured position: with ramped motion,
  adding `K * error` to the last *command* every step winds up and loses the
  target (measured in the course world for K = 10 to 45).
- A stop from another thread (key, button) is applied on the controller's
  thread; Webots' API is not thread-safe.
- `step_ms` was never used; it is documented as such.

### Motion API (both backends)

- Unknown joint names raise with a suggestion (`'elbow_lft'` → "Did you mean
  'elbow_left'?"); enum names like `"TURN_HEAD"` or `"index_left"` work. A
  typo used to be reported as "not calibrated", or failed silently on ROS.
- Unknown units raise; `"degree"`, `"degrees"`, `"°"`, `"%"`, `"radians"` are
  accepted. `unit="degree"` used to be treated as percent without a word.
- NaN, infinity and non-numbers raise.
- Targets outside a joint's range are clamped to the limit (one hint per
  joint) and a blocking call returns `False`. The bricklet allows ±90° on
  every channel, so e.g. the elbow (−45°) was not protected.
- Blocking calls derive their timeout from speed and range. A fixed 2 s used
  to report slow moves (e.g. 90° at 30 deg/s) as failed.
- `run_trajectory()` first moves to the start pose at 30 deg/s and waits
  (`approach_speed=`), clamps out-of-range waypoints, and streams on a fixed
  schedule (`set_joints_sequence()` too). Before, the start of a drawing was
  smeared along the way to it, and command time stretched the playback.
- `get_joints(Joint.X)` with a single joint works.

### Perception, drawing, IK

- `get_detections()` returns segmentation results. The robot publishes them
  as `"instance-segmentation"`, which was filtered out.
- `image_to_sketch()` keeps the aspect ratio. Non-square images were squeezed
  into a square.
- Closed contours are drawn closed (a circle had a gap), and corner points are
  no longer duplicated.
- IK rejects solutions outside the motors' range. Its fallback attempts run
  without joint limits and could return e.g. an elbow past −45°.
- `MOTOR_GROUPS` / `DEFAULT_MOTOR_SETTINGS` live in `pib3.types`;
  `set_motor_settings()` no longer imports roboticstoolbox.

### Tests

163 tests, all without hardware (`tests/test_safety.py`,
`tests/test_backend_api.py` are new). `tests/test_low_latency.py` is a
hardware script and no longer collected. The STOP window was checked with a
real click under Xvfb, and the course self-test passes 6/6 in headless
Webots R2025a with realistic motion.

### Course material

Updated in the curriculum repository (see its `REDAKTION.md`, Durchgang 10):
the Notaus wording everywhere (page, poster, H5P, kurslib, plans), a
"practise the stop" check in the Webots self-test, week 3 reworked to
`kopf = ist + K * fehler` with a re-measured gain table, and the book chapters
and exam items that claimed `speed=` stays set on the servo.

### Known issues, not changed

- Head tilt is ±45° in both limit files now (was −45..+70°), matching the
  range the pib backend configures. The Webots proto still allows +70°.
- The calibration tool writes into the installed package, so a reinstall
  loses the calibration, and robots calibrated from one laptop share one
  file. Documented in the calibration guide; not changed.
- On connect, direct mode sets every servo channel to 150 deg/s and
  150 deg/s². That also changes Cerebra's speeds (fingers 1000 deg/s, upper
  arm rotation 100 deg/s) until the robot restarts.
- `get_detections()` returns every buffered frame unless `latest_only=True`.
- `mediapipe >= 1.0` removed `mp.solutions`, so the simulated hand model fails.
- Old python-build-standalone builds (uv's CPython 3.13.4/3.13.5 for Linux)
  link Tk 8.6 statically and abort on the first widget, so the STOP button
  cannot open there. Fixed upstream in later builds (3.13.15 ships Tk 9 and
  works); pib3 names the fix (`uv python upgrade`, recreate the venv).
- `joint_limits.yaml` and `robot_limits.yaml` are unused and contradict the
  files in use.
- The default host `172.26.34.149` is one particular robot.
- `speak()` defaults to German, `play_audio_from_speech()` to English.
