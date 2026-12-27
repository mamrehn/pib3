# Tools

Small programs around the robot, to start in a terminal.

## Emergency stop (teacher tool)

Freeze one or more robots from any laptop on the robot's network. It stops
every servo directly through the robot's Tinkerforge daemon and latches the
stop in every pib3 program connected to the robot.

```bash
pib3-estop --host 192.168.0.11               # or: python -m pib3.tools.estop ...
pib3-estop --host pib-01 --host pib-02       # several robots
pib3-estop --host pib-01 --window            # a STOP button for these robots
pib3-estop --host pib-01 --relax             # servos off - arms drop!
pib3-estop                                   # the robot in PIB3_HOST
```

See [Safety & Emergency Stop](../getting-started/safety.md).

## What is wrong with my robot?

Checks a robot without a program: the connection, the motors and their power,
the emergency stop, the camera, the AI models and the microphone. It moves
nothing, and says what to do about each problem.

```bash
pib3-diagnose --host 172.26.34.149           # or: python -m pib3.tools.diagnose ...
```

In a program, `robot.diagnose()` prints the same report.

## Topics of the robot

Lists the ROS topics the robot offers, with their types; `--filter` picks some.

```bash
python -m pib3.tools.list_topics --host 172.26.34.149 --filter camera
```

## Proto to URDF Converter

pib is described in the format of Webots, `.proto`. Programs such as RViz,
PyBullet or the Robotics Toolbox read URDF. pib3 brings pib along in both, in the
folder `pib3/resources`; you need the converter only if you change the proto, or
want the file in another place:

```bash
python -m pib3.tools.proto_converter                          # writes pib_model.urdf
python -m pib3.tools.proto_converter my_pib.proto my_pib.urdf
```

The same in Python:

```python
from pib3.tools import convert_proto_to_urdf

urdf = convert_proto_to_urdf("my_pib.proto", "my_pib.urdf")
print(urdf.count("<link name="), "links")
```

Joints keep their names, limits and angles: 0 in the URDF is 0 of the motor in
Webots.

!!! warning "Files from before pib3 0.4"
    Every joint in them is turned by 1 radian, and the camera is missing. Convert
    again.

| In Webots | In the URDF |
|-----------|-------------|
| `Solid` | `<link>`; without a joint, a fixed one connects it |
| `HingeJoint` | `<joint type="revolute">`, without limits `"continuous"` |
| `Shape` with a `Mesh` | `<visual>` and `<collision>` |
| `Physics` | `<inertial>` |
| `minPosition`, `maxPosition`, `maxTorque`, `maxVelocity` | `<limit>` |

::: pib3.tools.proto_converter.convert_proto_to_urdf
    options:
      show_root_heading: true
      show_source: true

## Calibration Tool

For calibrating joint limits on the real robot, see the [Calibration Guide](../getting-started/calibration.md).
