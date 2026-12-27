# Unit Conventions

Joint angle units and conversions across different components.

## Unit Summary

| Context | Unit | Range (typical) |
|---------|------|-----------------|
| Canonical (Trajectory/Webots) | radians | -π/2 to +π/2 |
| User API (default) | percentage | 0% to 100% |
| Real robot (ROS, servo bricklets) | centidegrees | -9000 to +9000 |

## Percentage System

The percentage system provides an intuitive interface for joint control:

- **0%**: one end of the joint's range (fingers closed, head far left)
- **50%**: the middle
- **100%**: the other end (fingers open, head far right)

```python
from pib3 import Robot, Joint

with Robot() as robot:
    # Move to middle position
    robot.set_joint(Joint.ELBOW_LEFT, 50.0)

    # From one end of its range to the other
    robot.set_joint(Joint.ELBOW_LEFT, 0.0)
    robot.set_joint(Joint.ELBOW_LEFT, 100.0)
```

!!! note "What 0 and 100 mean on your robot"
    pib3 ships the ranges that the robot's own software uses. A robot whose
    joints reach less far can be [calibrated](../getting-started/calibration.md).

### Conversion Formula

```python
def percent_to_radians(percent, min_rad, max_rad):
    """Convert percentage to radians."""
    return min_rad + (percent / 100.0) * (max_rad - min_rad)

def radians_to_percent(radians, min_rad, max_rad):
    """Convert radians to percentage."""
    return ((radians - min_rad) / (max_rad - min_rad)) * 100.0
```

## Radians

Direct angular control in radians:

```python
from pib3 import Robot, Joint
import math

with Robot() as robot:
    # Set exact angle
    robot.set_joint(Joint.ELBOW_LEFT, math.pi / 4, unit="rad")  # 45 degrees

    # Read in radians
    pos = robot.get_joint(Joint.ELBOW_LEFT, unit="rad")
    print(f"Elbow at {math.degrees(pos):.1f} degrees")
```

## Canonical Format (Webots)

The canonical format uses **Webots motor radians** directly. This is the native format for Webots simulation and the internal storage format for trajectories.

Webots motors use sensible radian ranges (e.g., -π/2 to +π/2 for the head motor).

The `WebotsBackend` therefore uses them as they are. Only the fingers differ between the two robots: in Webots they bend from 0 (open) to π/2 (closed), on the real robot from +π/2 (open) to -π/2 (closed). Percent means the same on both, and `run_trajectory()` converts the fingers.

## Real Robot (ROS) Format

The real robot expects positions in **centidegrees** (hundredths of a degree):

```
centidegrees = degrees(radians) * 100
centidegrees = radians * (180 / π) * 100
```

### Example Conversions

| Radians | Degrees | Centidegrees |
|---------|---------|--------------|
| 0.0 | 0° | 0 |
| π/4 | 45° | 4500 |
| π/2 | 90° | 9000 |
| π | 180° | 18000 |

`Robot` converts by itself; you only see centidegrees in raw ROS messages.

## Trajectory Format

Trajectories are stored in **canonical Webots motor radians**:

```json
{
  "format_version": "1.0",
  "unit": "radians",
  "coordinate_frame": "webots",
  "waypoints": [
    [0.5, 1.2, 0.8, ...],
    [0.6, 1.3, 0.9, ...]
  ]
}
```

Backends convert to their native format when executing:

- **Webots**: uses the waypoints directly
- **Real robot**: converts the fingers to its own range, then everything to centidegrees

## Code Examples

### Working with Different Units

```python
from pib3 import Robot, Joint
import math

# Both backends support the same API
def demonstrate_units(backend):
    # Percentage (recommended for most uses)
    backend.set_joint(Joint.ELBOW_LEFT, 50.0)
    pos_pct = backend.get_joint(Joint.ELBOW_LEFT)
    print(f"Percentage: {pos_pct:.1f}%")

    # Radians (for precise control)
    backend.set_joint(Joint.ELBOW_LEFT, math.pi / 3, unit="rad")
    pos_rad = backend.get_joint(Joint.ELBOW_LEFT, unit="rad")
    print(f"Radians: {pos_rad:.3f}")

# Works the same with pib3.Webots()
with Robot(host="172.26.34.149") as robot:
    demonstrate_units(robot)
```

### Manual Conversion

Rarely needed: read the position in the other unit instead. If you do need the ranges:

```python
import math
from pib3.backends.base import load_joint_limits

limits = load_joint_limits("joint_limits_robot.yaml")      # or joint_limits_webots.yaml
elbow = limits["elbow_left"]                               # {"min": ..., "max": ...} in radians

percent = 75.0
radians = elbow["min"] + percent / 100 * (elbow["max"] - elbow["min"])
print(f"{percent}% = {radians:.3f} rad = {math.degrees(radians):.1f}°")
```
