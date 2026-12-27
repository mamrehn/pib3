# Tutorials

Step by step, with programs to try. You need [pib3](../getting-started/installation.md),
a little Python, and a pib: the real one, or [the one in Webots](../api/backends/webots.md).

```mermaid
graph LR
    A[Quick Start] --> B[Controlling the Robot]
    B --> C[Camera, AI & IMU]
    B --> D[Image to Trajectory]
    D --> E[Working with Sketches]
    D --> F[Custom Configurations]
    B --> G[Low-Latency Mode]
```

## Moving

### [Controlling the Robot](controlling-robot.md)

Start here. Move joints in percent or degrees, fast and slowly, save poses, and use the hands.

### [Low-Latency Mode](low-latency-mode.md)

How motor commands reach the servos, and what that means for fast reactions such as hand tracking.

## Seeing and hearing

### [Camera, AI & IMU](camera-ai-imu.md)

Fetch images, recognize things, people and hands, turn the head toward them, and read the motion sensor.

### [Audio System](../api/audio.md)

Speak, play and record sound, on the robot or on your computer.

## Drawing

### [Image to Trajectory](image-to-trajectory.md)

pib draws a picture: from the file to the strokes, the paper, the pen, and the moving arm.

### [Working with Sketches](working-with-sketches.md)

Draw without a picture file: make shapes and texts in Python, change them, and combine them.

### [Custom Configurations](custom-configurations.md)

Every setting for the paper, the pen and the picture, and how to keep your own in a file.

## Programs to copy

The folder [`examples`](https://github.com/mamrehn/pib3/tree/main/examples) holds complete
programs for all of this.
