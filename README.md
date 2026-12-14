# TISHTAR 🤖

**Autonomous Mobile Robot**

TISHTAR is an autonomous mobile robot project integrating ROS 2 Jazzy, STM32, Raspberry Pi, computer vision, sensor fusion, SLAM, and autonomous navigation.

## Technology Stack

- **Middleware:** ROS 2 Jazzy
- **Embedded Controller:** STM32 NUCLEO-F446RE
- **Onboard Computer:** Raspberry Pi 4B
- **Languages:** Python, C, C++
- **Sensors:** Camera, LiDAR, IMU, ultrasonic sensors, wheel encoders

## Project Status

🚧 Under active development.

## Calibration roadmap

- **Phase 1 complete** — Repository and hardware interface audit. [Phase 1 audit](docs/validation/calibration-phase-1.md)
- **Phase 2 complete** — Triggered TFmini UART driver and Raspberry Pi benchmarks. [Phase 2 validation](docs/validation/calibration-phase-2.md)
- **Phase 3 stationary prototype validation complete** — Camera synchronization and infrared characterization. An offline sweep at 8, 16, 24 and 32 DN covered 900 images from two stationary experiments. Retain the provisional 5 ms post-UART guard and 24 DN evaluation threshold for the tested setup. [Phase 3 validation](docs/validation/calibration-phase-3.md)
- **Phase 4 pending, implementation deferred** — Persistent Pi acquisition and remote Pan-Tilt control.
- **Phases 5–7 pending** — Mac calibration client, collection modes, and end-to-end benchmarks and documentation.

## Acquire a camera intrinsics dataset

Use the Raspberry Pi 4B with Ubuntu 24.04 and the IMX219. Reuse the Picamera2
virtual environment and matching libcamera installation from the
[Pi bench setup](docs/validation/calibration-phase-3.md#pi-bench-run).
Install Ubuntu's `python3-opencv` package if `import cv2` fails in that
environment. Stop other camera readers before opening the stream.

From the Pi desktop, run:

```bash
cd ~/workspace/tishtar-robot
source ~/.venvs/tishtar-calibration/bin/activate
export PYTHONPATH="$PWD/ros2_ws/src/tishtar_sensors:/usr/local/lib/python3/dist-packages${PYTHONPATH:+:$PYTHONPATH}"
python -m tishtar_sensors.camera_intrinsics_capture
```

Over SSH, use an interactive terminal (`ssh -t` when passing a remote command).
Run the same setup lines, then use:

```bash
python -m tishtar_sensors.camera_intrinsics_capture --headless
```

The desktop preview overlays the 54 detected corners. Headless mode shows
detection status and the saved image count in the terminal. In either mode,
press **SPACE** to save the current frame when all corners are detected, and
**Q** to quit. Move the flat checkerboard by hand while keeping the camera fixed.
Use a 10 × 7 square board (9 × 6 inner corners) with a light outer margin.
Vary the board position across the center and edges of the image, as well as
its distance and tilt. Hold it still during each capture.
[OpenCV checkerboard detection](https://legacy-docs.opencv.org/4.x/d9/d0c/group__calib3d.html)

The default stream is 1280 × 960. To request another camera resolution, pass
`--width` and `--height`. Keep one camera resolution and configuration per
calibration set. You can use `--output` with a subdirectory under
`calibration/datasets/camera_intrinsics/` to keep multiple sets.

The measured vertical pitch is 0.024 m (`--square-height-m`). The horizontal
pitch is stored as JSON `null` until measured. Pass the verified value in metres
with `--square-width-m` when available. Existing captures can be used after
confirming the pitch of the same target.

Each successful capture writes a numbered PNG and a matching JSON file under
`calibration/datasets/camera_intrinsics/`. Numbering continues across restarts.
The PNG preserves the unannotated main-stream pixels and dimensions. JSON records
the requested and negotiated camera configuration, sensor timestamp and clock,
host receipt time, per-frame exposure and gains, and 54 corner coordinates in
OpenCV order as `[x, y]` pixels. The tool collects data for a later calibration
step and only opens the camera.
