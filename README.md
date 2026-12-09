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
