# Calibration repository audit

Phase 1 establishes what the standalone calibration tool can reuse and what needs bench validation.

| Component | Existing implementation | Calibration integration |
| --- | --- | --- |
| Pan-Tilt | `ros2_ws/src/tishtar_pan_tilt/tishtar_pan_tilt/servo_driver.py` exposes a ROS-independent `PanTiltDriver` with the requested PCA9685 address and channels. The ROS controller owns arming, limits and commanded state. Its temporary maxima reach 180°. | Import the existing driver on the Pi. Put calibration-specific limits, home, settling and movement history around it. Store command angles and movement direction as command metadata. |
| TFmini | `ros2_ws/src/tishtar_sensors/tishtar_sensors/tfmini_node.py` reads continuous frames from `/dev/ttyS0` at 115200 baud, checks checksums and publishes `/sensors/tfmini/range` in meters. The `feature/tfmini-hardware-validation` branch contains a ROS-independent frame parser and characterization tests in `tests/hardware/tfmini/`. | Bring the tested parser into the sensor package. Add a separate bounded command and trigger interface, with exclusive UART ownership and raw distance, strength, checksum status and uninterpreted bytes 6–7. Keep the ROS streaming interface stable. |
| Camera | The checked-out ROS description defines the camera links and optical frame with provisional geometry. The historical validation branch records IMX219 detection by libcamera. No camera acquisition implementation was found in this checkout. | Prototype a persistent libcamera-backed pipeline with request metadata. Use the supplied NoIR tuning file and verify channel order with a color target. |
| Other hardware | The checkout has ROS IMU and ultrasonic nodes and local motor teleoperation scripts. Standalone IMU tests are on `feature/imu-hardware-validation`. | Keep the calibration pipeline focused on the camera, Pan-Tilt and TFmini. Keep the base stationary. |

## Implementation sequence

1. Audit the repository and run existing software-only checks.
2. Unit-test the triggered TFmini interface with mocked serial I/O. On the Pi, verify firmware response, the 0 Hz acknowledgement, line quiet after startup, single-trigger response and shutdown behavior. Track corrupt frames and timeouts separately from physically invalid range readings.
3. Run a user-initiated stationary diagnostic with a minimal persistent camera probe. Save matched continuous, 0 Hz and single-trigger images at several guard intervals. Record exposure, sensor timestamp source and UART timings. Select a guard interval only after repeated trials under relevant exposure settings. UART receipt alone cannot establish when emission ends.
4. Build the full Pi scheduler and server around persistent hardware connections. Serialize acquisition and joint commands under a single hardware owner. Use a persistent connection over an SSH tunnel and bind the server to loopback by default. For paired capture, settle the servos, trigger the TFmini, enforce the validated guard and select a camera request whose exposure starts after the guard. Verify the camera timestamp clock and exposure semantics and account for rolling-shutter readout and queued frames before accepting a pair.
5. Add the Mac OpenCV client for preview, controls and checkerboard feedback without a ROS dependency.
6. Add all four capture modes, dataset and quality metadata, and range statistics. Save original images and separate overlays. Pair extrinsic images and single-beam measurements under one sample ID and record the target setup for later estimation.
7. Finish benchmark reporting, mocked and opt-in bench tests, and Pi and Mac setup instructions. Keep Pi acquisition intervals and Mac round-trip timing in their respective monotonic clock domains. Report one-way network timing only if measurable.

The standalone sensor interfaces can be wrapped later by ROS 2 publishers for camera image and camera info, range, and joint state. Measured geometry and calibrated transforms can feed TF. The existing URDF geometry and servo commands are provisional inputs to that work.

## Verification

Run the protocol and analysis tests from a temporary archive to avoid switching the working checkout or opening a device.

```sh
audit_dir=$(mktemp -d)
git archive feature/tfmini-hardware-validation tests/hardware/tfmini |
    tar -x -C "$audit_dir"
python3 -m pytest -q \
    "$audit_dir/tests/hardware/tfmini/test_tfmini_protocol.py" \
    "$audit_dir/tests/hardware/tfmini/test_tfmini_analysis.py"
```

All 22 tests passed. The historical hardware results come from `origin/docs/sensor-hardware-validation:docs/sensors/hardware-validation.md`. This audit did not reproduce them. SSH reached the Pi but strict host-key checking stopped the session because the workstation has no trusted host key for `pi`. The active Pi checkout and device availability remain unverified. The single-trigger behavior, optical guard interval, channel order, servo clearance and settling still require bench measurements.
