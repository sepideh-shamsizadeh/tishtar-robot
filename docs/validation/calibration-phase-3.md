# Phase 3 camera–LiDAR timing and infrared characterization

The local checkout and branch history contained the IMX219 camera frame description and historical libcamera detection notes. The diagnostic adds a headless Picamera2 capture path. It opens a persistent camera stream and reuses the Phase 2 triggered TFmini driver through a single UART owner. It issues no base or Pan-Tilt commands. The ROS 2 sensor nodes retain their existing interfaces.

## Timing model

On Pi 4 VC4/Unicam the camera timestamp corresponds to the start-of-frame interrupt on the host monotonic clock. Picamera2 uses this as a first-pixel readout timestamp. For each completed request the diagnostic estimates the first-row exposure start by subtracting that request's `ExposureTime` in microseconds. The IMX219 has rolling shutter, so subsequent rows start later. The request is complete before its image is saved or another TFmini shot can start. The Pi kernel and Picamera2 sources document these timing choices. [Unicam driver](https://github.com/raspberrypi/linux/blob/rpi-6.12.y/drivers/media/platform/broadcom/bcm2835-unicam.c) · [VC4 libcamera pipeline](https://github.com/raspberrypi/libcamera/blob/v0.5.2/src/libcamera/pipeline/rpi/vc4/vc4.cpp#L725-L728) · [Picamera2 manual](https://pip-assets.raspberrypi.com/categories/659-raspberry-pi-high-quality-camera/documents/RP-008156-DS-7-picamera2-manual.pdf)

Picamera2 queue reuse is disabled. The application still rejects any request with an estimated exposure start before the cutoff, because an exposure can begin while a previous operation is running. Missing or incompatible timing metadata aborts the run. If the installed backend actually timestamps in `CLOCK_BOOTTIME`, select `--sensor-clock boottime` to map it to monotonic time. Confirm clock and timestamp semantics for the installed stack before interpreting the results. Avoid suspending the Pi. Frame start remains a host-interrupt estimate with unmeasured timing error.

The triggered cutoff is the UART response timestamp plus the specified guard. The frame cadence can make the actual response-to-exposure gap substantially larger. Inspect the measured gap per image before attributing a result to a guard value. The UART timestamp cannot establish the end of infrared emission.

## Pi bench run

Use a Phase 3 checkout on the Pi, a Picamera2 installation built for the same libcamera stack, NumPy, Pillow, and PySerial 3.5. Check the installed Python environment and tuning file first. The default tuning file is `/usr/local/share/libcamera/ipa/rpi/vc4/imx219_noir.json`. If using a virtual environment, it must expose the Pi's matching libcamera Python bindings and Picamera2.

If your camera stack already supplies compatible Picamera2 and libcamera bindings, keep those and install the remaining dependencies:

```sh
sudo apt update
sudo apt install --no-install-recommends python3-numpy python3-pil python3-serial
```

If your OS or camera-stack repository supplies a matching `python3-picamera2` package, you can install it with `sudo apt install --no-install-recommends python3-picamera2`. Check with `apt-cache policy python3-picamera2 python3-libcamera` first. The stock Ubuntu 24.04 libcamera bindings are 0.2.0. A locally built 0.5.2 stack needs bindings built from the same source revision as the working camera stack. Check the installed binding path and confirm the camera import before proceeding. [Ubuntu 24.04 binding package](https://packages.ubuntu.com/noble/python3-libcamera) · [Raspberry Pi binding version guide](https://github.com/raspberrypi/pylibcamera#installation-instructions)

Stop other camera and TFmini readers. Keep the robot, Pan-Tilt and a matte target stationary. Use stable lighting and the expected beam footprint within the field of view. An unclipped neutral patch near the spot helps distinguish white or purple artifacts from normal clipping and lighting changes. Check RGB order with a known color target. The Picamera2 format flag is `BGR888`, which supplies RGB byte order to Pillow.

```sh
cd ~/workspace/tishtar-robot
python3 -c 'import libcamera, numpy, PIL, serial; from picamera2 import Picamera2; print(libcamera.__file__, serial.VERSION, Picamera2.global_camera_info())'
export PYTHONPATH="$PWD/ros2_ws/src/tishtar_sensors${PYTHONPATH:+:$PYTHONPATH}"
python3 -m tishtar_sensors.infrared_diagnostic \
  --output "calibration/datasets/ir_$(date +%Y%m%d_%H%M%S)" \
  --port /dev/ttyS0 --baudrate 115200 --width 640 --height 480 \
  --fps 30 --exposure-us 8000 --gain 1 --colour-gains 1.5 1.5 \
  --sensor-clock monotonic --guard-ms 0 10 30 --repeats 3
```

Run this diagnostic explicitly. It collects an initial 0 Hz reference, switches temporarily to volatile 100 Hz for the interference control, confirms 0 Hz again for another reference, then randomizes the order of triggered guards. It ends with a further 0 Hz reference to check for drift. The 500 ms mode settling default is independent of the optical guard. Normal exit, exceptions, Ctrl-C and SIGTERM request an acknowledged 0 Hz before releasing the UART. If the exchange fails, the port is still released and the failure is reported. A power loss or SIGKILL cannot run cleanup. Exposure and white balance are manual. Each saved frame must agree with the initial 0 Hz frame within 2% for exposure, analogue gain, digital gain and both white-balance gains. Record the Picamera2, libcamera and kernel versions alongside the dataset. Check the actual exposure, gain, color gains and frame duration in the saved metadata for unexpected changes.

## Interpret the experiment

Each run creates a new directory:

| File | Contents |
| --- | --- |
| `NNNNN_<condition>.png` | Unannotated RGB capture. Join the numeric index to the records below. |
| `config.json` | Requested camera controls, guard list, shuffle seed, clock mapping and TFmini firmware. |
| `frames.jsonl` | One row per attempt with exposure metadata, discarded-request count, UART timings and measured gap where applicable. |
| `artifact_metrics.jsonl` | Per-image brightening and color-shift counts and peaks, with the measured gap for triggered frames. |
| `summary.json` | Attempt and image counts, score medians and maxima, and measured gap ranges by condition and requested guard. |

Failed triggered measurements are recorded without a paired image. A camera timing failure aborts capture and preserves the records already written.

The brightening score counts pixels where any RGB channel rises above the initial 0 Hz median by at least the configured threshold. The color score counts pixels whose RGB changes differ from one another by at least that threshold, including a local color shift caused only by a drop in green. Both scores are per pixel. Motion, ambient flicker, clipping and ISP processing can also affect them. Review the original images and the beam region as well as the counts.

1. Look for repeatable artifacts in continuous 100 Hz images and low scores in both later 0 Hz controls. A continuous control with no detectable artifacts gives weak evidence for a guard. Large changes in the 0 Hz controls indicate drift or an unstable setup.
2. Compare triggered images with the 0 Hz controls and plot or bin their scores against the measured response-to-exposure gaps. Short requested guards can have overlapping measured gaps due to frame cadence. Identical-looking groups do not establish that the shortest nominal guard is sufficient.
3. Repeat with the intended range of exposure times, target reflectances, distances, and lighting. Retain the shortest *measured* clean gap only if the test covers nearby shorter gaps, or report that the minimum remains unresolved. For a precise optical end time use a photodiode and suitable timing instrumentation.
4. Choose a conservative operational guard with margin only after that review. The bench defaults are experiment settings. No hardware optical validation or production guard value has been established here.

See the [Phase 2 UART benchmark](calibration-phase-2.md) for the operator's validated serial results.
