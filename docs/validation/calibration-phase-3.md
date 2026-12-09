# Phase 3 camera–LiDAR timing and infrared characterization

The local checkout and branch history contained the IMX219 camera frame description and historical libcamera detection notes. The diagnostic adds a headless Picamera2 capture path. It opens a persistent camera stream and reuses the Phase 2 triggered TFmini driver through a single UART owner. It issues no base or Pan-Tilt commands. The ROS 2 sensor nodes retain their existing interfaces.

**Status:** Stationary prototype validation is complete. The bench configuration retains the provisional 5 ms guard and the 24 DN per-pixel evaluation threshold.

## Stationary bench results

Both experiments used 50 repeats per condition and a 24-DN per-pixel threshold. Each run included 50 continuous frames, 150 frames across three 0 Hz control blocks, and 250 triggered frames across five requested guards. The developer also performed an interactive visual comparison of Experiment B.

| Experiment | Acquired | Continuous median brightened pixels | Continuous median colour-shifted pixels | Triggered frames with detected artifacts | 0 Hz frames with detected artifacts |
| --- | ---: | ---: | ---: | ---: | ---: |
| A underexposed | 450/450 | 1,930 | 1,940 | 0/250 | 0/150 |
| B normal illumination | 450/450 | 4,676 | 4,498.5 | 0/250 | 0/150 |

The table below gives the observed range from UART receipt to the estimated first-row exposure start, in milliseconds. The requested guard and the measured gap are separate. Frame cadence and request timing explain why the observed ranges overlap.

| Requested guard (ms) | A measured gap (ms) | B measured gap (ms) |
| ---: | ---: | ---: |
| 0 | 12.975–21.439 | 2.327–33.083 |
| 5 | 9.574–21.546 | 5.218–38.215 |
| 10 | 13.736–41.967 | 10.004–43.298 |
| 20 | 20.072–53.073 | 36.392–48.006 |
| 30 | 42.403–59.923 | 31.271–62.117 |

**Provisional recommendation** — Use a 5 ms guard after receipt of a valid triggered UART frame and retain the first-row exposure check. At 5 ms, neither run detected an artifact in 50 shots, and the normal-light run included a measured gap of 5.218 ms. This is a starting point for the tested setup. The experiments did not establish a minimum or optimal guard.

### Selected camera configuration

Use the IMX219 with NoIR tuning at 640 × 480. Experiment B requested 12,000 µs exposure, analogue gain 2.0 and colour gains (1.5, 1.5). The frame metadata recorded 11,984 µs and a 33,326 µs frame duration, equivalent to 30.0066 FPS. The developer reported an exposure-test mean intensity of 92.12, p95 of 170 and 0% saturated channels. These intensity statistics come from the separate exposure check. Experiment A requested 8,000 µs at gain 1.0 and recorded 7,996 µs.

The original configurations and summaries plus compact metadata from `frames.jsonl` are retained for [Experiment A](phase-3-results/experiment-a/) and [Experiment B](phase-3-results/experiment-b/). The source runs are `calibration/datasets/ir_extended_20261208_192053` and `calibration/datasets/ir_normal_20261208_194901`. The repository's existing `datasets/` ignore rule covers both raw directories. Keep the image and per-frame files locally. An offline re-run at 24 DN reproduced both summaries and all per-frame metrics from the 900 saved PNGs.

## Offline threshold sensitivity

Each of the two 450-image runs was rescored at 8, 16, 24 and 32 digital numbers (DN), for 3,600 image evaluations across 900 unique images. Each threshold reused the same captures and reference method. The continuous column reports the median of 50 images. Triggered maxima span 250 images across five requested guards, and control maxima span 150 images across three disabled-LiDAR (0 Hz) blocks.

| Experiment | Threshold (DN) | Continuous median brightened pixels | Triggered maximum brightened pixels | 0 Hz maximum brightened pixels |
| --- | ---: | ---: | ---: | ---: |
| A underexposed | 8 | 2,636 | 1 | 0 |
| A underexposed | 16 | 2,119.5 | 0 | 0 |
| A underexposed | 24 | 1,930 | 0 | 0 |
| A underexposed | 32 | 1,811 | 0 | 0 |
| B normal illumination | 8 | 10,868.5 | 1,855 | 801 |
| B normal illumination | 16 | 5,780.5 | 0 | 0 |
| B normal illumination | 24 | 4,676 | 0 | 0 |
| B normal illumination | 32 | 4,178 | 0 | 0 |

At 8 DN, median scores across the triggered groups were substantially closer to those of the 0 Hz control blocks than to continuous 100 Hz operation for both metrics. In Experiment B, triggered group medians ranged from 128 to 208 brightened pixels and 670 to 735.5 colour-shifted pixels. Control block medians ranged from 42.5 to 176 and 427.5 to 601, respectively. Weak residual infrared interference remains possible alongside other sources of low-threshold variation.

At 16 DN, Experiment B recorded up to 8 colour-shifted pixels in triggered images and 6 in controls. At 24 and 32 DN, both metrics were zero in every triggered and control image in both experiments. Continuous operation still produced strong scores at 24 DN, so retain 24 DN as the evaluation threshold for this setup.

The eight original offline summaries are preserved with one file per threshold in each experiment directory. [Experiment A summaries](phase-3-results/experiment-a/threshold-sensitivity/) · [Experiment B summaries](phase-3-results/experiment-b/threshold-sensitivity/)

![Experiment A threshold sensitivity for brightening and colour shift](phase-3-results/experiment-a/threshold-sensitivity/threshold-sensitivity.png)

![Experiment B threshold sensitivity for brightening and colour shift](phase-3-results/experiment-b/threshold-sensitivity/threshold-sensitivity.png)

To regenerate both PNGs from the retained JSON files, run this command from the repository root with Python and Matplotlib 3.6.3. The maximum-count panels use a symmetric logarithmic scale with a linear region around zero so small counts remain visible.

```sh
python3 docs/validation/phase-3-results/plot_threshold_sensitivity.py
```

To reproduce a summary from the local raw data, use the offline comparison command below with either source run, set `--threshold` to 8, 16, 24 or 32, and give each run a fresh output directory.

## Remaining experimental limitations

- The evidence covers two stationary runs with a single tested camera–LiDAR setup. Motion, broader lighting and exposure conditions, other target distances and reflectances, other sensor modes, and independent repeatability remain untested.
- The sweep reuses the same images at every threshold. It measures sensitivity to the scoring threshold. Pixel counts depend on the reference image and can respond to drift, ambient flicker, clipping and ISP processing. A zero score bounds threshold crossings against that reference, and weak residual interference can remain below the threshold.
- Frame cadence produces overlapping measured gaps across requested guards. The UART receipt timestamp is a host event, and first-row exposure timing is an estimate with unmeasured error. The minimum effective guard and optical emission end remain undetermined. Denser sampling at short measured gaps and synchronized optical instrumentation are needed to establish those limits.

## Timing model

On Pi 4 VC4/Unicam the camera timestamp corresponds to the start-of-frame interrupt on the host monotonic clock. Picamera2 uses this as a first-pixel readout timestamp. For each completed request the diagnostic estimates the first-row exposure start by subtracting that request's `ExposureTime` in microseconds. The IMX219 has rolling shutter, so subsequent rows start later. The request is complete before its image is saved or another TFmini shot can start. The Pi kernel and Picamera2 sources document these timing choices. [Unicam driver](https://github.com/raspberrypi/linux/blob/rpi-6.12.y/drivers/media/platform/broadcom/bcm2835-unicam.c) · [VC4 libcamera pipeline](https://github.com/raspberrypi/libcamera/blob/v0.5.2/src/libcamera/pipeline/rpi/vc4/vc4.cpp#L725-L728) · [Picamera2 manual](https://pip-assets.raspberrypi.com/categories/659-raspberry-pi-high-quality-camera/documents/RP-008156-DS-7-picamera2-manual.pdf)

Picamera2 queue reuse is disabled. The application still rejects any request with an estimated exposure start before the cutoff, because an exposure can begin while a previous operation is running. Missing or incompatible timing metadata aborts the run. If the installed backend actually timestamps in `CLOCK_BOOTTIME`, select `--sensor-clock boottime` to map it to monotonic time. Confirm clock and timestamp semantics for the installed stack before interpreting the results. Avoid suspending the Pi. Frame start remains a host-interrupt estimate with unmeasured timing error.

The triggered cutoff is the UART response timestamp plus the specified guard. The frame cadence can make the actual response-to-exposure gap substantially larger. Inspect the measured gap per image before attributing a result to a guard value. The UART timestamp cannot establish the end of infrared emission.

## Pi bench run

The bench environment was Raspberry Pi 4 with Ubuntu 24.04.3 LTS (aarch64), kernel `6.8.0-1040-raspi`, Python 3.12.3 and the custom Raspberry Pi libcamera 0.5.2 stack. The virtual environment at `~/.venvs/tishtar-calibration` exposes system packages and uses Picamera2 0.3.31, PySerial 3.5, NumPy 1.26.4 and Pillow 10.2.0. The installed libcamera binding is at `/usr/local/lib/python3/dist-packages/libcamera`. Keep that binding matched to its native libcamera installation. Ubuntu's stock 24.04 libcamera bindings target 0.2.0. [Ubuntu binding package](https://packages.ubuntu.com/noble/python3-libcamera) · [Raspberry Pi binding version guide](https://github.com/raspberrypi/pylibcamera#installation-instructions)

To recreate the Python environment around an existing matching custom libcamera install:

```sh
sudo apt install python3-venv python3-dev libcap-dev python3-numpy python3-pil
python3 -m venv --system-site-packages ~/.venvs/tishtar-calibration
source ~/.venvs/tishtar-calibration/bin/activate
python -m pip install 'picamera2==0.3.31' 'pyserial==3.5'
export PYTHONPATH="/usr/local/lib/python3/dist-packages${PYTHONPATH:+:$PYTHONPATH}"
```

### Reversible headless preview workaround

The bench virtual environment retained Picamera2's `NullPreview` and made the graphical preview imports optional. This lets capture run when the optional DRM or Qt imports raise `ImportError`. Apply the change only to this virtual environment and back up the original module first:

```sh
preview_file="$VIRTUAL_ENV/lib/python3.12/site-packages/picamera2/previews/__init__.py"
if [ ! -e "$preview_file.bak" ]; then
  cp "$preview_file" "$preview_file.bak"
fi
cat > "$preview_file" <<'PYCODE'
from .null_preview import NullPreview


class UnavailablePreview:
    def __init__(self, *args, **kwargs):
        raise RuntimeError("Graphical previews are disabled in the headless environment.")


try:
    from .drm_preview import DrmPreview
except ImportError:
    DrmPreview = UnavailablePreview

try:
    from .qt_previews import QtGlPreview, QtPreview
except ImportError:
    QtGlPreview = UnavailablePreview
    QtPreview = UnavailablePreview
PYCODE
python -c 'import libcamera; from picamera2 import Picamera2; print(libcamera.__file__, Picamera2.global_camera_info())'
```

Restore the original module with `cp "$preview_file.bak" "$preview_file"`. Recheck the workaround after upgrading Picamera2 because a reinstall can replace the module.

### Capture

Stop other camera and TFmini readers. Keep the robot, Pan-Tilt and a matte target stationary. Use stable lighting and the expected beam footprint within the field of view. An unclipped neutral patch near the spot helps distinguish white or purple artifacts from normal clipping and lighting changes. Check RGB order with a known color target. The Picamera2 format flag is `BGR888`, which supplies RGB byte order to Pillow.

```sh
cd ~/workspace/tishtar-robot
python3 -c 'import libcamera, numpy, PIL, serial; from picamera2 import Picamera2; print(libcamera.__file__, serial.VERSION, Picamera2.global_camera_info())'
export PYTHONPATH="$PWD/ros2_ws/src/tishtar_sensors${PYTHONPATH:+:$PYTHONPATH}"
python3 -m tishtar_sensors.infrared_diagnostic \
  --output "calibration/datasets/ir_$(date +%Y%m%d_%H%M%S)" \
  --port /dev/ttyS0 --baudrate 115200 --width 640 --height 480 \
  --fps 30 --exposure-us 12000 --gain 2 --colour-gains 1.5 1.5 \
  --sensor-clock monotonic --guard-ms 0 10 30 --repeats 3
```

Run this diagnostic explicitly. It collects an initial 0 Hz reference, switches temporarily to volatile 100 Hz for the interference control, confirms 0 Hz again for another reference, then randomizes the order of triggered guards. It ends with a further 0 Hz reference to check for drift. The 500 ms mode settling default is independent of the optical guard. Normal exit, exceptions, Ctrl-C and SIGTERM request an acknowledged 0 Hz before releasing the UART. If the exchange fails, the port is still released and the failure is reported. A power loss or SIGKILL cannot run cleanup. Exposure and white balance are manual. Each saved frame must agree with the initial 0 Hz frame within 2% for exposure, analogue gain, digital gain and both white-balance gains. Record the Picamera2, libcamera and kernel versions alongside the dataset. Check the actual exposure, gain, color gains and frame duration in the saved metadata for unexpected changes.

To repeat the full experiments, use `--guard-ms 0 5 10 20 30 --repeats 50`. Use `--exposure-us 8000 --gain 1` for A and `--exposure-us 12000 --gain 2` for B. Set up comparable lighting and record the target and lighting details for future runs.

## Offline comparison

With NumPy and Pillow installed, run this from the repository root. It does not open the camera or UART.

```sh
export PYTHONPATH="$PWD/ros2_ws/src/tishtar_sensors${PYTHONPATH:+:$PYTHONPATH}"
python3 -m tishtar_sensors.infrared_compare \
  calibration/datasets/ir_normal_20261208_194901 \
  --output "calibration/datasets/ir_normal_review_$(date +%Y%m%d_%H%M%S)"
```

The offline script reads the existing dataset and writes to a new directory. It uses `condition` and `guard_ms` from `frames.jsonl`, so triggered filenames need no embedded guard value. It writes a fresh `summary.json`, `artifact_metrics.jsonl`, analysis `config.json`, and a `contact_sheet.png` showing the highest combined brightening and colour-shift count in each group. Measured gaps appear next to triggered thumbnails. The default threshold comes from the capture configuration. Run with `--threshold` and a different output directory to compare sensitivity.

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
3. Repeat at additional distances, surface reflectances, and lighting or exposure settings. A zero count means no pixel met the configured threshold. The score can miss weak or saturated features and respond to motion or lighting drift.
4. Sample lower *measured* gaps before trying to bound the minimum. UART receipt is a host event and rolling-shutter first-row timing is estimated. Use a photodiode and synchronized timing instrumentation to measure the optical emission duration or end directly.
5. Both full runs were stationary. Verify motion, other sensor modes, and repeatability before generalizing the 5 ms recommendation.

See the [Phase 2 UART benchmark](calibration-phase-2.md) for the operator's validated serial results.
