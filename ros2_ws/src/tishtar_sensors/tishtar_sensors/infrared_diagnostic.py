# Copyright 2026 TISHTAR contributors
# SPDX-License-Identifier: Apache-2.0

"""Collect stationary IMX219 and TFmini interference comparisons on the Pi."""

import argparse
from collections import defaultdict
import json
import logging
from math import isfinite
from pathlib import Path
from random import Random
import signal
from statistics import median
from time import monotonic_ns
from typing import TextIO

import numpy as np
from PIL import Image

from .imx219_capture import CameraFrame, IMX219Capture, open_imx219
from .tfmini_triggered import TFminiProtocolError, TriggeredMeasurement, TriggeredTFmini

LOGGER = logging.getLogger(__name__)


def artifact_scores(rgb: np.ndarray, baseline: np.ndarray, threshold: int) -> dict[str, int]:
    """Measure localized positive and chromatic residuals against the 0 Hz reference."""
    delta = rgb.astype(np.int16) - baseline
    positive = delta.max(axis=2)
    chroma = positive - delta.min(axis=2)
    return {
        'brightened_pixels': int(np.count_nonzero(positive >= threshold)),
        'peak_increase_dn': max(0, int(positive.max())),
        'colour_shifted_pixels': int(np.count_nonzero(chroma >= threshold)),
        'peak_colour_shift_dn': int(chroma.max()),
    }


def save_frame(
    output: Path, frame: CameraFrame, index: int, condition: str, cutoff_ns: int,
    sample: TriggeredMeasurement | None, guard_ms: float | None,
) -> dict:
    """Save unannotated RGB data and return the associated timing record."""
    name = f'{index:05d}_{condition}.png'
    Image.fromarray(frame.rgb).save(output / name)
    height, width, _ = frame.rgb.shape
    row = {
        'index': index, 'condition': condition, 'image': name, 'guard_ms': guard_ms,
        'width': width, 'height': height, 'cutoff_monotonic_ns': cutoff_ns,
        'sensor_timestamp_ns': frame.sensor_timestamp_ns, 'exposure_us': frame.exposure_us,
        'first_row_exposure_start_estimated_monotonic_ns': frame.exposure_start_ns,
        'request_available_monotonic_ns': frame.available_ns,
        'discarded_requests': frame.discarded_requests,
        'controls': frame.controls,
    }
    if sample is not None:
        row.update(
            uart_trigger_monotonic_ns=sample.trigger_ns,
            uart_response_monotonic_ns=sample.response_ns,
            uart_latency_ms=sample.latency_ms,
            response_to_exposure_start_ms=(frame.exposure_start_ns - sample.response_ns) / 1e6,
            distance_cm=sample.frame.distance_cm, strength=sample.frame.strength,
            tfmini_raw_hex=sample.frame.hex, checksum_errors=sample.checksum_errors,
        )
    return row


def collect(
    sensor: TriggeredTFmini, camera: IMX219Capture, args: argparse.Namespace,
    records: TextIO,
) -> list[dict]:
    """Collect 0 Hz references, continuous controls and randomized trigger trials."""
    rows = []
    reference_controls = None
    guards = args.guard_ms * args.repeats
    Random(args.seed).shuffle(guards)
    settle_ns = round(args.settle_ms * 1e6)

    def record(row: dict) -> None:
        rows.append(row)
        records.write(json.dumps(row) + '\n')
        records.flush()

    def capture(
        condition: str, cutoff_ns: int, sample: TriggeredMeasurement | None = None,
        guard_ms: float | None = None,
    ) -> None:
        nonlocal reference_controls
        index = len(rows) + 1
        try:
            frame = camera.capture_after(cutoff_ns)
            try:
                actual_controls = (
                    frame.exposure_us, frame.controls['AnalogueGain'],
                    *frame.controls['ColourGains'], frame.controls['DigitalGain'],
                )
            except KeyError as exc:
                raise RuntimeError(f'Camera request lacks control metadata: {exc}') from exc
            if reference_controls is None:
                reference_controls = actual_controls
            elif not np.allclose(actual_controls, reference_controls, rtol=0.02, atol=0):
                raise RuntimeError(
                    f'Camera exposure or gain drifted: {actual_controls} vs {reference_controls}'
                )
            row = save_frame(args.output, frame, index, condition, cutoff_ns, sample, guard_ms)
        except (OSError, RuntimeError) as exc:
            record({
                'index': index, 'condition': condition, 'guard_ms': guard_ms,
                'cutoff_monotonic_ns': cutoff_ns, 'error': str(exc),
                'uart_trigger_monotonic_ns': sample.trigger_ns if sample else None,
                'uart_response_monotonic_ns': sample.response_ns if sample else None,
            })
            raise
        record(row)

    def control(condition: str) -> None:
        cutoff_ns = monotonic_ns() + settle_ns
        for _ in range(args.repeats):
            capture(condition, cutoff_ns)
            cutoff_ns = monotonic_ns()

    sensor.set_frame_rate_zero()
    control('zero_before')
    sensor.set_frame_rate_100()
    control('continuous_100hz')
    sensor.set_frame_rate_zero()
    control('zero_after_continuous')

    for guard_ms in guards:
        try:
            sample = sensor.measure()
        except (OSError, TFminiProtocolError) as exc:
            LOGGER.warning('Trigger failed at %.3f ms guard: %s', guard_ms, exc)
            record({
                'index': len(rows) + 1, 'condition': 'triggered',
                'guard_ms': guard_ms, 'error': str(exc),
            })
            continue
        cutoff_ns = sample.response_ns + round(guard_ms * 1e6)
        capture('triggered', cutoff_ns, sample, guard_ms)
    control('zero_after_triggers')
    return rows


def compare(output: Path, rows: list[dict], threshold: int) -> dict:
    """Compare saved images to the initial 0 Hz median and summarize by condition."""
    def read_rgb(row: dict) -> np.ndarray:
        with Image.open(output / row['image']) as image:
            return np.array(image)

    baseline = np.median(
        [read_rgb(row) for row in rows if row['condition'] == 'zero_before'], axis=0,
    ).astype(np.int16)
    groups = defaultdict(list)
    with (output / 'artifact_metrics.jsonl').open('w') as metrics:
        for row in rows:
            key = row['condition']
            if key == 'triggered':
                key = f'triggered_{row["guard_ms"]:g}_ms'
            entry = {
                'index': row['index'], 'image': row.get('image'),
                'response_to_exposure_start_ms': row.get('response_to_exposure_start_ms'),
            }
            if 'error' not in row:
                entry.update(artifact_scores(read_rgb(row), baseline, threshold))
            groups[key].append(entry)
            metrics.write(json.dumps({'group': key, **entry}) + '\n')

    summary = {}
    for key, group in groups.items():
        counts = [entry['brightened_pixels'] for entry in group if 'brightened_pixels' in entry]
        colour_counts = [
            entry['colour_shifted_pixels'] for entry in group if 'colour_shifted_pixels' in entry
        ]
        gaps = [
            entry['response_to_exposure_start_ms'] for entry in group
            if entry['response_to_exposure_start_ms'] is not None
        ]
        summary[key] = {
            'attempts': len(group), 'images': len(counts),
            'median_brightened_pixels': median(counts) if counts else None,
            'maximum_brightened_pixels': max(counts) if counts else None,
            'median_colour_shifted_pixels': median(colour_counts) if colour_counts else None,
            'maximum_colour_shifted_pixels': max(colour_counts) if colour_counts else None,
            'min_response_to_exposure_ms': min(gaps) if gaps else None,
            'max_response_to_exposure_ms': max(gaps) if gaps else None,
        }
    return summary


def main(argv: list[str] | None = None) -> int:
    """Run the explicitly requested bench diagnostic and persist its data."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True, help='New dataset directory')
    parser.add_argument('--guard-ms', type=float, nargs='+', default=[0, 5, 10, 20, 40])
    parser.add_argument('--repeats', type=int, default=12, help='Frames per condition or guard')
    parser.add_argument('--seed', type=int, default=219)
    parser.add_argument('--settle-ms', type=float, default=500)
    parser.add_argument(
        '--threshold', type=int, default=24, help='Pixel residual threshold in 8-bit levels',
    )
    parser.add_argument('--width', type=int, default=640)
    parser.add_argument('--height', type=int, default=480)
    parser.add_argument('--fps', type=float, default=30)
    parser.add_argument('--exposure-us', type=int, default=8000)
    parser.add_argument('--gain', type=float, default=1)
    parser.add_argument('--colour-gains', type=float, nargs=2, default=(1.5, 1.5))
    parser.add_argument(
        '--tuning', default='/usr/local/share/libcamera/ipa/rpi/vc4/imx219_noir.json',
    )
    parser.add_argument('--sensor-clock', choices=('monotonic', 'boottime'), default='monotonic')
    parser.add_argument('--camera-timeout', type=float, default=2)
    parser.add_argument('--port', default='/dev/ttyS0')
    parser.add_argument('--baudrate', type=int, default=115200)
    parser.add_argument('--uart-timeout', type=float, default=0.5)
    parser.add_argument('--uart-quiet', type=float, default=0.03)
    args = parser.parse_args(argv)
    positive = (args.fps, args.gain, args.camera_timeout, *args.colour_gains)
    nonnegative = (*args.guard_ms, args.settle_ms)
    if (
        any(not isfinite(value) or value <= 0 for value in positive)
        or any(not isfinite(value) or value < 0 for value in nonnegative)
        or min(args.width, args.height, args.exposure_us, args.repeats) <= 0
        or not 1 <= args.threshold <= 255
        or args.exposure_us * args.fps >= 1e6
        or len(set(args.guard_ms)) != len(args.guard_ms)
    ):
        parser.error('Invalid camera, guard, repeat, or threshold settings')

    logging.basicConfig(level=logging.INFO)
    try:
        args.output.mkdir(parents=True, exist_ok=False)
        with (
            open_imx219(
                width=args.width, height=args.height, fps=args.fps,
                exposure_us=args.exposure_us, gain=args.gain,
                colour_gains=tuple(args.colour_gains), tuning_path=args.tuning,
                sensor_clock=args.sensor_clock, timeout=args.camera_timeout,
            ) as camera,
            TriggeredTFmini(
                args.port, args.baudrate, args.uart_timeout, args.uart_quiet,
            ) as sensor,
            (args.output / 'frames.jsonl').open('w') as records,
        ):
            config = {
                **vars(args), 'output': str(args.output), 'firmware': sensor.firmware_version(),
                'camera_to_monotonic_offset_ns': -camera.offset_ns,
            }
            (args.output / 'config.json').write_text(json.dumps(config, indent=2) + '\n')
            rows = collect(sensor, camera, args, records)
        summary = compare(args.output, rows, args.threshold)
        (args.output / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    except KeyboardInterrupt:
        LOGGER.info('Interrupted. Existing records are in %s', args.output)
        return 130
    except (OSError, ImportError, RuntimeError, TFminiProtocolError, ValueError) as exc:
        LOGGER.error('Diagnostic failed: %s', exc)
        return 1
    print(json.dumps(summary, indent=2))
    return int(any('error' in row for row in rows))


def _terminate(signum: int, _frame: object) -> None:
    """Unwind hardware contexts when the CLI receives SIGTERM."""
    raise SystemExit(128 + signum)


if __name__ == '__main__':
    signal.signal(signal.SIGTERM, _terminate)
    raise SystemExit(main())
