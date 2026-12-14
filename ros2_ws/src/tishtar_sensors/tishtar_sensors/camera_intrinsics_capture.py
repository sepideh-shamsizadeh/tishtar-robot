# Copyright 2026 TISHTAR contributors
# SPDX-License-Identifier: Apache-2.0

"""Collect checkerboard images for offline IMX219 intrinsic calibration."""

import argparse
from contextlib import contextmanager, nullcontext
from dataclasses import dataclass
from datetime import datetime, timezone
import fcntl
from importlib.metadata import version
import json
from math import isfinite
import os
from pathlib import Path
import select
import sys
import tempfile
import termios
import tty

import cv2
import numpy as np

from .imx219_capture import CameraFrame, open_imx219

PATTERN = (9, 6)
WINDOW = 'TISHTAR checkerboard capture'
DEFAULT_OUTPUT = Path('calibration/datasets/camera_intrinsics')


@dataclass(frozen=True)
class Sample:
    """One camera request and the corners detected in its original pixels."""

    frame: CameraFrame
    bgr: np.ndarray
    corners: np.ndarray | None
    received_utc: str


def detect(frame: CameraFrame) -> Sample:
    """Detect and refine the 54 checkerboard corners in a camera frame."""
    received_utc = datetime.now(timezone.utc).isoformat()
    # Picamera2's BGR888 format supplies RGB bytes. OpenCV expects BGR.
    bgr = cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2BGR)
    gray = cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2GRAY)
    height, width = gray.shape
    scale = min(1, 640 / max(width, height))
    search = gray
    if scale < 1:
        search = cv2.resize(
            gray, (max(1, round(width * scale)), max(1, round(height * scale))),
            interpolation=cv2.INTER_AREA,
        )
    found, corners = cv2.findChessboardCorners(
        search, PATTERN, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
        | cv2.CALIB_CB_FAST_CHECK,
    )
    if found:
        # Map pixel centers back to the original image before subpixel refinement.
        corners = (corners + 0.5) * np.array(
            [width / search.shape[1], height / search.shape[0]], dtype=np.float32,
        ) - 0.5
        criteria = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01)
        corners = cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1), criteria)
    return Sample(frame, bgr, corners if found else None, received_utc)


class Dataset:
    """Save one lossless PNG and matching JSON sidecar per accepted capture."""

    def __init__(self, directory: Path, configuration: dict):
        self.directory = directory
        self.configuration = configuration
        existing = [
            int(path.stem) for path in directory.iterdir()
            if path.suffix in ('.png', '.json') and path.stem.isascii()
            and path.stem.isdecimal()
        ]
        self.next_index = max(existing, default=0) + 1
        self.count = 0

    def capture(self, sample: Sample) -> str:
        """Save only a detected frame and advance numbering after success."""
        if sample.corners is None:
            return 'Capture rejected: checkerboard not detected'

        stem = f'{self.next_index:05d}'
        image = self.directory / f'{stem}.png'
        sidecar = image.with_suffix('.json')
        frame = sample.frame
        metadata = {
            **self.configuration,
            'image': image.name,
            'received_utc': sample.received_utc,
            'sensor_timestamp_ns': frame.sensor_timestamp_ns,
            'available_monotonic_ns': frame.available_ns,
            'first_row_exposure_start_estimated_monotonic_ns': frame.exposure_start_ns,
            'exposure_us': frame.exposure_us,
            'frame_controls': frame.controls,
            'corners_xy_px': sample.corners.reshape(-1, 2).tolist(),
        }
        # Stage both files before publishing either. A PNG is published last,
        # so a visible dataset image always has a complete metadata sidecar.
        with tempfile.TemporaryDirectory(dir=self.directory) as staging:
            staged_image = Path(staging) / image.name
            staged_sidecar = staged_image.with_suffix('.json')
            if not cv2.imwrite(str(staged_image), sample.bgr):
                raise OSError('Could not encode the capture as PNG')
            staged_sidecar.write_text(
                json.dumps(metadata, indent=2, default=str, allow_nan=False) + '\n',
                encoding='utf-8',
            )
            os.link(staged_sidecar, sidecar)
            try:
                os.link(staged_image, image)
            except OSError:
                sidecar.unlink()
                raise

        self.next_index += 1
        self.count += 1
        return f'Saved {image.name}'


@contextmanager
def terminal_keys():
    """Read SPACE and Q without Enter over an interactive SSH terminal."""
    fd = sys.stdin.fileno()
    original = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        yield fd
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, original)
        print()


def show(sample: Sample, status: str, terminal: int | None) -> str:
    """Show the GUI overlay or headless status and return a pending key."""
    if terminal is not None:
        print(f'\r{status:<100}', end='', flush=True)
        if select.select([terminal], [], [], 0)[0]:
            key = os.read(terminal, 1)
            return key.decode('ascii', errors='ignore') if key else 'q'
        return ''

    preview = sample.bgr.copy()
    if sample.corners is not None:
        cv2.drawChessboardCorners(preview, PATTERN, sample.corners, True)
    cv2.putText(
        preview, status, (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
        (0, 255, 255), 2, cv2.LINE_AA,
    )
    cv2.imshow(WINDOW, preview)
    key = cv2.waitKey(1) & 0xFF
    if cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
        return 'q'
    return chr(key)


def collect(capture, dataset: Dataset, size: tuple[int, int], headless: bool) -> None:
    """Handle capture keys against the exact frame checked in the preview."""
    message = ''
    window_opened = False
    try:
        if not headless:
            cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
            window_opened = True
        with terminal_keys() if headless else nullcontext() as terminal:
            while True:
                frame = capture.capture_after(0)
                if frame.rgb.shape != (size[1], size[0], 3):
                    raise RuntimeError(f'Unexpected camera image shape: {frame.rgb.shape}')
                sample = detect(frame)
                board = '54 corners' if sample.corners is not None else 'Board not found'
                status = f'Saved: {dataset.count} | {board} | SPACE capture, Q quit'
                if message:
                    status += f' | {message}'
                key = show(sample, status, terminal)
                if key.lower() == 'q':
                    break
                if key == ' ':
                    message = dataset.capture(sample)
    finally:
        if window_opened:
            cv2.destroyAllWindows()


def parse_args(argv=None) -> argparse.Namespace:
    """Read camera and checkerboard dimensions from the command line."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument('--width', type=int, default=1280)
    parser.add_argument('--height', type=int, default=960)
    parser.add_argument('--square-width-m', type=float, help='Measured horizontal pitch')
    parser.add_argument('--square-height-m', type=float, default=0.024)
    parser.add_argument('--headless', action='store_true', help='Use SSH terminal controls')
    parser.add_argument('--fps', type=float, default=30)
    parser.add_argument('--exposure-us', type=int, default=8000)
    parser.add_argument('--gain', type=float, default=1)
    parser.add_argument('--colour-gains', type=float, nargs=2, default=(1.5, 1.5))
    parser.add_argument(
        '--tuning', default='/usr/local/share/libcamera/ipa/rpi/vc4/imx219.json',
    )
    parser.add_argument('--sensor-clock', choices=('monotonic', 'boottime'), default='monotonic')
    args = parser.parse_args(argv)
    positive = [args.fps, args.gain, *args.colour_gains, args.square_height_m]
    if args.square_width_m is not None:
        positive.append(args.square_width_m)
    if not all(isfinite(value) and value > 0 for value in positive):
        parser.error('Frame rate, gains and square dimensions must be finite and positive')
    if min(args.width, args.height, args.exposure_us) <= 0 or args.exposure_us * args.fps >= 1e6:
        parser.error('Use positive image dimensions and an exposure shorter than one frame')
    return args


def main(argv=None) -> int:
    """Open the existing camera backend and acquire a dataset interactively."""
    args = parse_args(argv)
    if args.headless and not sys.stdin.isatty():
        print('Headless mode requires an interactive terminal. Use ssh -t.', file=sys.stderr)
        return 2
    if not args.headless and not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        print('No graphical display found. Use --headless over SSH.', file=sys.stderr)
        return 2
    size = (args.width, args.height)
    camera_options = {
        'width': args.width, 'height': args.height, 'fps': args.fps,
        'exposure_us': args.exposure_us, 'gain': args.gain,
        'colour_gains': tuple(args.colour_gains), 'tuning_path': args.tuning,
        'sensor_clock': args.sensor_clock, 'timeout': 2,
    }
    try:
        args.output.mkdir(parents=True, exist_ok=True)
        with (args.output / '.capture.lock').open('ab') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            with open_imx219(**camera_options) as capture:
                camera = capture.camera
                active = camera.camera_configuration()
                if tuple(active['main']['size']) != size:
                    raise RuntimeError(
                        f'Camera negotiated {active["main"]["size"]}, requested {size}. '
                        'Choose a supported resolution.'
                    )
                dataset = Dataset(args.output, {
                    'checkerboard': {
                        'inner_corners_cols_rows': PATTERN,
                        'square_width_m': args.square_width_m,
                        'square_height_m': args.square_height_m,
                    },
                    'camera': {
                        'backend': 'Picamera2',
                        'picamera2_version': version('picamera2'),
                        'model': camera.camera_properties['Model'],
                        'requested': camera_options,
                        'active_configuration': active,
                    },
                })
                collect(capture, dataset, size, args.headless)
                print(f'Saved {dataset.count} image(s) to {args.output}')
    except KeyboardInterrupt:
        return 130
    except (OSError, RuntimeError, ImportError, cv2.error) as exc:
        print(f'Capture failed: {exc}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
