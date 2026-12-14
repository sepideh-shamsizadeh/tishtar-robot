# Copyright 2026 TISHTAR contributors
# SPDX-License-Identifier: Apache-2.0

"""Persistent IMX219 capture with a first-row exposure cutoff."""

from collections.abc import Iterator
from contextlib import contextmanager
from dataclasses import dataclass
import time
from time import monotonic_ns
from typing import Any

import numpy as np


@dataclass(frozen=True)
class CameraFrame:
    """An RGB image and the metadata of the same completed request."""

    rgb: np.ndarray
    sensor_timestamp_ns: int
    exposure_us: int
    exposure_start_ns: int
    available_ns: int
    discarded_requests: int
    controls: dict[str, Any]


class IMX219Capture:
    """Select frames using the Pi start-of-frame timestamp model."""

    def __init__(self, camera: Any, sensor_clock: str, timeout: float) -> None:
        """Store the camera and fix its timestamp clock mapping for the run."""
        self.camera = camera
        self.sensor_clock = sensor_clock
        self.timeout_ns = round(timeout * 1e9)
        self.offset_ns = self._clock_offset()

    def _clock_offset(self) -> int:
        if self.sensor_clock == 'monotonic':
            return 0
        before = monotonic_ns()
        boot_ns = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
        return boot_ns - (before + monotonic_ns()) // 2

    def capture_after(self, cutoff_ns: int) -> CameraFrame:
        """Discard requests whose estimated first-row exposure predates the cutoff."""
        deadline = max(monotonic_ns(), cutoff_ns) + self.timeout_ns
        discarded = 0
        while (remaining_ns := deadline - monotonic_ns()) > 0:
            request = self.camera.capture_request(wait=remaining_ns / 1e9)
            try:
                available_ns = monotonic_ns()
                metadata = request.get_metadata()
                sensor_ns = int(metadata.get('SensorTimestamp', 0))
                exposure_us = int(metadata.get('ExposureTime', 0))
                if sensor_ns <= 0 or exposure_us <= 0:
                    raise RuntimeError(
                        'Camera request lacks valid SensorTimestamp or ExposureTime'
                    )
                if abs(self._clock_offset() - self.offset_ns) > 1_000_000:
                    raise RuntimeError('Camera clock offset changed during the run')
                sof_ns = sensor_ns - self.offset_ns
                if sof_ns > available_ns:
                    raise RuntimeError('Camera timestamp is in the future. Check --sensor-clock.')
                if available_ns > deadline:
                    raise TimeoutError('Camera request arrived after the deadline')
                # At start-of-frame the first row is read out. Later rows expose
                # later, so the first row sets the cutoff for the entire image.
                start_ns = sof_ns - exposure_us * 1000
                if start_ns < cutoff_ns:
                    discarded += 1
                    continue
                controls = {
                    key: metadata[key]
                    for key in ('AnalogueGain', 'DigitalGain', 'ColourGains', 'FrameDuration')
                    if key in metadata
                }
                return CameraFrame(
                    request.make_array('main').copy(), sensor_ns, exposure_us,
                    start_ns, available_ns, discarded, controls,
                )
            finally:
                request.release()
        raise TimeoutError('No frame met the first-row exposure cutoff')


@contextmanager
def open_imx219(
    *, width: int, height: int, fps: float, exposure_us: int, gain: float,
    colour_gains: tuple[float, float], tuning_path: str, sensor_clock: str,
    timeout: float,
) -> Iterator[IMX219Capture]:
    """Open a headless Picamera2 stream with fixed exposure and color controls."""
    from picamera2 import Picamera2

    tuning = Picamera2.load_tuning_file(tuning_path)
    try:
        camera = Picamera2(tuning=tuning)
    except IndexError as exc:
        raise RuntimeError('Picamera2 could not find the IMX219 camera') from exc
    try:
        model = camera.camera_properties.get('Model', '')
        if 'imx219' not in model.lower():
            raise RuntimeError(f'Expected an IMX219 camera, found {model!r}')
        duration_us = round(1e6 / fps)
        camera.configure(camera.create_video_configuration(
            main={'format': 'BGR888', 'size': (width, height)},
            controls={
                'AeEnable': False, 'ExposureTime': exposure_us, 'AnalogueGain': gain,
                'AwbEnable': False, 'ColourGains': colour_gains,
                'FrameDurationLimits': (duration_us, duration_us),
            },
            queue=False,
        ))
        camera.start()
        yield IMX219Capture(camera, sensor_clock, timeout)
    finally:
        camera.close()
