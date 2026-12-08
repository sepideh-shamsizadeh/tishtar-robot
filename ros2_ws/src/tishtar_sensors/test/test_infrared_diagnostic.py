# Copyright 2026 TISHTAR contributors
# SPDX-License-Identifier: Apache-2.0

"""Test exposure selection and stationary experiment orchestration."""

import argparse
from io import StringIO
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from PIL import Image

import pytest

from tishtar_sensors import imx219_capture as camera_module
from tishtar_sensors import infrared_compare as offline
from tishtar_sensors import infrared_diagnostic as diagnostic
from tishtar_sensors.tfmini_protocol import decode_frame
from tishtar_sensors.tfmini_triggered import TFminiTimeout, TriggeredMeasurement


class FakeRequest:
    """Minimal camera request with observable buffer release."""

    def __init__(self, metadata: dict) -> None:
        """Retain metadata for a synthetic completed request."""
        self.metadata = metadata
        self.released = False
        self.read = False

    def get_metadata(self) -> dict:
        """Return synthetic metadata."""
        return self.metadata

    def make_array(self, stream: str) -> np.ndarray:
        """Return a small image for the main stream."""
        assert stream == 'main'
        self.read = True
        return np.zeros((2, 2, 3), dtype=np.uint8)

    def release(self) -> None:
        """Record return of the buffer to the camera."""
        self.released = True


def test_discards_frame_whose_exposure_spans_cutoff(monkeypatch: pytest.MonkeyPatch) -> None:
    """Compare exposure starts, even when both SOF timestamps meet the cutoff."""
    monkeypatch.setattr(camera_module, 'monotonic_ns', lambda: 30_000_000)
    early = FakeRequest({'SensorTimestamp': 23_000_000, 'ExposureTime': 5000})
    valid = FakeRequest({'SensorTimestamp': 25_000_000, 'ExposureTime': 5000})
    requests = iter((early, valid))
    camera = SimpleNamespace(capture_request=lambda wait: next(requests))
    frame = camera_module.IMX219Capture(camera, 'monotonic', 1).capture_after(20_000_000)
    assert frame.exposure_start_ns == 20_000_000
    assert frame.discarded_requests == 1
    assert early.released and valid.released
    assert not early.read and valid.read


def test_camera_metadata_missing(monkeypatch: pytest.MonkeyPatch) -> None:
    """Reject incomplete timing metadata and release its buffer."""
    monkeypatch.setattr(camera_module, 'monotonic_ns', lambda: 30_000_000)
    request = FakeRequest({'SensorTimestamp': 23_000_000})
    camera = SimpleNamespace(capture_request=lambda wait: request)
    with pytest.raises(RuntimeError, match='lacks valid'):
        camera_module.IMX219Capture(camera, 'monotonic', 1).capture_after(20_000_000)
    assert request.released


def test_boottime_offset(monkeypatch: pytest.MonkeyPatch) -> None:
    """Convert boot-relative request timing to the UART clock domain."""
    monkeypatch.setattr(camera_module, 'monotonic_ns', lambda: 30_000_000)
    monkeypatch.setattr(
        camera_module.time, 'clock_gettime_ns', lambda clock: 130_000_000,
    )
    request = FakeRequest({'SensorTimestamp': 125_000_000, 'ExposureTime': 5000})
    camera = SimpleNamespace(capture_request=lambda wait: request)
    frame = camera_module.IMX219Capture(camera, 'boottime', 1).capture_after(20_000_000)
    assert frame.sensor_timestamp_ns == 125_000_000
    assert frame.exposure_start_ns == 20_000_000


def test_controls_guard_timing_and_comparison(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path,
) -> None:
    """Collect all controls and record both a trigger pair and a UART failure."""
    monkeypatch.setattr(diagnostic, 'monotonic_ns', lambda: 100_000_000)
    states = []
    raw = bytes.fromhex('59 59 2F 00 41 0A 78 09 AD')
    sample = TriggeredMeasurement(decode_frame(raw), 110_000_000, 122_000_000, 0)

    def measure() -> TriggeredMeasurement:
        states.append('trigger')
        if states.count('trigger') == 2:
            raise TFminiTimeout('missing response')
        return sample

    def capture_after(cutoff: int) -> camera_module.CameraFrame:
        rgb = np.zeros((2, 2, 3), dtype=np.uint8)
        if states[-1] == 'continuous':
            rgb[0, 0] = (250, 20, 240)
        return camera_module.CameraFrame(
            rgb, cutoff + 1_000_000, 1000, cutoff, cutoff + 2_000_000, 0,
            {'AnalogueGain': 1.0, 'ColourGains': (1.5, 1.5), 'DigitalGain': 1.0},
        )

    sensor = SimpleNamespace(
        set_frame_rate_zero=lambda: states.append('zero'),
        set_frame_rate_100=lambda: states.append('continuous'),
        measure=measure,
    )
    camera = SimpleNamespace(capture_after=capture_after)
    args = argparse.Namespace(guard_ms=[0, 5], repeats=1, seed=219, settle_ms=0, output=tmp_path)
    records = StringIO()
    rows = diagnostic.collect(sensor, camera, args, records)
    assert states == ['zero', 'continuous', 'zero', 'trigger', 'trigger']
    assert [json.loads(line) for line in records.getvalue().splitlines()] == json.loads(
        json.dumps(rows)
    )
    pair = next(row for row in rows if row.get('distance_cm'))
    assert pair['cutoff_monotonic_ns'] == sample.response_ns + pair['guard_ms'] * 1e6
    assert pair['response_to_exposure_start_ms'] == pair['guard_ms']
    summary = offline.compare(tmp_path, rows, 24)
    assert summary['continuous_100hz']['maximum_brightened_pixels'] == 1
    assert summary['zero_after_triggers']['maximum_brightened_pixels'] == 0
    triggered_groups = [group for key, group in summary.items() if key.startswith('triggered')]
    assert sum(group['images'] for group in triggered_groups) == 1


def test_negative_pixel_delta_does_not_wrap() -> None:
    """A pixel that grows darker cannot count as a positive artifact."""
    dark = np.zeros((1, 1, 3), dtype=np.uint8)
    light = np.full_like(dark, 200)
    assert offline.artifact_scores(dark, light, 24)['brightened_pixels'] == 0


def test_local_chromatic_shift_with_no_brightening() -> None:
    """Detect a magenta spot produced only by a loss of green at one pixel."""
    baseline = np.full((64, 64, 3), 120, dtype=np.uint8)
    image = baseline.copy()
    image[42, 7, 1] -= 40
    scores = offline.artifact_scores(image, baseline, 24)
    assert scores['brightened_pixels'] == 0
    assert scores['colour_shifted_pixels'] == 1
    assert scores['peak_colour_shift_dn'] == 40


def test_stops_on_white_balance_drift(tmp_path: Path) -> None:
    """Reject a continuous control frame whose actual white balance changed."""
    controls = iter([(1.5, 1.5), (1.5, 1.8)])

    def capture_after(cutoff: int) -> camera_module.CameraFrame:
        return camera_module.CameraFrame(
            np.zeros((2, 2, 3), dtype=np.uint8), cutoff + 1000, 1, cutoff, cutoff + 2000, 0,
            {'AnalogueGain': 1.0, 'ColourGains': next(controls), 'DigitalGain': 1.0},
        )

    sensor = SimpleNamespace(set_frame_rate_zero=lambda: None, set_frame_rate_100=lambda: None)
    camera = SimpleNamespace(capture_after=capture_after)
    args = argparse.Namespace(guard_ms=[0], repeats=1, seed=219, settle_ms=0, output=tmp_path)
    records = StringIO()
    with pytest.raises(RuntimeError, match='drifted'):
        diagnostic.collect(sensor, camera, args, records)
    assert json.loads(records.getvalue().splitlines()[-1])['condition'] == 'continuous_100hz'


def test_offline_comparison_uses_guard_metadata(tmp_path: Path) -> None:
    """Group indistinguishable filenames by guard and keep the dataset unchanged."""
    dataset = tmp_path / 'dataset'
    dataset.mkdir()
    rows = []
    for index, guard in enumerate([None, 0, 5], start=1):
        condition = 'zero_before' if guard is None else 'triggered'
        gap = None if guard is None else guard + 12.5
        image = np.zeros((12, 12, 3), dtype=np.uint8)
        if guard == 5:
            image[2, 3] = (60, 0, 45)
        filename = f'{index:05d}.png'
        Image.fromarray(image).save(dataset / filename)
        rows.append({
            'index': index, 'condition': condition, 'image': filename, 'guard_ms': guard,
            'response_to_exposure_start_ms': gap,
        })
    (dataset / 'config.json').write_text('{"threshold": 24}')
    manifest = ''.join(json.dumps(row) + '\n' for row in rows)
    (dataset / 'frames.jsonl').write_text(manifest)
    before = set(dataset.iterdir())

    output = tmp_path / 'analysis'
    assert offline.main([str(dataset), '--output', str(output)]) == 0
    summary = json.loads((output / 'summary.json').read_text())
    assert summary['triggered_0_ms']['maximum_brightened_pixels'] == 0
    assert summary['triggered_5_ms']['maximum_brightened_pixels'] == 1
    assert summary['triggered_5_ms']['min_response_to_exposure_ms'] == 17.5
    assert (output / 'contact_sheet.png').is_file()
    assert set(dataset.iterdir()) == before
    assert (dataset / 'frames.jsonl').read_text() == manifest
