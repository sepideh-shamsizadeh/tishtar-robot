# Copyright 2026 TISHTAR contributors
# SPDX-License-Identifier: Apache-2.0

"""Exercise single-shot protocol and benchmark behaviour without a UART."""

from collections import deque
import json

import pytest

from tishtar_sensors import tfmini_triggered as driver
from tishtar_sensors import tfmini_validate as validate

VERSION = bytes.fromhex('5A 07 01 03 04 02 6B')
ZERO = bytes.fromhex('5A 06 03 00 00 63')
RESTORE = bytes.fromhex('5A 06 03 64 00 C7')
TRIGGER = bytes.fromhex('5A 04 04 62')
FIRMWARE = bytes.fromhex('5A 04 01 5F')
FRAME = bytes.fromhex('59 59 2F 00 41 0A 78 09 AD')
CORRUPT = FRAME[:-1] + b'\x00'


class FakeUART:
    """Queue wire bytes on writes and model elapsed time on each read."""

    def __init__(self) -> None:
        """Create a serial substitute with default successful replies."""
        self.responses = {
            FIRMWARE: deque([VERSION]),
            ZERO: deque(),
            TRIGGER: deque(),
            RESTORE: deque(),
        }
        self.rx = bytearray()
        self.writes = []
        self.is_open = True
        self.timeout = 0.0
        self.now = 0
        self.options = {}
        self.late_bytes = b''
        self.close_calls = 0

    def connect(self, **kwargs: object) -> 'FakeUART':
        """Capture options passed to the serial factory."""
        self.options = kwargs
        return self

    def reset_input_buffer(self) -> None:
        """Discard bytes which arrived before this transaction."""
        self.rx.clear()

    def write(self, data: bytes) -> int:
        """Queue the scripted response and return the number of bytes written."""
        assert self.is_open
        self.writes.append(data)
        default = {ZERO: ZERO, RESTORE: RESTORE, TRIGGER: FRAME, FIRMWARE: VERSION}
        responses = self.responses[data]
        self.rx.extend(responses.popleft() if responses else default[data])
        return len(data)

    def read(self, size: int) -> bytes:
        """Deliver bytes separately and advance fake time if no data is ready."""
        assert size == 1
        if not self.rx and self.late_bytes:
            self.rx.extend(self.late_bytes)
            self.late_bytes = b''
        if self.rx:
            self.now += 100_000
            return bytes([self.rx.pop(0)])
        self.now += round(self.timeout * driver.NANOSECONDS)
        return b''

    def close(self) -> None:
        """Record the release of the serial resource."""
        self.close_calls += 1
        self.is_open = False


@pytest.fixture
def uart(monkeypatch: pytest.MonkeyPatch) -> FakeUART:
    """Replace serial construction and time with deterministic in-memory fakes."""
    fake = FakeUART()
    monkeypatch.setattr(driver.serial, 'Serial', fake.connect)
    monkeypatch.setattr(driver, 'monotonic_ns', lambda: fake.now)
    return fake


def test_firmware_ack_and_fragmented_measurement(uart: FakeUART) -> None:
    """Validate actual wire commands, decoding, timing and default cleanup."""
    with driver.TriggeredTFmini('/dev/test', 57600, timeout=0.2) as sensor:
        assert sensor.firmware_version() == (2, 4, 3)
        sensor.set_frame_rate_zero()
        sample = sensor.measure()
        assert sample.frame.distance_cm == 47
        assert sample.frame.strength == 2625
        assert sample.frame.extra == bytes.fromhex('78 09')
        assert sample.response_ns - sample.trigger_ns == 900_000
        assert sample.latency_ms == 0.9
    assert uart.writes == [FIRMWARE, ZERO, TRIGGER, ZERO]
    assert uart.options == {
        'port': '/dev/test', 'baudrate': 57600, 'timeout': 0.2,
        'write_timeout': 0.2, 'exclusive': True,
    }
    assert uart.close_calls == 1


@pytest.mark.parametrize('reply, match', [
    (VERSION, 'reply length'),
    (bytes.fromhex('5A 06 02 00 00 62'), 'reply command'),
    (RESTORE, 'frame rate acknowledgement'),
    (ZERO[:-1] + b'\x00', 'reply checksum'),
])
def test_reject_unexpected_ack(uart: FakeUART, reply: bytes, match: str) -> None:
    """Reject bad acknowledgements before writing any trigger."""
    uart.responses[ZERO].append(reply)
    with driver.TriggeredTFmini() as sensor:
        with pytest.raises(driver.TFminiProtocolError, match=match):
            sensor.measure()
        assert TRIGGER not in uart.writes


def test_discards_stale_frames(uart: FakeUART) -> None:
    """Discard stale frames before, during, and after the 0 Hz exchange."""
    stale = bytes.fromhex('59 59 2F 00 44 0A 78 09 B0')
    uart.rx.extend(stale)
    uart.responses[ZERO].append(stale + ZERO + stale[:4])
    with driver.TriggeredTFmini() as sensor:
        sensor.set_frame_rate_zero()
        uart.late_bytes = stale
        sample = sensor.measure()
        assert sample.frame.raw == FRAME
        assert sample.trigger_ns >= 30_000_000 + 24 * 100_000


def test_resynchronizes_after_invalid_checksum(uart: FakeUART) -> None:
    """Accept a valid frame following garbage and a corrupt frame."""
    uart.responses[TRIGGER].append(b'\x00\xff' + CORRUPT + FRAME)
    with driver.TriggeredTFmini() as sensor:
        assert sensor.measure().checksum_errors == 1


@pytest.mark.parametrize('response, errors', [(b'', 0), (FRAME[:5], 0), (CORRUPT, 1)])
def test_times_out_and_rearms(uart: FakeUART, response: bytes, errors: int) -> None:
    """Require a fresh 0 Hz exchange between a failed shot and the next shot."""
    uart.responses[TRIGGER].append(response)
    with driver.TriggeredTFmini(timeout=0.1) as sensor:
        with pytest.raises(driver.TFminiTimeout, match=f'{errors} checksum errors'):
            sensor.measure()
        assert sensor.measure().frame.raw == FRAME
    assert uart.writes == [ZERO, TRIGGER, ZERO, TRIGGER, ZERO]


def test_command_timeout_and_cleanup(uart: FakeUART) -> None:
    """Time out on an incomplete firmware reply and still close the UART."""
    uart.responses[FIRMWARE].clear()
    uart.responses[FIRMWARE].append(VERSION[:4])
    with pytest.raises(driver.TFminiTimeout, match='command 0x01'):
        with driver.TriggeredTFmini() as sensor:
            sensor.firmware_version()
    assert uart.writes == [FIRMWARE, ZERO]
    assert uart.close_calls == 1


def test_continuous_traffic_blocks_trigger(uart: FakeUART) -> None:
    """Refuse a shot if bytes continue to arrive after the 0 Hz acknowledgement."""
    with driver.TriggeredTFmini(timeout=0.1) as sensor:
        sensor.set_frame_rate_zero()
        uart.late_bytes = FRAME * 120
        with pytest.raises(driver.TFminiTimeout, match='did not become quiet'):
            sensor.measure()
    assert TRIGGER not in uart.writes


def test_cleanup_failure_still_closes(uart: FakeUART) -> None:
    """Surface unconfirmed shutdown and make repeated close calls harmless."""
    sensor = driver.TriggeredTFmini()
    uart.responses[ZERO].append(b'')
    with pytest.raises(driver.TFminiTimeout):
        sensor.close()
    sensor.close()
    assert uart.close_calls == 1


def test_cleanup_preserves_original_error(uart: FakeUART) -> None:
    """Keep the original caller error if the cleanup command also times out."""
    uart.responses[ZERO].append(b'')
    with pytest.raises(RuntimeError, match='caller fault'):
        with driver.TriggeredTFmini():
            raise RuntimeError('caller fault')
    assert uart.close_calls == 1


def test_restores_only_when_explicit(uart: FakeUART) -> None:
    """Send 100 Hz only through explicit close and release the port once."""
    with driver.TriggeredTFmini() as sensor:
        sensor.measure()
        sensor.close(restore_continuous=True)
    assert uart.writes == [ZERO, TRIGGER, RESTORE]
    assert uart.close_calls == 1


def test_continuous_control_requires_zero_before_next_shot(uart: FakeUART) -> None:
    """Switch to the optical control and require 0 Hz again before a shot."""
    with driver.TriggeredTFmini() as sensor:
        sensor.set_frame_rate_100()
        assert sensor.measure().frame.raw == FRAME
    assert uart.writes == [RESTORE, ZERO, TRIGGER, ZERO]


def test_benchmark_summary() -> None:
    """Report percentiles and count failed attempts separately."""
    report = validate.summarize([1.0, 2.0, 3.0], 4)
    assert report['mean_ms'] == 2.0
    assert report['stddev_ms'] == pytest.approx(0.81649658)
    assert report['p50_ms'] == 2.0
    assert report['p95_ms'] == pytest.approx(2.9)
    assert report['p99_ms'] == pytest.approx(2.98)
    assert report['max_ms'] == 3.0
    assert report['failure_rate'] == 0.25
    assert validate.summarize([], 100)['mean_ms'] is None
    assert validate.summarize([1.0], 1000)['p99_ms'] == 1.0


@pytest.mark.parametrize('count', [100, 1000])
def test_cli_benchmark(count: int, uart: FakeUART, capsys: pytest.CaptureFixture[str]) -> None:
    """Run both requested benchmark sizes end to end with mocked serial."""
    uart.responses[TRIGGER].append(CORRUPT)
    assert validate.main(['--count', str(count)]) == 1
    assert uart.writes.count(TRIGGER) == count
    assert json.loads(capsys.readouterr().out)['failures'] == 1
    assert uart.close_calls == 1


@pytest.mark.parametrize('interruption', [None, RuntimeError, KeyboardInterrupt, SystemExit])
def test_continuous_control_cleanup(uart: FakeUART, interruption: type | None) -> None:
    """A session leaving the 100 Hz control must re-acknowledge 0 Hz and close."""
    if interruption is None:
        with driver.TriggeredTFmini() as sensor:
            sensor.set_frame_rate_100()
    else:
        with pytest.raises(interruption):
            with driver.TriggeredTFmini() as sensor:
                sensor.set_frame_rate_100()
                raise interruption()
    assert uart.writes == [RESTORE, ZERO]
    assert uart.close_calls == 1
