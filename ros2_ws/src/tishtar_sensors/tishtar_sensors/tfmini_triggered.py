# Copyright 2026 TISHTAR contributors
# SPDX-License-Identifier: Apache-2.0

"""Exclusive, ROS-independent UART access for TFmini single shots."""

from dataclasses import dataclass
import logging
from math import isfinite
from threading import Lock
from time import monotonic_ns
from types import TracebackType

import serial

from .tfmini_protocol import (
    decode_frame,
    FRAME_SIZE,
    HEADER,
    TFminiFrame,
    TFminiStreamParser,
)

FIRMWARE_REQUEST = bytes.fromhex('5A 04 01 5F')
FRAME_RATE_ZERO = bytes.fromhex('5A 06 03 00 00 63')
SINGLE_TRIGGER = bytes.fromhex('5A 04 04 62')
FRAME_RATE_100 = bytes.fromhex('5A 06 03 64 00 C7')
NANOSECONDS = 1_000_000_000
LOGGER = logging.getLogger(__name__)


class TFminiProtocolError(Exception):
    """The sensor returned a malformed or unexpected command reply."""


class TFminiTimeout(TimeoutError):
    """A deadline passed before a valid reply or a quiet UART was observed."""


@dataclass(frozen=True)
class TriggeredMeasurement:
    """A checksum-valid frame and host monotonic timestamps in nanoseconds."""

    frame: TFminiFrame
    trigger_ns: int
    response_ns: int
    checksum_errors: int

    @property
    def latency_ms(self) -> float:
        """Return elapsed host time from writing to receiving the frame."""
        return (self.response_ns - self.trigger_ns) / 1_000_000


class TriggeredTFmini:
    """Own one serial port and serialize TFmini command transactions."""

    def __init__(
        self,
        port: str = '/dev/ttyS0',
        baudrate: int = 115200,
        timeout: float = 0.5,
        quiet_interval: float = 0.03,
    ) -> None:
        """Open an exclusive POSIX UART with a bounded read and write timeout."""
        if not isfinite(timeout) or not isfinite(quiet_interval):
            raise ValueError('Timing values must be finite')
        if not 0 < quiet_interval < timeout or int(quiet_interval * NANOSECONDS) == 0:
            raise ValueError('Require 0 < quiet interval < timeout, in seconds')
        if baudrate <= 0:
            raise ValueError('Baud rate must be positive')
        self._timeout_ns = int(timeout * NANOSECONDS)
        self._quiet_ns = int(quiet_interval * NANOSECONDS)
        self._lock = Lock()
        self._zero_confirmed = False
        self._serial = serial.Serial(
            port=port, baudrate=baudrate, timeout=timeout,
            write_timeout=timeout, exclusive=True,
        )

    def __enter__(self) -> 'TriggeredTFmini':
        """Return the open connection for use in a with block."""
        return self

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc: BaseException | None,
        traceback: TracebackType | None,
    ) -> None:
        """Close the UART and preserve any original exception."""
        try:
            self.close()
        except (OSError, TFminiProtocolError):
            if exc is None:
                raise
            LOGGER.exception('TFmini cleanup failed while handling another error')

    def firmware_version(self) -> tuple[int, int, int]:
        """Request and return the firmware version as major, minor, patch."""
        with self._lock:
            reply = self._exchange(FIRMWARE_REQUEST, 7)
            patch, minor, major = reply[3:6]
            return major, minor, patch

    def set_frame_rate_zero(self) -> None:
        """Require the checksum-valid acknowledgement for volatile 0 Hz mode."""
        with self._lock:
            self._set_frame_rate(FRAME_RATE_ZERO)

    def set_frame_rate_100(self) -> None:
        """Enable volatile continuous output for an explicit bench control."""
        with self._lock:
            self._set_frame_rate(FRAME_RATE_100)

    def measure(self) -> TriggeredMeasurement:
        """Require 0 Hz, drain stale traffic, then read one valid single shot."""
        with self._lock:
            try:
                if not self._zero_confirmed:
                    self._set_frame_rate(FRAME_RATE_ZERO)
                self._wait_for_quiet()
                parser = TFminiStreamParser()
                trigger_ns = self._write(SINGLE_TRIGGER)
                deadline = trigger_ns + self._timeout_ns
                while data := self._read_byte(deadline):
                    response_ns = monotonic_ns()
                    for frame in parser.feed(data):
                        if frame.checksum_ok:
                            return TriggeredMeasurement(
                                frame, trigger_ns, response_ns, parser.stats.checksum_errors,
                            )
                raise TFminiTimeout(
                    f'No valid measurement before timeout '
                    f'({parser.stats.checksum_errors} checksum errors)'
                )
            except BaseException:
                # A late response can still be in flight. Reconfirm 0 Hz and
                # require line quiet before any subsequent trigger.
                self._zero_confirmed = False
                raise

    def close(self, *, restore_continuous: bool = False) -> None:
        """Acknowledge the shutdown rate and release the UART even on failure."""
        with self._lock:
            if not self._serial.is_open:
                return
            try:
                self._set_frame_rate(FRAME_RATE_100 if restore_continuous else FRAME_RATE_ZERO)
            finally:
                self._zero_confirmed = False
                self._serial.close()

    def _set_frame_rate(self, command: bytes) -> None:
        """Update state only after an acknowledgement echoes the requested rate."""
        self._zero_confirmed = False
        reply = self._exchange(command, len(command))
        if reply != command:
            raise TFminiProtocolError(f'Unexpected frame rate acknowledgement: {reply.hex(" ")}')
        self._zero_confirmed = command == FRAME_RATE_ZERO

    def _exchange(self, command: bytes, length: int) -> bytes:
        """Read a checksummed command reply amid possible streaming frames."""
        self._serial.reset_input_buffer()
        deadline = self._write(command) + self._timeout_ns
        buffer = bytearray()
        while data := self._read_byte(deadline):
            buffer.extend(data)
            while buffer:
                if buffer[0] == HEADER[0]:
                    if len(buffer) < 2:
                        break
                    if buffer[:2] == HEADER:
                        if len(buffer) < FRAME_SIZE:
                            break
                        if decode_frame(bytes(buffer[:FRAME_SIZE])).checksum_ok:
                            del buffer[:FRAME_SIZE]
                            continue
                elif buffer[0] == 0x5A:
                    if len(buffer) < 2:
                        break
                    if buffer[1] != length:
                        raise TFminiProtocolError(f'Unexpected reply length: {buffer[1]}')
                    if len(buffer) < length:
                        break
                    reply = bytes(buffer[:length])
                    if sum(reply[:-1]) & 0xFF != reply[-1]:
                        raise TFminiProtocolError('Invalid command reply checksum')
                    if reply[2] != command[2]:
                        raise TFminiProtocolError(f'Unexpected reply command: 0x{reply[2]:02x}')
                    return reply
                del buffer[0]
        raise TFminiTimeout(f'Timed out waiting for command 0x{command[2]:02x}')

    def _wait_for_quiet(self) -> None:
        """Discard queued data and observe a full quiet interval before triggering."""
        self._serial.reset_input_buffer()
        deadline = monotonic_ns() + self._timeout_ns
        while True:
            quiet_until = monotonic_ns() + self._quiet_ns
            if quiet_until > deadline:
                raise TFminiTimeout('UART did not become quiet before trigger')
            self._serial.timeout = self._quiet_ns / NANOSECONDS
            if not self._serial.read(1):
                return

    def _write(self, command: bytes) -> int:
        """Timestamp the start of a bounded serial write and reject short writes."""
        started = monotonic_ns()
        if self._serial.write(command) != len(command):
            raise OSError('Incomplete TFmini UART write')
        return started

    def _read_byte(self, deadline: int) -> bytes:
        """Read at most one byte within the remaining monotonic time budget."""
        remaining = deadline - monotonic_ns()
        if remaining <= 0:
            return b''
        self._serial.timeout = remaining / NANOSECONDS
        data = self._serial.read(1)
        return data if monotonic_ns() <= deadline else b''
