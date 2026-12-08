# 02 · Triggered TFmini driver

The Pi owns one UART connection. It can request the TFmini firmware version, switch to 0 Hz, request one distance frame, and close the connection. The continuous ROS 2 node still uses its existing UART path and publishes to `/sensors/tfmini/range`. The bench tool can explicitly restore 100 Hz before handing the UART back to that node.

## Read the wire first

| Transaction | Bytes sent | Reply required by the driver |
| --- | --- | --- |
| Firmware | `5A 04 01 5F` | Seven bytes with opcode `01` and a valid checksum. The supplied reply `5A 07 01 03 04 02 6B` decodes to 2.4.3 in major, minor, patch order. |
| Disable continuous output | `5A 06 03 00 00 63` | Six bytes echoing opcode `03` and the little-endian rate of zero, with a valid checksum. Verify this reply on the Pi. |
| Trigger one shot | `5A 04 04 62` | A nine-byte `59 59` measurement with a valid checksum. Verify this response on the Pi. |
| Restore continuous output | `5A 06 03 64 00 C7` | Six bytes echoing opcode `03` and the little-endian rate of 100, with a valid checksum. This is opt-in at close. |

The checksum is the low byte of the sum of all preceding bytes. Distance and strength are unsigned little-endian values. The sensor model and firmware-specific meaning of measurement bytes 6–7 still need verification, so the driver retains the raw bytes. A good checksum establishes frame integrity. Physical range and signal quality need characterization.

## `tfmini_protocol.py`

This module is the tested parser from the TFmini validation branch with repository style adjustments. It has no serial or ROS dependency.

| API | Why it exists |
| --- | --- |
| `compute_checksum`, `decode_frame` | Isolate checksum arithmetic and validate the envelope of one complete measurement. A damaged checksum can be inspected through the result. |
| `TFminiFrame` | A frozen dataclass holds the frame and checksum status. Its `distance_cm`, `strength`, `extra`, and `hex` properties decode fields or format raw bytes on demand. |
| `ParserStats` | Tracks valid frames, checksum errors and discarded bytes alongside the parser state. |
| `TFminiStreamParser.feed` | Accepts arbitrary byte fragments and retains incomplete frames. On a bad checksum it advances by one byte so a valid overlapping header can still be found. |
| `TFminiStreamParser.reset`, `_discard` | Clear partial state when reusing an instance and centralize discard accounting, respectively. The single-shot driver creates a fresh parser per trigger. |

A mutable `bytearray` supports extending and consuming the buffer, while immutable `bytes` keep a returned frame independent of future reads. A fixed-size `read(9)` is shorter code when frame alignment is guaranteed. A dropped byte or a mid-stream start breaks that guarantee on a UART.

## `tfmini_triggered.py`

This module owns serial I/O and contains the protocol state for one connection.

| API | Why it exists |
| --- | --- |
| `TFminiProtocolError`, `TFminiTimeout` | Let callers distinguish a malformed command reply from the absence of a timely valid reply or quiet line. pySerial I/O failures propagate separately. |
| `TriggeredMeasurement`, `latency_ms` | Keep the frame, corrupt-candidate count and host timestamps together. Derive latency from those timestamps in a property. |
| `TriggeredTFmini.__init__` | Validates timing settings and opens a single POSIX serial connection with bounded reads and writes. `exclusive=True` requests pySerial's advisory lock. |
| `__enter__`, `__exit__`, `close` | Implement context-manager cleanup around the entire session. Close normally requests 0 Hz and always releases the serial resource. An exception in the caller keeps priority if cleanup also fails. |
| `firmware_version` | Checks the firmware reply and returns a version tuple in display order. |
| `set_frame_rate_zero`, `_set_frame_rate` | Expose explicit initialization and centralize rate acknowledgement checks. A successful write alone leaves rate state unconfirmed. |
| `measure` | Confirms 0 Hz if needed, waits for UART silence, then accepts a checksum-valid measurement. After a failed shot, the next call revalidates 0 Hz before triggering again. |
| `_exchange` | Handles command framing separately from measurement framing. It skips valid streaming frames that can arrive while switching away from continuous operation. |
| `_wait_for_quiet` | Clears queued bytes and consumes data until an entire read interval passes without a byte. The overall quiet wait is bounded. |
| `_write`, `_read_byte` | Mark the host write start, reject short writes and cap each response read by the remaining transaction budget. |

A lock covers a whole transaction so a second thread cannot write a command and consume the first thread's reply. Stop other UART readers manually. An existing application that opens without an advisory lock can still interfere. A reader thread or async I/O would help if several device streams had to be serviced concurrently. A synchronous transaction is easier to reason about for one command and one UART. One-byte reads keep framing and deadline behavior easy to inspect at the cost of extra Python calls.

The quiet interval, 30 ms by default, deals with buffered or trailing UART traffic. It does not characterize infrared emission. Measurement frames carry no request identifier, so a reply delayed beyond the quiet interval could still resemble the next shot. The trigger timestamp is taken on the host just before the serial write. The response timestamp is taken after reading the byte that completes the valid frame. These timestamps include host scheduling, serial I/O and sensor processing and cannot establish when the optical pulse ended.

## `tfmini_validate.py`

Run this module as a standalone hardware validation script with `python -m tishtar_sensors.tfmini_validate`. It requires PySerial and has no ROS dependency.

- `main` parses settings, owns the connection with a `with` block, validates the firmware and 0 Hz replies, and counts failed trials. A single trial prints raw measurement details. The return code is 0 if all trials and cleanup succeed, 1 on failure, or 130 on Ctrl-C.
- `summarize` is a pure statistics function. It uses population standard deviation and inclusive, linearly interpolated percentiles. With one success the percentiles equal that measurement. With zero successes the latency values are JSON null. Failure rate is failed trials divided by attempted trials. The summary excludes initialization, pre-trigger quiet time and unsuccessful shots from the latency distribution.

A streaming estimator would reduce memory in a long-running service but would need an approximate quantile algorithm. Keeping 100 or 1,000 values allows exact computation of the specified interpolation. A high timeout can hide poor throughput if you look only at successful shot latency, so read the failure rate alongside the percentiles.

## `test_tfmini_triggered.py`

`FakeUART` models response bytes and time. Its constructor defines default state, `connect` records how the UART is opened, `reset_input_buffer` models queue flushing, `write` scripts replies, `read` delivers fragments and advances time, and `close` counts releases. The `uart` fixture patches the two device boundaries, serial construction and the monotonic clock. Individual tests check wire bytes, framing, timeout recovery, cleanup and reporting through the public driver or CLI. Parameterization runs the same assertion across different malformed replies, failure cases and benchmark lengths.

A fake makes timeouts deterministic and tests the logic without bench access. A pseudo-terminal would also exercise actual pySerial buffering and POSIX behavior. A hardware run is needed to verify TFmini acknowledgements, single-shot behavior and real timings.

## Run the tests and bench checks

From the repository root, run the targeted automated tests without opening a device.

```sh
cd ros2_ws/src/tishtar_sensors
python3 -m pytest -q test/test_tfmini_triggered.py
```

On the Pi, use a checkout containing the Phase 2 files. Stop the ROS TFmini node and any other process reading `/dev/ttyS0` before running these commands. Run as a user with access to that device.

```sh
cd ~/workspace/tishtar-robot
python3 -m venv ~/.venvs/tishtar-tfmini
source ~/.venvs/tishtar-tfmini/bin/activate
python -m pip install pyserial==3.5
export PYTHONPATH="$PWD/ros2_ws/src/tishtar_sensors${PYTHONPATH:+:$PYTHONPATH}"

python -m tishtar_sensors.tfmini_validate --port /dev/ttyS0 --baudrate 115200 --timeout 0.5 --count 1
python -m tishtar_sensors.tfmini_validate --port /dev/ttyS0 --baudrate 115200 --timeout 0.5 --count 100
python -m tishtar_sensors.tfmini_validate --port /dev/ttyS0 --baudrate 115200 --timeout 0.5 --count 1000
```

Start with a stationary target and one shot. Confirm version 2.4.3, a matching 0 Hz acknowledgement, a raw `59 59` frame with distance and signal strength, and a zero exit status. Move the target to another known distance and repeat before running the longer benchmarks. Those benchmarks assess communication and latency. They cannot validate the infrared guard interval. The driver sends no permanent-save command. To resume continuous output after a successful check, rerun the single-shot command with `--restore-100-hz` before restarting the continuous ROS node.

### Verify the Pi's SSH identity

Use a trusted Pi console or an already trusted management connection to display the Ed25519 fingerprint.

```sh
ssh-keygen -E sha256 -lf /etc/ssh/ssh_host_ed25519_key.pub
```

On your workstation, open `ssh -o StrictHostKeyChecking=ask -o HostKeyAlgorithms=ssh-ed25519 sepid@pi`. Compare the fingerprint prompt to the trusted value. Accept it only if they match exactly. Use strict checking for subsequent connections.

```sh
ssh -o StrictHostKeyChecking=yes sepid@pi
```

If SSH reports an existing key mismatch, verify the hostname, machine and any known key rotation with the Pi console before changing the saved entry. You can also run the hardware procedure directly at the Pi console.

## Exercises

1. **Parser.** Build a valid frame for 300 cm and strength 4,096 using integer-to-bytes conversions. Add a leading `59` and feed it one byte at a time. Predict when a result becomes available and inspect the parser counters.
2. **Driver.** Add a test in which the UART write is short on the trigger. Check that the next shot revalidates 0 Hz and the port still closes. Explain why a short write leaves device state uncertain.
3. **Benchmark.** Feed the report function latencies `[1, 2, 10]` with five attempts. Compute the expected failure rate and p95 by hand, then check them with a unit test.
4. **Test double.** Extend the fake with a queue of arrival times. Model a stale response which arrives only after the quiet interval. Demonstrate what the protocol can observe and describe the extra information needed to associate that response with the correct trigger.
