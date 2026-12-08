# Phase 2 TFmini hardware validation

The operator ran the Phase 2 benchmark on a Raspberry Pi 4 with TFmini firmware 2.4.3, PySerial 3.5 and `/dev/ttyS0` at 115200 baud. The operator reported that all provisional UART acceptance criteria passed.

| Trials | Successes | Failures | Mean (ms) | Population SD (ms) | p50 (ms) | p95 (ms) | p99 (ms) | Max (ms) |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 100 | 100 | 0 | 11.877468 | 0.359910 | 11.958005 | 12.345752 | 12.469268 | 12.731231 |
| 1,000 | 1,000 | 0 | 11.883955 | 0.462214 | 11.938117 | 12.331945 | 12.444234 | 18.736841 |

## Reproduce

Use the Phase 2 implementation at commit `569b15d` or a later checkout with the same driver. Stop other readers of the UART. Keep the robot and target stationary. From the repository on the Pi, activate the PySerial 3.5 environment described in the [bench instructions](../learning/02-triggered-tfmini-driver.md#run-the-tests-and-bench-checks), then run:

```sh
export PYTHONPATH="$PWD/ros2_ws/src/tishtar_sensors${PYTHONPATH:+:$PYTHONPATH}"
python -m tishtar_sensors.tfmini_validate --port /dev/ttyS0 --baudrate 115200 --timeout 0.5 --quiet-interval 0.03 --count 1
python -m tishtar_sensors.tfmini_validate --port /dev/ttyS0 --baudrate 115200 --timeout 0.5 --quiet-interval 0.03 --count 100
python -m tishtar_sensors.tfmini_validate --port /dev/ttyS0 --baudrate 115200 --timeout 0.5 --quiet-interval 0.03 --count 1000
```

Archive the terminal output with the checkout hash, sensor firmware, target setup and Pi load for future comparisons.

## Limitations

The reported latency runs from the host's UART write start to receipt of a checksum-valid response. It excludes the pre-trigger UART quiet interval, startup, and shutdown. A valid frame establishes communication and framing. Range accuracy, sensor-internal timing, electrical or optical pulse duration, and camera interference were outside this benchmark. Zero failures describe these trials under the bench conditions and do not establish a failure-free link. The longest observed latency was 18.736841 ms. It is an observation rather than a bound. Only aggregate benchmark results were supplied, so individual trials and operating conditions cannot be reconstructed.
