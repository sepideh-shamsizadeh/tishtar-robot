# Copyright 2026 TISHTAR contributors
# SPDX-License-Identifier: Apache-2.0

"""Run a manual TFmini single-shot check or latency benchmark on a Pi."""

import argparse
import json
import logging
from statistics import mean, pstdev, quantiles

from .tfmini_triggered import TFminiProtocolError, TriggeredTFmini

LOGGER = logging.getLogger(__name__)


def summarize(latencies_ms: list[float], attempts: int) -> dict[str, int | float | None]:
    """Report successful-shot latency statistics and overall failure rate."""
    successes = len(latencies_ms)
    percentiles = (
        quantiles(latencies_ms, n=100, method='inclusive')
        if successes >= 2 else latencies_ms * 99
    )
    return {
        'attempts': attempts,
        'successes': successes,
        'failures': attempts - successes,
        'failure_rate': (attempts - successes) / attempts,
        'mean_ms': mean(latencies_ms) if successes else None,
        'stddev_ms': pstdev(latencies_ms) if successes else None,
        'p50_ms': percentiles[49] if successes else None,
        'p95_ms': percentiles[94] if successes else None,
        'p99_ms': percentiles[98] if successes else None,
        'max_ms': max(latencies_ms) if successes else None,
    }


def main(argv: list[str] | None = None) -> int:
    """Validate one measurement by default, or run a requested benchmark."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='/dev/ttyS0')
    parser.add_argument('--baudrate', type=int, default=115200)
    parser.add_argument('--timeout', type=float, default=0.5, help='UART deadline in seconds')
    parser.add_argument(
        '--quiet-interval', type=float, default=0.03,
        help='Required UART silence before triggering, in seconds',
    )
    parser.add_argument('--count', type=int, default=1, help='Number of trigger trials')
    parser.add_argument(
        '--restore-100-hz', action='store_true',
        help='Explicitly restore continuous emission on a successful run',
    )
    args = parser.parse_args(argv)
    if args.count < 1:
        parser.error('--count must be positive')
    logging.basicConfig(level=logging.INFO, format='%(levelname)s %(name)s %(message)s')

    latencies = []
    try:
        with TriggeredTFmini(
            port=args.port, baudrate=args.baudrate, timeout=args.timeout,
            quiet_interval=args.quiet_interval,
        ) as sensor:
            firmware = '.'.join(map(str, sensor.firmware_version()))
            LOGGER.info('Firmware version %s', firmware)
            sensor.set_frame_rate_zero()
            LOGGER.info('Received matching 0 Hz acknowledgement')
            for trial in range(1, args.count + 1):
                try:
                    sample = sensor.measure()
                except (OSError, TFminiProtocolError) as exc:
                    LOGGER.warning('Trial %d failed (%s): %s', trial, type(exc).__name__, exc)
                    continue
                latencies.append(sample.latency_ms)
                if sample.checksum_errors:
                    LOGGER.warning(
                        'Trial %d recovered after %d checksum errors',
                        trial, sample.checksum_errors,
                    )
                if args.count == 1:
                    print(json.dumps({
                        'distance_cm': sample.frame.distance_cm,
                        'strength': sample.frame.strength,
                        'extra_hex': sample.frame.extra.hex(),
                        'raw_hex': sample.frame.hex,
                        'trigger_monotonic_ns': sample.trigger_ns,
                        'response_monotonic_ns': sample.response_ns,
                        'latency_ms': sample.latency_ms,
                    }))
            if args.restore_100_hz and len(latencies) == args.count:
                sensor.close(restore_continuous=True)
                LOGGER.info('Received matching 100 Hz acknowledgement')
    except KeyboardInterrupt:
        LOGGER.info('Interrupted after %d successful trials', len(latencies))
        return 130
    except (OSError, TFminiProtocolError, ValueError) as exc:
        LOGGER.error('TFmini validation failed: %s', exc)
        return 1

    print(json.dumps(summarize(latencies, args.count), indent=2))
    return int(len(latencies) != args.count)


if __name__ == '__main__':
    raise SystemExit(main())
