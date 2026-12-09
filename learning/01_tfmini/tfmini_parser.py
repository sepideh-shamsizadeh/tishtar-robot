def parse_frame(frame: bytes) -> dict:
    """
    Parse a single frame of data from the TFmini sensor.

    Args:
        frame (bytes): A byte string representing a single frame of data.
"""
    if len(frame)!=9:
        raise ValueError("Frame must be exactly 9 bytes")

    if frame[0] != 0x59 and frame[1]!=0x59:
        raise ValueError("Frame must start with 0x59 0x59")

    calculated_checksum = sum(frame[:8])%256
    expected_checksum = frame[-1]

    if calculated_checksum != expected_checksum:
        raise ValueError(f"Checksum mismatch: calculated {calculated_checksum}, expected {expected_checksum}")

    low_byte = frame[2]
    high_byte = frame[3]
    distance = (high_byte << 8) | low_byte