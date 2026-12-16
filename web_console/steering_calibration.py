"""Translate steering relative to the measured straight-ahead position into UART units."""

import json
from pathlib import Path


calibration_path = Path(__file__).with_name("static") / "steering_calibration.json"
with calibration_path.open(encoding="utf-8") as file:
    calibration = json.load(file)

LEFT_LIMIT_CMD = calibration["left_limit_cmd"]
CENTER_CMD = calibration["center_cmd"]
RIGHT_LIMIT_CMD = calibration["right_limit_cmd"]

if (not all(type(cmd) is int for cmd in (LEFT_LIMIT_CMD, CENTER_CMD, RIGHT_LIMIT_CMD))
        or not -1500 <= LEFT_LIMIT_CMD < CENTER_CMD < RIGHT_LIMIT_CMD <= 1500):
    raise ValueError("Invalid steering calibration: limits must bracket the center within the UART range")


def calibrated_steer(command: int, full_scale: int = 1500) -> int:
    """Map logical zero to straight ahead, keeping both raw endpoints bounded."""
    bounded = max(-full_scale, min(full_scale, command))
    span = CENTER_CMD - LEFT_LIMIT_CMD if bounded < 0 else RIGHT_LIMIT_CMD - CENTER_CMD
    # Round half-steps the same way as the browser's Math.round().
    delta = (2 * bounded * span + full_scale) // (2 * full_scale)
    return CENTER_CMD + delta
