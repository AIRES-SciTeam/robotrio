"""Whole-degree motor quantization with hysteresis for visual mirroring."""

import math


class MotorQuantizer:
    def __init__(self, hysteresis_deg=0.25):
        if not math.isfinite(hysteresis_deg) or not 0 <= hysteresis_deg < 0.5:
            raise ValueError("hysteresis_deg must be in [0, 0.5)")
        self.hysteresis_deg = hysteresis_deg
        self.positions = {}

    def preview(self, motor_degrees):
        """Return quantized positions without changing state until the frame is valid."""
        result = {}
        for motor_id, raw_deg in motor_degrees.items():
            previous = self.positions.get(motor_id)
            if previous is None or abs(raw_deg - previous) > 0.5 + self.hysteresis_deg:
                result[motor_id] = math.floor(raw_deg + 0.5)
            else:
                result[motor_id] = previous
        return result

    def commit(self, positions):
        self.positions = positions
