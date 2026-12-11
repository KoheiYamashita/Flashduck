"""Sinusoidal servo oscillator.

Python port of firmware/voice/main/boards/flashduck/oscillator.{h,cc}:
  (c) Juan Gonzalez-Gomez (Obijuan), Dec 2011
  (c) txp666 for esp32, 2025-03
  GPL license (as in the original file)
"""

from __future__ import annotations

import math
import time

from .driver import ServoDriver


def millis() -> float:
    return time.monotonic() * 1000.0


class Oscillator:
    def __init__(self, driver: ServoDriver, channel: int, trim: int = 0,
                 min_pos: int = 0, max_pos: int = 180):
        self.driver = driver
        self.channel = channel
        self.trim = trim
        self.min_pos = min_pos
        self.max_pos = max_pos
        self.diff_limit = 0
        self.sampling_period = 30.0
        self.period = 2000.0
        self.number_samples = self.period / self.sampling_period
        self.inc = 2 * math.pi / self.number_samples
        self.amplitude = 45
        self.phase = 0.0
        self.phase0 = 0.0
        self.offset = 0
        self.stop = False
        self.rev = False
        self.pos = 90
        self.previous_millis = 0.0
        self.previous_command_millis = millis()

    def set_period(self, period_ms: float) -> None:
        self.period = float(period_ms)
        self.number_samples = self.period / self.sampling_period
        self.inc = 2 * math.pi / self.number_samples

    def set_range(self, min_pos: int, max_pos: int) -> None:
        self.min_pos, self.max_pos = min_pos, max_pos

    def _next_sample(self) -> bool:
        now = millis()
        if now - self.previous_millis > self.sampling_period:
            self.previous_millis = now
            return True
        return False

    def refresh(self) -> None:
        if self._next_sample():
            if not self.stop:
                pos = round(self.amplitude * math.sin(self.phase + self.phase0) + self.offset)
                if self.rev:
                    pos = -pos
                self.write(pos + 90)
            self.phase += self.inc

    def write(self, position: int) -> None:
        now = millis()
        if self.diff_limit > 0:
            limit = max(1, int((now - self.previous_command_millis) * self.diff_limit / 1000))
            if abs(position - self.pos) > limit:
                self.pos += -limit if position < self.pos else limit
            else:
                self.pos = position
        else:
            self.pos = position
        self.previous_command_millis = now
        angle = self.pos + self.trim
        angle = min(max(angle, self.min_pos), self.max_pos)  # hard joint limit
        self.driver.write_angle(self.channel, angle)
