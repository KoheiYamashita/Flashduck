"""Servo output drivers: PCA9685 over I2C, and a simulator for testing."""

from __future__ import annotations

import threading
import time

from .config import Settings

# PCA9685 registers
_MODE1 = 0x00
_MODE2 = 0x01
_PRESCALE = 0xFE
_LED0_ON_L = 0x06
_ALL_LED_OFF_H = 0xFD


class ServoDriver:
    """Interface: write an angle (0-180) to a PCA9685 channel, or release it."""

    def write_angle(self, channel: int, angle: float) -> None:
        raise NotImplementedError

    def release(self, channel: int) -> None:
        raise NotImplementedError

    def release_all(self) -> None:
        raise NotImplementedError

    def close(self) -> None:
        pass


class PCA9685Driver(ServoDriver):
    """Minimal PCA9685 driver (no Adafruit dependency), using smbus2."""

    def __init__(self, settings: Settings):
        from smbus2 import SMBus  # imported here so the simulator works without it

        self.s = settings
        self.bus = SMBus(settings.i2c_bus)
        self.addr = settings.i2c_address
        self.lock = threading.Lock()
        self._set_frequency(settings.pwm_frequency)
        self.period_us = 1_000_000.0 / settings.pwm_frequency

    def _w(self, reg: int, val: int) -> None:
        self.bus.write_byte_data(self.addr, reg, val & 0xFF)

    def _set_frequency(self, hz: float) -> None:
        prescale = int(round(25_000_000.0 / (4096 * hz)) - 1)
        self._w(_MODE1, 0x10)          # sleep
        self._w(_PRESCALE, prescale)
        self._w(_MODE2, 0x04)          # totem pole outputs
        self._w(_MODE1, 0x20)          # wake, auto-increment
        time.sleep(0.005)
        self._w(_MODE1, 0xA0)          # restart + auto-increment

    def write_angle(self, channel: int, angle: float) -> None:
        angle = max(0.0, min(180.0, angle))
        us = self.s.pulse_min_us + (self.s.pulse_max_us - self.s.pulse_min_us) * angle / 180.0
        ticks = int(round(us * 4096.0 / self.period_us))
        reg = _LED0_ON_L + 4 * channel
        with self.lock:
            self.bus.write_i2c_block_data(self.addr, reg, [0, 0, ticks & 0xFF, ticks >> 8])

    def release(self, channel: int) -> None:
        reg = _LED0_ON_L + 4 * channel
        with self.lock:
            self.bus.write_i2c_block_data(self.addr, reg, [0, 0, 0, 0x10])  # full off

    def release_all(self) -> None:
        with self.lock:
            self._w(_ALL_LED_OFF_H, 0x10)

    def close(self) -> None:
        try:
            self.release_all()
        finally:
            self.bus.close()


class SimDriver(ServoDriver):
    """Records commands instead of moving hardware. Used by tests and --sim."""

    def __init__(self, settings: Settings | None = None):
        self.angles: dict[int, float] = {}
        self.history: list[tuple[float, int, float]] = []

    def write_angle(self, channel: int, angle: float) -> None:
        self.angles[channel] = angle
        self.history.append((time.monotonic(), channel, angle))

    def release(self, channel: int) -> None:
        self.angles.pop(channel, None)

    def release_all(self) -> None:
        self.angles.clear()


def make_driver(settings: Settings, simulate: bool = False) -> ServoDriver:
    return SimDriver(settings) if simulate else PCA9685Driver(settings)
