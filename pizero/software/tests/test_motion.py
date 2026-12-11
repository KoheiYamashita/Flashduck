"""Run every action against the simulator and check the safety limits.

  cd pizero/software && python -m unittest discover -s tests -v
"""

import sys
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from flashduck_pi import movements  # noqa: E402
from flashduck_pi.config import (MOUTH, MOUTH_MAX_ANGLE, MOUTH_MIN_ANGLE, NECK,  # noqa: E402
                                 NECK_LEFT_ANGLE, NECK_RIGHT_ANGLE, Settings)
from flashduck_pi.controller import ACTIONS, Controller  # noqa: E402
from flashduck_pi.driver import SimDriver  # noqa: E402


class FastClock:
    """Speeds up time so the full action list runs in seconds."""

    def __init__(self, factor=40.0):
        self.factor = factor
        self.t = 0.0

    def monotonic(self):
        return self.t

    def sleep(self, s):
        self.t += max(s, 0.0005)


class MotionTest(unittest.TestCase):
    def setUp(self):
        self.clock = FastClock()
        movements.time = self.clock
        import flashduck_pi.oscillator as osc
        osc.time = self.clock
        import flashduck_pi.driver as drv
        drv.time = self.clock
        self.settings = Settings()
        self.driver = SimDriver()
        self.duck = movements.Flashduck(self.driver, self.settings)

    def test_every_action_respects_limits(self):
        ctrl = Controller.__new__(Controller)  # no worker thread: call _do directly
        ctrl.duck, ctrl.settings = self.duck, self.settings
        from flashduck_pi.controller import Request
        for name in ACTIONS:
            with self.subTest(action=name):
                self.driver.history.clear()
                ctrl._do(Request(name, steps=1, speed=800, direction=1, amount=0))
                self.assertTrue(self.driver.history, name)
                ch = self.settings.channels
                mouth = [a for _, c, a in self.driver.history if c == ch[MOUTH]]
                neck = [a for _, c, a in self.driver.history if c == ch[NECK]]
                for a in mouth:
                    self.assertGreaterEqual(a, MOUTH_MIN_ANGLE)
                    self.assertLessEqual(a, MOUTH_MAX_ANGLE)
                for a in neck:
                    self.assertGreaterEqual(a, NECK_LEFT_ANGLE)
                    self.assertLessEqual(a, NECK_RIGHT_ANGLE)
                for _, _, a in self.driver.history:
                    self.assertTrue(0 <= a <= 180)

    def test_walk_moves_legs(self):
        self.duck.walk(1, 700)
        moved = {c for _, c, a in self.driver.history if a != 90}
        self.assertTrue(set(self.settings.channels[:4]) & moved)

    def test_stop_interrupts(self):
        self.duck.request_stop()
        t0 = self.clock.t
        self.duck.walk(10, 1000)
        self.assertLess(self.clock.t - t0, 0.5)


if __name__ == "__main__":
    unittest.main()
