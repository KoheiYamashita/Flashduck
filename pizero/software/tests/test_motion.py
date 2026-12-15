"""Run every action against the simulator and check the safety limits.

  cd pizero/software && python -m unittest discover -s tests -v
"""

import json
import sys
import tempfile
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from flashduck_pi import movements  # noqa: E402
from flashduck_pi.config import (JOINT_NAMES, JOINT_RANGE, NECK, NECK_LEFT_ANGLE,  # noqa: E402
                                 NECK_RIGHT_ANGLE, NEUTRAL_POSE, SERVO_COUNT, Settings)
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
                self.assertTrue({c for _, c, _ in self.driver.history} <= set(ch), name)
                neck = [a for _, c, a in self.driver.history if c == ch[NECK]]
                for a in neck:
                    self.assertGreaterEqual(a, NECK_LEFT_ANGLE)
                    self.assertLessEqual(a, NECK_RIGHT_ANGLE)
                for _, _, a in self.driver.history:
                    self.assertTrue(0 <= a <= 180)

    def test_five_joints(self):
        self.assertEqual(SERVO_COUNT, 5)
        for seq in (JOINT_NAMES, NEUTRAL_POSE, JOINT_RANGE, self.settings.channels,
                    self.settings.trims, self.duck.servo):
            self.assertEqual(len(seq), SERVO_COUNT)
        self.assertEqual(self.settings.channels, [4, 5, 6, 7, 8])
        self.assertNotIn("mouth", JOINT_NAMES)
        self.assertFalse([a for a in ACTIONS if a.startswith("mouth")])

    def test_legacy_six_joint_config_loads(self):
        legacy = {"channels": [4, 5, 6, 7, 8, 9], "trims": [1, -2, 3, -4, 5, 6],
                  "gait": {"speed": 650}}
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "config.json"
            path.write_text(json.dumps(legacy), encoding="utf-8")
            s = Settings.load(path)
        self.assertEqual(s.channels, [4, 5, 6, 7, 8])
        self.assertEqual(s.trims, [1, -2, 3, -4, 5])
        self.assertEqual(s.gait.speed, 650)
        movements.Flashduck(SimDriver(), s).home()

    def test_short_config_is_padded(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "config.json"
            path.write_text(json.dumps({"channels": [0, 1], "trims": [2]}), encoding="utf-8")
            s = Settings.load(path)
        self.assertEqual(s.channels, [0, 1, 6, 7, 8])
        self.assertEqual(s.trims, [2, 0, 0, 0, 0])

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
