"""Robot voice: every phrase renders, volume scales, actions map to phrases."""

import io
import sys
import unittest
import wave
from array import array
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from flashduck_pi.config import Settings  # noqa: E402
from flashduck_pi.controller import ACTIONS  # noqa: E402
from flashduck_pi.sound import ACTION_MOODS, MOODS, PHRASES, RATE, Voice, render  # noqa: E402


def peak(wav: bytes) -> int:
    w = wave.open(io.BytesIO(wav))
    a = array("h", w.readframes(w.getnframes()))
    return max(abs(x) for x in a)


class SoundTests(unittest.TestCase):
    def test_every_phrase_renders(self):
        self.assertEqual(set(MOODS), set(PHRASES))
        for m in MOODS:
            w = wave.open(io.BytesIO(render(m, 70, seed=3)))
            self.assertEqual(w.getframerate(), RATE)
            self.assertGreater(w.getnframes() / RATE, 0.05, m)
            self.assertLess(w.getnframes() / RATE, 3.0, m)

    def test_volume(self):
        self.assertEqual(peak(render("happy", 0, seed=1)), 0)
        self.assertLess(peak(render("happy", 30, seed=1)), peak(render("happy", 100, seed=1)))
        self.assertLessEqual(peak(render("laugh", 100, seed=1)), 32767)

    def test_varies(self):
        self.assertNotEqual(render("chatter", 70, seed=1), render("chatter", 70, seed=2))

    def test_action_map(self):
        for action, mood in ACTION_MOODS.items():
            self.assertIn(action, ACTIONS)
            self.assertIn(mood, PHRASES)

    def test_voice_respects_switch(self):
        s = Settings()
        v = Voice(s, dry=True)
        s.sound_enabled = False
        self.assertFalse(v.say("happy"))
        self.assertTrue(v.say("happy", force=True))


if __name__ == "__main__":
    unittest.main()
