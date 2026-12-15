"""Little-robot voice: chirps, whistles and warbles synthesised on the fly.

No sound files: every phrase is generated from a few primitives (gliding
tones with vibrato, trills, blips) with some randomness, so the robot never
says exactly the same thing twice. Played with `aplay` on the I2S amp
(googlevoicehat overlay). Standard library only.
"""

from __future__ import annotations

import io
import math
import random
import shutil
import subprocess
import threading
import wave
from array import array
from pathlib import Path

RATE = 32000
DEFAULT_DEVICE = "plughw:CARD=sndrpigooglevoi"

# Which phrase each motion says. Motions not listed stay silent (walking etc.).
ACTION_MOODS = {
    "talk": "chatter", "chatter": "chatter", "quack": "quack",
    "laugh": "laugh", "happy": "happy", "happy_waddle": "happy",
    "sing": "sing", "dance": "dance",
    "think": "think", "curious": "question", "look_around": "question",
    "head_shake": "no", "sleepy": "sleepy", "yawn": "yawn", "stretch": "yawn",
    "jump": "surprise", "peck": "blip", "preen": "chatter",
}

MOODS = ["chatter", "happy", "laugh", "sing", "think", "question", "no",
         "surprise", "sleepy", "yawn", "quack", "dance", "blip"]

MOOD_LABELS = {
    "chatter": "おしゃべり", "happy": "うれしい", "laugh": "笑う", "sing": "うた",
    "think": "考え中", "question": "はてな？", "no": "いやいや", "surprise": "びっくり",
    "sleepy": "ねむい", "yawn": "あくび", "quack": "クワッ", "dance": "ダンス", "blip": "ピッ",
}


class Phrase:
    """Collects samples (floats in -1..1) built from tone primitives."""

    def __init__(self, rng: random.Random):
        self.rng = rng
        self.buf = array("f")
        self.phase = 0.0

    # -- primitives ----------------------------------------------------------
    def tone(self, f0: float, f1: float | None = None, dur: float = 0.1, curve: float = 1.0,
             vib_hz: float = 0.0, vib_depth: float = 0.0, amp: float = 1.0,
             attack: float = 0.006, release: float = 0.02) -> "Phrase":
        """A whistle gliding from f0 to f1 Hz. curve > 1 bends late, < 1 bends early.
        vib_* adds a frequency wobble (depth as a fraction of the pitch)."""
        f1 = f0 if f1 is None else f1
        n = max(1, int(dur * RATE))
        a_n, r_n = max(1, int(attack * RATE)), max(1, int(release * RATE))
        two_pi = 2 * math.pi
        for i in range(n):
            t = i / n
            f = f0 * (f1 / f0) ** (t ** curve)  # exponential glide sounds natural for pitch
            if vib_hz:
                f *= 1 + vib_depth * math.sin(two_pi * vib_hz * i / RATE)
            self.phase += two_pi * f / RATE
            p = self.phase
            # Sine plus a little 2nd/3rd harmonic, softly clipped: bright but not harsh.
            # Fewer overtones on high notes so they stay below the Nyquist limit.
            h = max(0.0, min(1.0, (3800 - f) / 2500))
            s = math.sin(p) + h * (0.28 * math.sin(2 * p) + 0.12 * math.sin(3 * p))
            s = math.tanh((0.6 + 0.8 * h) * s) / math.tanh(1.4 * 1.4)
            env = min(1.0, i / a_n, (n - i) / r_n)
            self.buf.append(s * env * amp)
        return self

    def rest(self, dur: float) -> "Phrase":
        self.buf.extend([0.0] * int(dur * RATE))
        self.phase = 0.0
        return self

    def trill(self, fa: float, fb: float, dur: float, rate_hz: float = 20, amp: float = 1.0) -> "Phrase":
        """Fast alternation between two pitches (the classic warble)."""
        n = max(1, int(dur * RATE))
        two_pi = 2 * math.pi
        for i in range(n):
            sel = 0.5 + 0.5 * math.tanh(6 * math.sin(two_pi * rate_hz * i / RATE))
            f = fa + (fb - fa) * sel
            self.phase += two_pi * f / RATE
            h = max(0.0, min(1.0, (3800 - f) / 2500))
            s = math.sin(self.phase) + 0.2 * h * math.sin(2 * self.phase)
            env = min(1.0, i / 120, (n - i) / 400)
            self.buf.append(math.tanh((0.6 + 0.8 * h) * s) * env * amp * 0.85)
        return self

    def blip(self, f: float, dur: float = 0.06) -> "Phrase":
        r = self.rng
        return self.tone(f, f * r.choice([0.8, 1.0, 1.25, 1.5]), dur, curve=r.uniform(0.5, 2))


# -- phrases -------------------------------------------------------------------
def _chatter(p: Phrase) -> None:
    r = p.rng
    for _ in range(r.randint(5, 9)):
        f = r.uniform(900, 2600)
        kind = r.random()
        if kind < 0.5:
            p.blip(f, r.uniform(0.04, 0.11))
        elif kind < 0.8:
            p.tone(f, f * r.uniform(0.6, 1.6), r.uniform(0.08, 0.16), vib_hz=r.uniform(0, 30), vib_depth=0.04)
        else:
            p.trill(f, f * 1.3, r.uniform(0.08, 0.14), r.uniform(18, 28))
        p.rest(r.uniform(0.01, 0.06))


def _happy(p: Phrase) -> None:
    r = p.rng
    f = r.uniform(900, 1200)
    for _ in range(r.randint(3, 5)):
        p.tone(f, f * 1.5, r.uniform(0.06, 0.09), curve=0.6).rest(0.025)
        f *= r.uniform(1.12, 1.25)
    p.trill(f, f * 1.25, 0.25, 24)
    p.tone(f * 1.2, f * 1.8, 0.12, curve=0.5)


def _laugh(p: Phrase) -> None:
    r = p.rng
    f = r.uniform(2200, 2700)
    for _ in range(r.randint(3, 5)):
        p.trill(f, f * 0.75, r.uniform(0.12, 0.18), r.uniform(16, 22)).rest(r.uniform(0.04, 0.07))
        f *= r.uniform(0.88, 0.95)
    p.tone(f, f * 1.6, 0.1, curve=0.5)


def _sing(p: Phrase) -> None:
    r = p.rng
    base = r.choice([523.3, 587.3, 659.3])
    scale = [0, 2, 4, 7, 9, 12, 14, 16]  # major pentatonic, two octaves
    idx = r.randint(0, 3)
    for _ in range(r.randint(6, 9)):
        idx = max(0, min(len(scale) - 1, idx + r.choice([-2, -1, 1, 1, 2])))
        f = base * 2 ** (scale[idx] / 12) * 2
        dur = r.choice([0.13, 0.13, 0.2, 0.26])
        p.tone(f * 0.97, f, dur, curve=0.3, vib_hz=6.5, vib_depth=0.02, release=0.04).rest(0.03)
    p.tone(f, f * 1.5, 0.3, vib_hz=7, vib_depth=0.03, release=0.12)


def _think(p: Phrase) -> None:
    r = p.rng
    f = r.uniform(550, 700)
    p.tone(f, f * 1.15, 0.35, vib_hz=5, vib_depth=0.05).tone(f * 1.15, f * 0.9, 0.3, vib_hz=5, vib_depth=0.05)
    p.rest(0.12)
    for _ in range(3):
        p.blip(r.uniform(700, 1000), 0.05).rest(0.07)
    p.tone(f * 1.4, f * 2.6, 0.18, curve=2.0)


def _question(p: Phrase) -> None:
    r = p.rng
    f = r.uniform(700, 900)
    p.blip(f * 1.5, 0.05).rest(0.04)
    p.tone(f, f * r.uniform(2.6, 3.2), r.uniform(0.25, 0.35), curve=2.4, vib_hz=12, vib_depth=0.015)


def _no(p: Phrase) -> None:
    r = p.rng
    f = r.uniform(1300, 1600)
    for k in range(2):
        p.tone(f, f * 0.55, 0.16, curve=0.7).rest(0.06)
        f *= 0.9
    p.trill(500, 380, 0.18, 14, amp=0.8)


def _surprise(p: Phrase) -> None:
    r = p.rng
    p.tone(r.uniform(350, 450), r.uniform(2800, 3400), 0.22, curve=1.8)
    p.trill(3000, 2400, 0.16, 26, amp=0.8)


def _sleepy(p: Phrase) -> None:
    r = p.rng
    f = r.uniform(1300, 1500)
    p.tone(f, f * 0.3, 1.0, curve=0.8, vib_hz=4, vib_depth=0.03, release=0.25, amp=0.8)
    p.rest(0.1).tone(260, 220, 0.25, amp=0.5, release=0.15)


def _yawn(p: Phrase) -> None:
    r = p.rng
    f = r.uniform(500, 600)
    p.tone(f, f * 2.2, 0.45, curve=0.6, vib_hz=5, vib_depth=0.02)
    p.tone(f * 2.2, f * 0.45, 0.9, curve=1.2, vib_hz=3.5, vib_depth=0.04, release=0.3, amp=0.85)


def _quack(p: Phrase) -> None:
    r = p.rng
    for _ in range(r.randint(1, 2)):
        f = r.uniform(1500, 1900)
        p.tone(f, f * 0.5, 0.09, curve=0.5).rest(0.07)


def _dance(p: Phrase) -> None:
    r = p.rng
    beat = r.uniform(0.15, 0.19)
    notes = r.choice([[1046, 1318, 1568, 1318], [988, 1175, 1480, 1760], [880, 1318, 1046, 1568]])
    for k in range(8):
        f = notes[k % len(notes)]
        p.tone(f, f * (1.2 if k % 2 else 0.9), beat * 0.55, curve=0.5).rest(beat * 0.45)
    p.trill(notes[-1], notes[-1] * 1.25, 0.2, 24)


def _blip(p: Phrase) -> None:
    p.blip(p.rng.uniform(1500, 2400), 0.06)


PHRASES = {
    "chatter": _chatter, "happy": _happy, "laugh": _laugh, "sing": _sing, "think": _think,
    "question": _question, "no": _no, "surprise": _surprise, "sleepy": _sleepy,
    "yawn": _yawn, "quack": _quack, "dance": _dance, "blip": _blip,
}


def render(mood: str, volume: int = 70, seed: int | None = None) -> bytes:
    """Return a mono 16-bit WAV of one phrase. volume is 0-100."""
    p = Phrase(random.Random(seed))
    PHRASES[mood](p)
    p.rest(0.03)
    gain = 0.92 * (max(0, min(100, volume)) / 100) ** 1.6
    pcm = array("h", (int(max(-1.0, min(1.0, s)) * gain * 32767) for s in p.buf))
    out = io.BytesIO()
    with wave.open(out, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(RATE)
        w.writeframes(pcm.tobytes())
    return out.getvalue()


def speaker_present() -> bool:
    try:
        return "sndrpigooglevoi" in Path("/proc/asound/cards").read_text()
    except OSError:
        return False


class Voice:
    """Plays phrases in the background; a new phrase cuts off the previous one."""

    def __init__(self, settings, dry: bool = False):
        self.settings = settings
        self.dry = dry or shutil.which("aplay") is None
        self.proc: subprocess.Popen | None = None
        self.last_wav: bytes = b""
        self._lock = threading.Lock()

    def for_action(self, action: str) -> None:
        mood = ACTION_MOODS.get(action)
        if mood:
            self.say(mood)

    def say(self, mood: str, force: bool = False) -> bool:
        if mood not in PHRASES or not (force or self.settings.sound_enabled):
            return False
        threading.Thread(target=self._play, args=(mood,), daemon=True).start()
        return True

    def _play(self, mood: str) -> None:
        wav = render(mood, self.settings.sound_volume)
        with self._lock:
            self.last_wav = wav
            self.stop()
            if self.dry:
                return
            try:
                self.proc = subprocess.Popen(
                    ["aplay", "-q", "-D", self.settings.sound_device, "-"],
                    stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                self.proc.stdin.write(wav)
                self.proc.stdin.close()
            except OSError:
                self.proc = None

    def stop(self) -> None:
        p, self.proc = self.proc, None
        if p and p.poll() is None:
            p.terminate()
