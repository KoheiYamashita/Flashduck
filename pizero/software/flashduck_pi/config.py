"""Joint map, safety limits and persisted calibration for the Pi Zero build.

Angles follow the official firmware (firmware/voice/main/boards/flashduck):
legs/feet are neutral at 90 deg, the neck faces forward at 135 deg, and the
mouth is closed at 45 deg and may open to 60 deg at most.
"""

from __future__ import annotations

import json
import os
from dataclasses import asdict, dataclass, field
from pathlib import Path

# Logical joint indexes (same order as the official firmware).
LEFT_LEG = 0
RIGHT_LEG = 1
LEFT_FOOT = 2
RIGHT_FOOT = 3
NECK = 4
MOUTH = 5
SERVO_COUNT = 6

JOINT_NAMES = ["left_leg", "right_leg", "left_foot", "right_foot", "neck", "mouth"]

FORWARD = 1
BACKWARD = -1
LEFT = 1
RIGHT = -1
BOTH = 0

# Neck: forward = 135, left = 45, right = 180 (servo end stop).
NECK_CENTER = 135
NECK_LEFT_ANGLE = 45
NECK_RIGHT_ANGLE = 180

# Mouth: closed 45, fully open 60. Never exceed 60.
MOUTH_CLOSED = 45
MOUTH_OPEN_AMOUNT = 15
MOUTH_OPEN = MOUTH_CLOSED + MOUTH_OPEN_AMOUNT
MOUTH_MIN_ANGLE = 45
MOUTH_MAX_ANGLE = 60
MOUTH_MAX_SWING = (MOUTH_MAX_ANGLE - MOUTH_MIN_ANGLE) // 2

# Neutral pose used when fitting servo horns during assembly.
NEUTRAL_POSE = [90, 90, 90, 90, NECK_CENTER, MOUTH_CLOSED]

# Hard output limits per joint, applied after trim (cannot be bypassed).
JOINT_RANGE = [(0, 180), (0, 180), (0, 180), (0, 180),
               (NECK_LEFT_ANGLE, NECK_RIGHT_ANGLE), (MOUTH_MIN_ANGLE, MOUTH_MAX_ANGLE)]

# Factory gait defaults (official firmware v1.4.0, 2026-11-29).
WALK_HIP_OFFSET = 0
WALK_HIP_AMP = 30
WALK_FOOT_AMP = 29
WALK_PHASE_DEG = 108
WALK_SPEED = 700
WALK_HEAD_SWING = 3

# Speed limiter used by the official firmware (deg / s).
SERVO_LIMIT_DEFAULT = 700

CONFIG_PATH = Path(os.environ.get(
    "FLASHDUCK_CONFIG", Path.home() / ".config" / "flashduck-pi" / "config.json"))


@dataclass
class Gait:
    hip_offset: int = WALK_HIP_OFFSET
    hip_amp: int = WALK_HIP_AMP
    foot_amp: int = WALK_FOOT_AMP
    phase_deg: int = WALK_PHASE_DEG
    speed: int = WALK_SPEED
    head_swing: int = WALK_HEAD_SWING


@dataclass
class Settings:
    # PCA9685 channel for each joint (left_leg, right_leg, left_foot, right_foot, neck, mouth).
    # Channels 4-9 sit in the middle of the header, where the plugs clear the head shell.
    channels: list[int] = field(default_factory=lambda: [4, 5, 6, 7, 8, 9])
    trims: list[int] = field(default_factory=lambda: [0] * SERVO_COUNT)
    i2c_bus: int = 1
    i2c_address: int = 0x40
    pwm_frequency: float = 50.0
    # Pulse width at 0 and 180 deg (us). Matches the official firmware (0.5-2.5 ms).
    pulse_min_us: int = 500
    pulse_max_us: int = 2500
    speed_limit: int = SERVO_LIMIT_DEFAULT
    idle_gestures: bool = True
    gait: Gait = field(default_factory=Gait)

    @classmethod
    def load(cls, path: Path = CONFIG_PATH) -> "Settings":
        for candidate in (path, path.with_name(path.name + ".bak")):
            if not candidate.exists():
                continue
            try:
                data = json.loads(candidate.read_text(encoding="utf-8"))
            except (ValueError, OSError):
                # Empty or half-written after a power cut: try the backup, then defaults.
                continue
            gait = Gait(**{k: v for k, v in data.pop("gait", {}).items() if k in Gait.__annotations__})
            known = {k: v for k, v in data.items() if k in cls.__annotations__}
            return cls(gait=gait, **known)
        return cls()

    def save(self, path: Path = CONFIG_PATH) -> None:
        """Write atomically so a power cut leaves either the old or the new settings."""
        path.parent.mkdir(parents=True, exist_ok=True)
        data = json.dumps(asdict(self), indent=2, ensure_ascii=False).encode("utf-8")
        tmp = path.with_name(path.name + ".tmp")
        with open(tmp, "wb") as f:
            f.write(data)
            f.flush()
            os.fsync(f.fileno())
        if path.exists():
            os.replace(path, path.with_name(path.name + ".bak"))
        os.replace(tmp, path)
        dfd = os.open(path.parent, os.O_RDONLY)
        try:
            os.fsync(dfd)
        finally:
            os.close(dfd)


def clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))
