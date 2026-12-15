"""Flashduck motions for Raspberry Pi.

Python port of firmware/voice/main/boards/flashduck/flashduck_movements.cc
(Otto DIY gaits adapted for Flashduck by ShanmaoTech). Angles, phases and
limits are kept identical so the official gait tuning carries over.

The Pi Zero build uses the round mono-eye head, which has no lower jaw, so
there is no mouth servo: the firmware's mouth gestures are expressed with the
neck instead (small head wiggles within the 45-180 deg neck range).
"""

from __future__ import annotations

import math
import threading
import time

from .config import (BACKWARD, BOTH, FORWARD, LEFT, LEFT_FOOT, LEFT_LEG, RIGHT, NECK,
                     NECK_CENTER, NECK_LEFT_ANGLE, NECK_RIGHT_ANGLE, RIGHT_FOOT, RIGHT_LEG,
                     SERVO_COUNT, JOINT_RANGE, Gait, Settings, clamp)
from .driver import ServoDriver
from .oscillator import Oscillator, millis


def d2r(deg: float) -> float:
    return deg * math.pi / 180.0


def sleep_ms(ms: float) -> None:
    if ms > 0:
        time.sleep(ms / 1000.0)


class Flashduck:
    def __init__(self, driver: ServoDriver, settings: Settings):
        self.driver = driver
        self.settings = settings
        self.servo = [Oscillator(driver, settings.channels[i], settings.trims[i], *JOINT_RANGE[i])
                      for i in range(SERVO_COUNT)]
        self.stop_event = threading.Event()
        self.resting = False
        self.enable_servo_limit(settings.speed_limit)

    # ------------------------------------------------------------------ setup
    def set_trims(self, trims: list[int]) -> None:
        for osc, t in zip(self.servo, trims):
            osc.trim = int(t)

    def enable_servo_limit(self, deg_per_sec: int) -> None:
        for osc in self.servo:
            osc.diff_limit = deg_per_sec

    def disable_servo_limit(self) -> None:
        for osc in self.servo:
            osc.diff_limit = 0

    def release(self) -> None:
        self.driver.release_all()
        self.resting = False

    def request_stop(self) -> None:
        self.stop_event.set()

    def clear_stop(self) -> None:
        self.stop_event.clear()

    @property
    def positions(self) -> list[int]:
        return [osc.pos for osc in self.servo]

    # ------------------------------------------------------- basic primitives
    def move_servos(self, time_ms: int, target: list[int]) -> None:
        """Move all joints to target with cosine easing (as the firmware does)."""
        self.resting = False
        start = self.positions
        if time_ms > 10:
            t0 = millis()
            end = t0 + time_ms
            while millis() < end:
                if self.stop_event.is_set():
                    return
                e = clamp((millis() - t0) / time_ms, 0.0, 1.0)
                eased = (1.0 - math.cos(math.pi * e)) / 2.0
                for i, osc in enumerate(self.servo):
                    osc.write(start[i] + int((target[i] - start[i]) * eased))
                sleep_ms(10)
        else:
            for i, osc in enumerate(self.servo):
                osc.write(target[i])
            sleep_ms(time_ms)
        for _ in range(10):  # final adjustment through the speed limiter
            if all(osc.pos == target[i] for i, osc in enumerate(self.servo)):
                break
            for i, osc in enumerate(self.servo):
                osc.write(target[i])
            sleep_ms(10)

    def move_single(self, position: int, index: int) -> None:
        if not 0 <= position <= 180:
            position = 90
        self.resting = False
        self.servo[index].write(position)

    def oscillate(self, amplitude, offset, period, phase_diff, cycle: float = 1.0) -> None:
        for i, osc in enumerate(self.servo):
            osc.offset = offset[i]
            osc.amplitude = amplitude[i]
            osc.set_period(period)
            osc.phase0 = phase_diff[i]
        end = millis() + period * cycle
        while millis() < end:
            if self.stop_event.is_set():
                return
            for osc in self.servo:
                osc.refresh()
            sleep_ms(5)
        sleep_ms(10)

    def execute(self, amplitude, offset, period, phase_diff, steps: float = 1.0) -> None:
        self.resting = False
        cycles = int(steps)
        for _ in range(cycles):
            self.oscillate(amplitude, offset, period, phase_diff)
            if self.stop_event.is_set():
                return
        self.oscillate(amplitude, offset, period, phase_diff, steps - cycles)
        sleep_ms(10)

    def execute2(self, amplitude, center_angle, period, phase_diff, steps: float = 1.0) -> None:
        self.execute(amplitude, [c - 90 for c in center_angle], period, phase_diff, steps)

    def home(self, head_reset: bool = True) -> None:
        if not self.resting:
            homes = [90] * SERVO_COUNT
            homes[NECK] = NECK_CENTER if head_reset else self.servo[NECK].pos
            self.move_servos(1200, homes)
            self.resting = True
        sleep_ms(200)

    @staticmethod
    def _rest() -> list[int]:
        return [90, 90, 90, 90, NECK_CENTER]

    # ----------------------------------------------------------------- gaits
    def jump(self, steps: float = 1, period: int = 2000) -> None:
        self.move_servos(period, [90, 90, 150, 30, NECK_CENTER])
        self.move_servos(period, self._rest())

    def walk(self, steps: float = 4, period: int = 1000, direction: int = FORWARD,
             head_swing: int = 0, gait: Gait | None = None) -> None:
        g = gait or self.settings.gait
        hip_offset = int(clamp(g.hip_offset, 0, 25))
        hip_amp = int(clamp(g.hip_amp, 15, 50))
        foot_amp = int(clamp(g.foot_amp, 15, 50))
        phase = clamp(g.phase_deg, 60, 120)
        a = [hip_amp, hip_amp, foot_amp, foot_amp, 0]
        o = [hip_offset, -hip_offset, 5, -5, NECK_CENTER - 90]
        ph = [0, 0, d2r(direction * -phase), d2r(direction * -phase), 0]
        if head_swing > 0:
            a[NECK] = min(head_swing, 45)
            ph[NECK] = ph[RIGHT_LEG]
        self.execute(a, o, period, ph, steps)

    def turn(self, steps: float = 4, period: int = 2000, direction: int = LEFT,
             head_swing: int = 0, gait: Gait | None = None) -> None:
        g = gait or self.settings.gait
        hip_offset = int(clamp(g.hip_offset, 0, 25))
        hip_amp = int(clamp(g.hip_amp, 15, 50))
        foot_amp = int(clamp(g.foot_amp, 15, 50))
        phase = clamp(g.phase_deg, 60, 120)
        a = [hip_amp, hip_amp, foot_amp, foot_amp, 0]
        o = [hip_offset, -hip_offset, 5, -5, NECK_CENTER - 90]
        ph = [0, 0, d2r(-phase), d2r(-phase), 0]
        if direction == LEFT:
            a[LEFT_LEG], a[RIGHT_LEG] = hip_amp, 0
        else:
            a[LEFT_LEG], a[RIGHT_LEG] = 0, hip_amp
        if head_swing > 0:
            a[NECK] = min(head_swing, 45)
            ph[NECK] = ph[LEFT_LEG]
        self.execute(a, o, period, ph, steps)

    def bend(self, steps: int = 1, period: int = 1400, direction: int = LEFT) -> None:
        b1 = [90, 90, 62, 35, NECK_CENTER]
        b2 = [90, 90, 62, 105, NECK_CENTER]
        if direction == -1:
            b1[2], b1[3] = 180 - 35, 180 - 60
            b2[2], b2[3] = 180 - 105, 180 - 60
        for _ in range(steps):
            self.move_servos(400, b1)
            self.move_servos(400, b2)
            sleep_ms(period * 0.8)
            self.move_servos(500, self._rest())

    def shake_leg(self, steps: int = 1, period: int = 2000, direction: int = RIGHT) -> None:
        moves = 2
        s1 = [90, 90, 58, 35, NECK_CENTER]
        s2 = [90, 90, 58, 120, NECK_CENTER]
        s3 = [90, 90, 58, 60, NECK_CENTER]
        if direction == LEFT:
            s1[2], s1[3] = 180 - 35, 180 - 58
            s2[2], s2[3] = 180 - 120, 180 - 58
            s3[2], s3[3] = 180 - 60, 180 - 58
        t2 = 1000
        period = max(period - t2, 200 * moves)
        for _ in range(steps):
            self.move_servos(t2 // 2, s1)
            self.move_servos(t2 // 2, s2)
            for _ in range(moves):
                self.move_servos(period // (2 * moves), s3)
                self.move_servos(period // (2 * moves), s2)
            self.move_servos(500, self._rest())
        sleep_ms(period)

    def sit(self) -> None:
        self.move_servos(600, [120, 60, 0, 180, NECK_CENTER])

    def updown(self, steps: float = 1, period: int = 1000, height: int = 20) -> None:
        g = self.settings.gait
        a = [0, 0, height, height, 0]
        o = [g.hip_offset, -g.hip_offset, height, -height, NECK_CENTER - 90]
        self.execute(a, o, period, [0, 0, d2r(-90), d2r(90), 0], steps)

    def swing(self, steps: float = 1, period: int = 1000, height: int = 20) -> None:
        g = self.settings.gait
        a = [0, 0, height, height, 0]
        o = [g.hip_offset, -g.hip_offset, height // 2, -(height // 2),
             NECK_CENTER - 90]
        self.execute(a, o, period, [0] * SERVO_COUNT, steps)

    def tiptoe_swing(self, steps: float = 1, period: int = 900, height: int = 20) -> None:
        a = [0, 0, height, height, 0]
        o = [0, 0, height, -height, NECK_CENTER - 90]
        self.execute(a, o, period, [0] * SERVO_COUNT, steps)

    def jitter(self, steps: float = 1, period: int = 500, height: int = 20) -> None:
        height = min(25, height)
        a = [height, height, 0, 0, 0]
        o = [0, 0, 0, 0, NECK_CENTER - 90]
        self.execute(a, o, period, [d2r(-90), d2r(90), 0, 0, 0], steps)

    def moonwalker(self, steps: float = 1, period: int = 900, height: int = 20,
                   direction: int = LEFT) -> None:
        a = [0, 0, height, height, 0]
        o = [0, 0, height // 2 + 2, -height // 2 - 2, NECK_CENTER - 90]
        phi = -direction * 90
        self.execute(a, o, period, [0, 0, d2r(phi), d2r(-60 * direction + phi), 0], steps)

    def whirlwind_leg(self, steps: float = 1, period: int = 300, amplitude: int = 30) -> None:
        target = [90, 90, 180, 90, NECK_CENTER]
        self.move_servos(100, target)
        target[RIGHT_FOOT] = 160
        self.move_servos(500, target)
        sleep_ms(1000)
        c = [90, 90, 180, 160, NECK_CENTER]
        a = [amplitude, 0, 0, 0, min(amplitude, 45)]
        self.execute2(a, c, period, [d2r(20), 0, 0, 0, d2r(20)], steps)

    # ------------------------------------------------------------------ head
    def head_turn(self, direction: int = BOTH, period: int = 1000) -> None:
        t = self._rest()
        t[NECK] = {LEFT: NECK_LEFT_ANGLE, RIGHT: NECK_RIGHT_ANGLE}.get(direction, NECK_CENTER)
        self.move_servos(period, t)

    def head_shake(self, steps: float = 4, period: int = 600, amplitude: int = 40) -> None:
        a = [0, 0, 0, 0, min(amplitude, 90)]
        o = [0, 0, 0, 0, NECK_CENTER - 90]
        self.execute(a, o, period, [0] * SERVO_COUNT, steps)

    def look_around(self, period: int = 1200) -> None:
        for neck in (NECK_CENTER - 40, NECK_CENTER, NECK_CENTER + 40, NECK_CENTER):
            t = self._rest()
            t[NECK] = neck
            self.move_servos(period, t)

    def idle_look(self, neck_delta: int, nod_cycles: int, nod_amplitude: int,
                  move_ms: int, out_ms: int, back_ms: int) -> None:
        """Turn the head to NECK_CENTER + neck_delta, wiggle it a few times, return.

        Stands in for the firmware's mouth-flap gestures (quack, chatter, ...):
        the round head has no jaw, so each "flap" is a small neck swing.
        """
        target = self.positions
        base = int(clamp(NECK_CENTER + neck_delta, NECK_LEFT_ANGLE, NECK_RIGHT_ANGLE))
        target[NECK] = base
        self.move_servos(max(move_ms, 250), target)
        cycles = int(clamp(nod_cycles, 1, 5))
        amp = int(clamp(nod_amplitude, 3, 15))
        # Swing toward whichever side has room (the right end stop is only 45 deg away).
        peak = base + amp if base + amp <= NECK_RIGHT_ANGLE else base - amp
        for _ in range(cycles):
            if self.stop_event.is_set():
                return
            target[NECK] = peak
            self.move_servos(max(out_ms, 120), target)
            target[NECK] = base
            self.move_servos(max(back_ms, 120), target)
        target[NECK] = NECK_CENTER
        self.move_servos(max(move_ms, 300), target)

    # ------------------------------------------------------ head expressions
    def _head_osc(self, steps, period, amplitude, neck_offset=0, feet=(0, 0)) -> None:
        amplitude = int(clamp(amplitude, 0, 45))
        a = [0, 0, feet[0], feet[0], amplitude]
        o = [0, 0, feet[1], -feet[1], NECK_CENTER + neck_offset - 90]
        self.execute(a, o, period, [0] * SERVO_COUNT, steps)

    def talk(self, steps: float = 8, period: int = 350, amplitude: int = 15) -> None:
        self._head_osc(steps, period, amplitude)

    def laugh(self, steps: float = 6, period: int = 300, amplitude: int = 45) -> None:
        self._head_osc(steps, period, amplitude)

    def sing(self, steps: float = 10, period: int = 500, amplitude: int = 30) -> None:
        self._head_osc(steps, period, amplitude, feet=(20, 10))

    def think(self, steps: float = 4, period: int = 900, amplitude: int = 8) -> None:
        self._head_osc(steps, period, amplitude, neck_offset=-25)

    def happy(self, steps: float = 6, period: int = 450, amplitude: int = 25) -> None:
        self._head_osc(steps, period, amplitude)

    def sleepy(self, steps: float = 4, period: int = 1000, amplitude: int = 15) -> None:
        self._head_osc(steps, period, amplitude, neck_offset=-15)

    def yawn(self, period: int = 1500) -> None:
        side = self._rest(); side[NECK] = NECK_CENTER - 20
        deep = list(side); deep[NECK] = NECK_CENTER - 35
        self.move_servos(period, side)
        self.move_servos(period + period // 2, deep)
        self.move_servos(period, side)
        self.move_servos(period, self._rest())
