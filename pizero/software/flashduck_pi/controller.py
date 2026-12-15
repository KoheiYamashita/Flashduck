"""Action queue: runs one motion at a time in a worker thread.

Mirrors FlashduckController in the official firmware: named actions with the
same parameter clamps, continuous drive (joystick), idle gestures, and a stop
that interrupts the running motion.
"""

from __future__ import annotations

import queue
import random
import threading
import time
from dataclasses import dataclass

from .config import FORWARD, LEFT, RIGHT, JOINT_NAMES, Settings, clamp
from .movements import Flashduck

ACTIONS = [
    "walk", "turn", "jump", "swing", "updown", "sit", "home", "bend", "shake_leg",
    "moonwalk", "head_turn", "head_shake", "look_around",
    "talk", "laugh", "sing", "think", "happy", "sleepy", "yawn",
    "quack", "chatter", "curious", "preen", "happy_waddle", "stretch", "dance", "peck",
]

# Actions that keep their final pose instead of returning home.
_HOLD_HEAD = {"head_turn"}
_NO_HOME = {"sit", "home"}


@dataclass
class Request:
    name: str
    steps: int = 1
    speed: int = 1000
    direction: int = 1
    amount: int = 0


class Controller:
    def __init__(self, duck: Flashduck, settings: Settings, voice=None):
        self.duck = duck
        self.settings = settings
        self.voice = voice  # flashduck_pi.sound.Voice, or None for silence
        self.q: queue.Queue[Request] = queue.Queue(maxsize=10)
        self.busy = False
        self.current = ""
        self.drive_mode = 0          # 0 stop, 1 walk, 2 turn
        self.drive_direction = 1
        self.next_idle = time.monotonic() + 10
        self._alive = True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()
        self.queue("home")

    # ------------------------------------------------------------- public API
    def queue(self, name: str, steps: int = 1, speed: int = 1000, direction: int = 1,
              amount: int = 0) -> bool:
        if name == "stop":
            self.stop()
            return True
        if name not in ACTIONS:
            return False
        self.drive_mode = 0
        try:
            self.q.put_nowait(Request(name, int(steps), int(speed), int(direction), int(amount)))
        except queue.Full:
            return False
        return True

    def drive(self, mode: int, direction: int = 1) -> None:
        self.drive_mode = mode if mode in (0, 1, 2) else 0
        self.drive_direction = 1 if direction >= 0 else -1

    def stop(self) -> None:
        self.drive_mode = 0
        while not self.q.empty():
            try:
                self.q.get_nowait()
            except queue.Empty:
                break
        self.duck.request_stop()
        if self.voice:
            self.voice.stop()
        self.q.put(Request("home"))

    def jog(self, joint: int, angle: int) -> None:
        """Move one joint directly (calibration). Ignores the queue."""
        self.drive_mode = 0
        self.duck.move_single(int(angle), int(joint))

    def set_trim(self, joint: int, value: int) -> None:
        self.settings.trims[joint] = int(clamp(value, -30, 30))
        self.duck.set_trims(self.settings.trims)

    def status(self) -> dict:
        return {
            "busy": self.busy, "action": self.current, "drive_mode": self.drive_mode,
            "positions": dict(zip(JOINT_NAMES, self.duck.positions)),
            "trims": dict(zip(JOINT_NAMES, self.settings.trims)),
            "gait": vars(self.settings.gait),
        }

    def shutdown(self) -> None:
        self._alive = False
        self.duck.request_stop()

    # ----------------------------------------------------------------- worker
    def _run(self) -> None:
        while self._alive:
            try:
                req = self.q.get(timeout=0.2)
            except queue.Empty:
                if self.drive_mode:
                    self._drive_step()
                else:
                    self._maybe_idle()
                continue
            self.busy, self.current = True, req.name
            self.duck.clear_stop()
            if self.voice:
                self.voice.for_action(req.name)
            try:
                self._do(req)
                if req.name not in _NO_HOME and not self.duck.stop_event.is_set():
                    self.duck.home(head_reset=req.name not in _HOLD_HEAD)
            finally:
                self.busy, self.current = False, ""
                self.next_idle = time.monotonic() + 8 + random.random() * 8

    def _drive_step(self) -> None:
        g = self.settings.gait
        self.duck.clear_stop()
        self.busy, self.current = True, "drive"
        if self.drive_mode == 1:
            self.duck.walk(1, g.speed, self.drive_direction, g.head_swing)
        else:
            self.duck.turn(1, g.speed, LEFT if self.drive_direction > 0 else RIGHT, g.head_swing)
        if not self.drive_mode:
            self.duck.home()
        self.busy, self.current = False, ""

    def _maybe_idle(self) -> None:
        if not self.settings.idle_gestures or time.monotonic() < self.next_idle:
            return
        self.duck.clear_stop()
        kind = random.choice(["look", "quack", "still"])
        if kind == "look":
            self.duck.idle_look(random.choice([-15, -8, 8, 15]), 1, 5, 600, 220, 220)
        elif kind == "quack":
            if self.voice:
                self.voice.say("chatter" if random.random() < 0.5 else "quack")
            self.duck.idle_look(0, 2, 7, 300, 240, 240)
        self.next_idle = time.monotonic() + 8 + random.random() * 8

    def _do(self, r: Request) -> None:
        d, g = self.duck, self.settings.gait
        dir1 = 1 if r.direction >= 0 else -1
        n = r.name
        if n == "walk":
            d.walk(clamp(r.steps, 1, 10), g.speed, dir1, g.head_swing)
        elif n == "turn":
            d.turn(clamp(r.steps, 1, 5), g.speed, LEFT if dir1 > 0 else RIGHT, g.head_swing)
        elif n == "jump":
            d.jump(clamp(r.steps, 1, 3), int(clamp(r.speed, 500, 2000)))
        elif n == "swing":
            d.swing(clamp(r.steps, 1, 5), int(clamp(r.speed, 600, 2000)), int(clamp(r.amount or 20, 5, 40)))
        elif n == "updown":
            d.updown(clamp(r.steps, 1, 5), int(clamp(r.speed, 600, 2000)), int(clamp(r.amount or 20, 5, 40)))
        elif n == "sit":
            d.sit()
        elif n == "home":
            d.resting = False
            d.home()
        elif n == "bend":
            d.bend(int(clamp(r.steps, 1, 3)), int(clamp(r.speed, 800, 2000)), dir1)
        elif n == "shake_leg":
            d.shake_leg(int(clamp(r.steps, 1, 3)), int(clamp(r.speed, 1200, 3000)), dir1)
        elif n == "moonwalk":
            d.moonwalker(clamp(r.steps, 1, 5), int(clamp(r.speed, 600, 1500)), int(clamp(r.amount or 25, 10, 40)), dir1)
        elif n == "head_turn":
            d.head_turn(r.direction, int(clamp(r.speed, 300, 2000)))
        elif n == "head_shake":
            d.head_shake(clamp(r.steps, 1, 5), int(clamp(r.speed, 300, 1200)), int(clamp(r.amount or 40, 10, 45)))
        elif n == "look_around":
            d.look_around(int(clamp(r.speed, 600, 2000)))
        elif n in ("talk", "laugh", "sing", "think", "happy", "sleepy"):
            kw = {"steps": clamp(r.steps, 1, 12)}
            if r.amount:
                kw["amplitude"] = r.amount
            getattr(d, n)(**kw)
        elif n == "yawn":
            d.yawn(int(clamp(r.speed, 800, 2000)))
        # --- duck actions (firmware ACTION_QUACK ... ACTION_PECK) ---
        # The firmware flaps the beak here; the round head has no jaw, so
        # idle_look() wiggles the neck instead (cycles, amplitude in deg).
        elif n == "quack":
            p = int(clamp(r.speed, 250, 600))
            d.idle_look(0, int(clamp(r.steps, 1, 3)), int(clamp(r.amount or 8, 5, 12)), 300, p, p)
        elif n == "chatter":
            p = int(clamp(r.speed, 160, 320))
            d.idle_look(0, int(clamp(r.steps + 2, 3, 7)), int(clamp(r.amount or 4, 3, 6)), 200, p, p)
        elif n == "curious":
            p = int(clamp(r.speed, 350, 900))
            d.idle_look(-12 if dir1 > 0 else 12, 2, 8, p, p // 2, p // 2)
        elif n == "preen":
            p = int(clamp(r.speed, 450, 1000))
            d.idle_look(-15 if dir1 > 0 else 15, 3, 5, p, p // 2, p // 2)
        elif n == "happy_waddle":
            d.walk(2, g.speed, dir1, g.head_swing)
            d.idle_look(0, 2, 9, 300, 240, 240)
        elif n == "stretch":
            p = int(clamp(r.speed, 650, 1200))
            d.updown(1, p, 15)
            d.yawn(p)
        elif n == "dance":
            p = int(clamp(r.speed, 500, 1000))
            d.walk(2, p, FORWARD, 25)
            d.idle_look(-14, 2, 8, p // 2, p // 3, p // 3)
            d.walk(2, p, -1, 25)
            d.idle_look(14, 2, 8, p // 2, p // 3, p // 3)
            d.idle_look(0, 3, 10, p // 2, p // 3, p // 3)
        elif n == "peck":
            p = int(clamp(r.speed, 450, 900))
            d.updown(1, p, 18)
            d.idle_look(0, 1, 12, 250, 200, 200)

