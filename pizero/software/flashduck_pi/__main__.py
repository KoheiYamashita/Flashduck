"""Command line entry point.

  python -m flashduck_pi serve            # web console on :8080
  python -m flashduck_pi neutral          # hold the horn-fitting pose
  python -m flashduck_pi action walk 4    # run one action, then exit
  python -m flashduck_pi test             # move each joint a little, one by one
  add --sim to run without hardware
"""

from __future__ import annotations

import argparse
import signal
import sys
import time

from .config import JOINT_NAMES, NEUTRAL_POSE, SERVO_COUNT, JOINT_RANGE, Settings
from .controller import ACTIONS, Controller
from .driver import make_driver
from .movements import Flashduck


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="flashduck_pi")
    ap.add_argument("--sim", action="store_true", help="no hardware; print nothing, move nothing")
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("serve")
    s.add_argument("--port", type=int, default=8080)
    sub.add_parser("neutral")
    sub.add_parser("test")
    a = sub.add_parser("action")
    a.add_argument("name", choices=ACTIONS)
    a.add_argument("steps", nargs="?", type=int, default=2)
    a.add_argument("--direction", type=int, default=1)
    sub.add_parser("release")
    args = ap.parse_args(argv)

    settings = Settings.load()
    driver = make_driver(settings, simulate=args.sim)
    duck = Flashduck(driver, settings)

    def bye(*_):
        duck.request_stop()
        driver.close()
        sys.exit(0)

    signal.signal(signal.SIGTERM, bye)

    try:
        if args.cmd == "serve":
            from .sound import Voice
            from .web import serve
            ctrl = Controller(duck, settings, Voice(settings, dry=args.sim))
            print(f"Flashduck web console: http://<this-pi>:{args.port}")
            serve(ctrl, port=args.port, simulate=args.sim)
        elif args.cmd == "neutral":
            duck.disable_servo_limit()
            duck.move_servos(0, list(NEUTRAL_POSE))
            print("中立位置で保持中（脚・足90° / 首135°）。Ctrl+Cで終了")
            while True:
                time.sleep(1)
        elif args.cmd == "test":
            duck.move_servos(800, list(NEUTRAL_POSE))
            for i in range(SERVO_COUNT):
                lo, hi = JOINT_RANGE[i]
                base = NEUTRAL_POSE[i]
                delta = 8 if base + 8 <= hi else -8
                print(f"{JOINT_NAMES[i]}: {base} -> {base + delta} -> {base}")
                t = list(duck.positions)
                t[i] = base + delta
                duck.move_servos(500, t)
                t[i] = base
                duck.move_servos(500, t)
                time.sleep(0.3)
        elif args.cmd == "action":
            from .sound import Voice
            ctrl = Controller(duck, settings, Voice(settings, dry=args.sim))
            time.sleep(0.2)
            ctrl.queue(args.name, args.steps, 1000, args.direction)
            time.sleep(0.5)
            while ctrl.busy or not ctrl.q.empty():
                time.sleep(0.1)
            ctrl.shutdown()
        elif args.cmd == "release":
            driver.release_all()
    except KeyboardInterrupt:
        pass
    finally:
        driver.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
