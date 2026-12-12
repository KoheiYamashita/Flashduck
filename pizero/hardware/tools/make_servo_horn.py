#!/usr/bin/env python3
"""Generate a printable servo horn that fits Flashduck's horn slots.

Generic MG90S horns have a hub that is too short to pass through the 3.5 mm
wall above the horn slot (leg tops and the neck seat on the body), so the
servo spline never reaches it. This horn has a taller hub and the slot's
exact cross shape.

Shaft hole: plain taper, 5.0 mm at the hub tip (servo side) narrowing to
4.65 mm, so the metal spline cuts its own teeth when the centre screw is
tightened. Prints with a 0.4 mm nozzle; PETG recommended.

Usage:
    pip install trimesh shapely manifold3d
    python3 make_servo_horn.py              # writes the single horn and a 6-piece plate
    python3 make_servo_horn.py --top 5.1    # looser fit
"""
import argparse

import numpy as np
import trimesh
from shapely.geometry import Point, Polygon
from shapely.ops import unary_union

ARM_T = 1.4      # arm thickness (slot depth is 1.5)
HUB_D = 7.2      # hub diameter (hole in the wall is 7.5)
HUB_H = 3.2      # hub height above the arm (wall is 3.5)
SCREW_D = 2.3    # clearance for the M2 centre screw


def outline() -> Polygon:
    """Cross shape matching the slot: long arms 14.9 mm, short arms 7.9 mm from centre."""
    long_arm = Polygon([(-13, -1.9), (-3, -2.6), (3, -2.6), (13, -1.9),
                        (13, 1.9), (3, 2.6), (-3, 2.6), (-13, 1.9)])
    parts = [long_arm, Point(0, 0).buffer(3.4, 48),
             Point(13, 0).buffer(1.9, 32), Point(-13, 0).buffer(1.9, 32),
             Polygon([(-1.8, -6.1), (1.8, -6.1), (1.8, 6.1), (-1.8, 6.1)]),
             Point(0, 6.1).buffer(1.8, 32), Point(0, -6.1).buffer(1.8, 32)]
    return unary_union(parts)


def frustum(d_bottom: float, d_top: float, z0: float, z1: float, n: int = 96) -> trimesh.Trimesh:
    a = np.linspace(0, 2 * np.pi, n, endpoint=False)
    ring = lambda d, z: np.c_[d / 2 * np.cos(a), d / 2 * np.sin(a), np.full(n, z)]
    return trimesh.convex.convex_hull(np.vstack([ring(d_bottom, z0), ring(d_top, z1)]))


def horn(top: float = 5.0, bottom: float = 4.65) -> trimesh.Trimesh:
    arm = trimesh.creation.extrude_polygon(outline(), ARM_T)
    hub = trimesh.creation.cylinder(radius=HUB_D / 2, height=HUB_H + 0.2, sections=96)
    hub.apply_translation([0, 0, ARM_T - 0.1 + (HUB_H + 0.2) / 2])
    body = trimesh.boolean.union([arm, hub], engine="manifold")
    socket = frustum(bottom, top, ARM_T, ARM_T + HUB_H + 0.3)
    screw = trimesh.creation.cylinder(radius=SCREW_D / 2, height=10, sections=32)
    return trimesh.boolean.difference([body, socket, screw], engine="manifold")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--top", type=float, default=5.0, help="shaft hole diameter at the hub tip")
    ap.add_argument("--bottom", type=float, default=4.65, help="shaft hole diameter at the arm")
    ap.add_argument("--count", type=int, default=6, help="pieces on the plate")
    ap.add_argument("--prefix", default="Flashduck_servo_horn_taper")
    args = ap.parse_args()

    h = horn(args.top, args.bottom)
    h.export(f"{args.prefix}.stl")
    plate = []
    for i in range(args.count):
        c = h.copy()
        c.apply_translation([(i % 2) * 34, (i // 2) * 20, 0])
        plate.append(c)
    trimesh.util.concatenate(plate).export(f"{args.prefix}_x{args.count}.stl")
    print(f"wrote {args.prefix}.stl and {args.prefix}_x{args.count}.stl")


if __name__ == "__main__":
    main()
