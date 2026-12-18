#!/usr/bin/env python3
"""Parametric 3D CAD & 3MF generator for the Flashduck Round Mono-Eye Head (Pi Zero 2W).

Replaces the original duck head, beak, lower jaw (mouth), and eye ring with a
wide-bottom spherical mono-eye head while keeping Flashduck's torso, legs, feet,
and a -13 mm shortened neck (matching Flashduck's original ~178-182 mm height).

Key mechanical & maintenance features:
  * ZERO snap-fit clips, ZERO glue: the upper dome is a CLAMSHELL split at x = 0. The front
    half (with eye ring + bezel) slides on horizontally from the front, the rear half from
    behind; each half is held by its own 2 bottom M2 screws threading up through the base into
    captive metal M2 hex nuts (pressed into pockets under the dome bosses). The dome cannot be
    lowered on from above: the deck, Pi Zero and speaker overhang the nut bosses
    (`verify_assembly` checks both slide paths with the real solids).
  * 100% WIRE-FREE outer dome: both Pi Zero Camera and INMP441 Mic mount to an
    internal bracket (`round_head_cam_mic_frame`) bolted to the deck, so either
    dome half (front half + visor + black bezel) slides off with zero cables!
  * Zero-vignette mono-eye optics: 140+ deg unobstructed FoV through a compact
    matte-black conical bezel (clear even for 120-130 deg wide-angle Pi cameras).
  * Print-friendly 100% SINGLE-COLOR plates (zero AMS purges, razor-sharp edges,
    Front/Rear split dome with Male/Female lap joint & separate flat-back red eye ring):
      - Plate 1 (Black):    Unified neck+collar (1-piece -13 mm neck fused with collar),
                            Legs x2, eye bezel, cam/mic frame, Pi spacers
      - Plate 2 (Yellow):   Feet x2 (old eye ring removed)
      - Plate 3 (Sky Blue): Torso + covers, dome_front, dome_rear, base (bolts to neck+collar via 4x M2!)
      - Plate 4 (Red):      Electronics deck, concentric eye ring (both 100% flat!)
  * Fits all Pi Zero 2W mod BOM parts WITHOUT desoldering PCA9685 headers.

Usage:
  python3 make_round_head.py --check
  python3 make_round_head.py --stl-dir out_stl
  python3 make_round_head.py flashduckv2.0装配优化版.3mf flashduck_round_pizero.3mf
  # M5Stack AtomS3R-CAM (USB camera) instead of the Pi camera: new deck + camera/mic frame only
  python3 make_round_head.py --camera atoms3r-cam --check
  python3 make_round_head.py --camera atoms3r-cam --stl-dir ../stl/round_head_atomcam

Dependencies:
  pip install trimesh manifold3d numpy
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import io
import json
import math
from pathlib import Path
import re
import sys
import zipfile

import numpy as np

try:
    import manifold3d as mf
    import trimesh
except ImportError:
    mf = None
    trimesh = None


# Original Flashduck 3MF constants (measured from flashduckv2.0装配优化版.3mf)
PLATE_OBJ, PLATE_MESH = 26, 25
NECK_OBJ, NECK_MESH = 10, 9
OLD_HEAD_OIDS = {2, 4, 6, 20, 26, 28}  # duck front/rear/face, yellow eye ring, beak plate, lower jaw
PLATE_NAME = "最新全套鸭子1129.stl_15"
PLATE_TO_HEAD = np.array([-259.0, 0.0, 106.5])
ORIG_NECK_CENTER_XY = np.array([-6.7, 0.0])

# Filament color presets (slot 1..5 in Bambu Studio project_settings.config)
# Slots: 1=white, 2=black(neck/legs/collar/eye/frame), 3=accent(visor/deck), 4=body/dome/base, 5=feet
COLORS = {
    "sky-red":     ["#FFFFFF", "#1C1D21", "#D8342A", "#4FC3F7", "#F4EE2A"],
    "blue-red":    ["#FFFFFF", "#1C1D21", "#D8342A", "#0A3FA8", "#F4EE2A"],
    "yellow-red":  ["#FFFFFF", "#3C3E44", "#C82028", "#F5CC28", "#C82028"],
    "grey-orange": ["#FFFFFF", "#3C3E44", "#F4751A", "#9EA3AB", "#F4751A"],
    "green-tan":   ["#FFFFFF", "#2A2C2E", "#B69B78", "#4A6238", "#B69B78"],
}


@dataclass
class RoundHeadSpec:
    """All key mechanical dimensions (mm) in local head coordinates.

    Origin (0, 0, 0): center of original head-plate mating plane over the neck
    (Z=106.5 on stock neck, or Z=93.5 with -13 mm shortened neck).
      +X = forward (mono-eye camera direction)
      +Y = left
      +Z = up
    """
    diameter: float = 104.0             # matches original Flashduck head width (104.9 mm)
    wall: float = 2.8
    dome_cut_z: float = 6.0             # flat bottom of sky-blue base sits at z = +6.0
    dome_cut_r: float = 42.0            # wide flat bottom of dome (Ø84 mm = ~81% of D)
    collar_radius: float = 28.8         # separate black collar ring (Ø57.6 out / Ø52.8 in, clears real neck!)
    base_split_z: float = 11.5          # horizontal seam between base cup and upper dome (below red eye ring!)
    deck_z0: float = 26.5               # deck bottom (+1.0 mm higher than proven make_pizero_3mf.py)
    deck_z1: float = 29.0               # deck top (2.5 mm thick)

    # Mono-eye & wire-free zero-vignette camera optics (compact bezel -> 140+ deg unobstructed FoV!)
    eye_outer_r: float = 19.6           # Ø39.2 mm black mono-eye bezel sleeve
    eye_ring_outer_r: float = 24.6      # Ø49.2 mm separate clean concentric red accent ring (Option B)
    eye_ring_back_x: float = 45.4       # flat back plane of eye ring & recessed pocket floor on dome_front
    eye_protrusion: float = 1.6         # compact bezel nose extends to x = R + 1.6 = 53.6 mm
    cam_pcb_x_front: float = 42.4       # P5V04A/v2 camera PCB front face (25x23.86mm, lens 9.46mm from top / 14.4mm from bottom)
    bezel_rear_x: float = 46.6          # sits 0.2mm ahead of 8.5x8.5x4.0mm black square base; 2.4mm sleeve in eye ring
    bezel_bore_r: float = 4.1           # Ø8.2 mm (<8.5mm black base, >Ø7.5mm round lens) -> 0.0% green PCB visible from 0-45 deg!
    bezel_front_open_r: float = 17.0    # Ø34.0 mm conical front dish -> 135+ deg unobstructed FoV!
    cam_pcb_w: float = 25.4             # 25 mm PCB + 0.4 mm tolerance
    cam_pcb_h: float = 24.4             # 24 mm PCB + 0.4 mm tolerance
    cam_lens_z_offset: float = 2.5      # Pi Camera optical center is 2.5 mm below PCB geometric center

    # Real Flashduck neck socket measured from flashduckv2.0装配优化版.3mf (41.3 x 30.7 mm + 0.5 mm fit)
    neck_sock_x: float = 41.8
    neck_sock_y: float = 31.2
    neck_sock_h: float = 18.0

    # Visor thickness proud of sphere
    visor_thick: float = 2.0

    # Camera option: "picam" (P5V04A/v2 PCB) or "atoms3r-cam" (M5Stack AtomS3R-CAM over USB).
    # It only changes the deck and the internal camera/mic frame.
    camera: str = "picam"

    # AtomS3R-CAM, from the official M5Stack dimension drawing (24 x 24 x 13.5 mm, lens centred).
    # USB-C side faces DOWN, so the reset button is on -Y.
    atom_front_x: float = 44.7          # front face; leaves 1.9 mm to the bezel for the snap hooks
    atom_w: float = 24.0
    atom_depth: float = 13.5
    atom_corner_r: float = 3.0
    atom_usb_from_front: float = 5.65   # USB-C port centre behind the front face
    atom_fit: float = 0.2               # clearance per side in the holder pocket
    atom_fov_deg: float = 57.6          # published FoV (axis not stated)

    @property
    def R(self) -> float:
        return self.diameter * 0.5

    @property
    def r_in(self) -> float:
        return self.R - self.wall

    @property
    def zc(self) -> float:
        return self.dome_cut_z + math.sqrt(max(self.R ** 2 - self.dome_cut_r ** 2, 1.0))

    @property
    def dome_height(self) -> float:
        return self.total_height - self.dome_cut_z

    @property
    def total_height(self) -> float:
        return self.zc + self.R

    @property
    def is_atom(self) -> bool:
        return self.camera == "atoms3r-cam"

    @property
    def atom_back_x(self) -> float:
        return self.atom_front_x - self.atom_depth

    @property
    def atom_notch(self) -> tuple[float, float, float, float]:
        """Deck front notch (x0, x1, y0, y1) for the Atom, its holder and the USB-C plug."""
        return (28.4, 44.0, -13.4, 13.4)

    @property
    def pillars(self) -> list[tuple[float, float]]:
        """4 deck support pillars on wide Ø84 mm flat base, clear of all holes & CSI lane."""
        return [(28.0, 21.0), (28.0, -24.0), (-23.0, 25.0), (-23.0, -25.0)]

    @property
    def pi_holes(self) -> list[tuple[float, float]]:
        """Pi Zero 2W mounting holes (58 x 23 mm), long axis along Y.

        GPIO 40-pin row (50.8 mm) sits on +X edge (x=+17.0), centred at y=+1.0.
        With a standard 2x20 pin header fitted, the Pi hangs COMPONENT SIDE UP (flipped about
        the X axis) so the header passes UP through the deck `gpio_slot` and Dupont housings
        plug in from above; in that orientation microSD is on +Y and CSI on -Y.
        Boards with wires soldered directly to the pads work in either orientation.
        """
        cx, cy = 5.5, 1.0
        return [(cx + dx, cy + dy) for dx in (-11.5, 11.5) for dy in (-29.0, 29.0)]

    @property
    def gpio_slot(self) -> tuple[float, float, float, float]:
        """Deck GPIO header slot (x0, x1, y0, y1), corner radius `gpio_slot_r`.

        Lets the 5.08 x 50.8 mm 2x20 header body (centre x=17.0, y=+1.0) and the Dupont
        housings seated on it pass up through the deck (>=0.3 mm per side, >=0.5 mm per end).
        Ends sit 3.0 mm from the +X Pi mounting holes (1.8 mm wall around the M2 clearance hole).
        """
        return (13.8, 19.9, -25.0, 27.0)

    @property
    def gpio_slot_r(self) -> float:
        return 0.8

    @property
    def pca_holes(self) -> list[tuple[float, float]]:
        """PCA9685 mounting holes (56 x 19 mm), long axis along Y (>=7.0 mm clear of Pi holes)."""
        cx = -3.5
        return [(cx + dx, dy) for dx in (-9.5, 9.5) for dy in (-28.0, 28.0)]

    @property
    def cam_frame_holes(self) -> list[tuple[float, float]]:
        """2 M2 bolts on left-front (+Y) of deck anchoring the internal U-shaped camera+mic frame.

        Positioned strictly outside the front camera/CSI drop-through notch (x>=37.5, |y|<=13.5)
        and >= 8 mm clear of the left-front deck pillar (28, 21) & GPIO slot.

        AtomS3R-CAM: the deeper deck notch swallows (28.5, 13.0), so the second bolt is mirrored
        to the -Y side instead (one bolt on each side of the notch).
        """
        if self.is_atom:
            return [(35.5, 17.5), (35.5, -17.5)]
        return [(35.5, 17.5), (28.5, 13.0)]

    @property
    def shell_screws(self) -> list[tuple[float, float]]:
        """4 perimeter M2 bolts into captive dome hex-nut pockets.

        Front pair at +/-64 deg (x=+16.1, y=+/-33.1) sits cleanly on the solid front cheek
        wall well outside the Ø39.6 mm mono-eye cutout; rear pair at +/-152 deg sits on rear dome.
        """
        r_split = math.sqrt(self.r_in ** 2 - (self.base_split_z - self.zc) ** 2)
        r = min(r_split - 4.8, self.dome_cut_r - 5.2)
        angles = [64, 152, 208, 296]
        return [(r * math.cos(math.radians(a)), r * math.sin(math.radians(a))) for a in angles]

    @property
    def wire_pass(self) -> tuple[float, float, float, float]:
        """Lower-body servo cable hole (x0, x1, y0, y1) through collar + base floor.

        Sits right above the torso's top wire hole (x=17.3..25.4, y=+/-5.7 in head coords), in front
        of the MG90S body. 11 x 13 mm passes 3-pin Dupont plugs one at a time.
        """
        return (16.5, 27.5, -6.5, 6.5)

    @property
    def collar_screws(self) -> list[tuple[float, float]]:
        """4 asymmetric (poka-yoke) M2 bolts fastening `round_head_base` straight down onto `round_head_neck_collar`.

        Front pair at x=+19.0, rear pair at x=-17.0 makes backwards assembly impossible while
        staying >=9 mm clear of the central MG90S servo bay, deck pillars, and USB-C wall!
        """
        return [(19.0, 16.0), (19.0, -16.0), (-17.0, 16.5), (-17.0, -16.5)]


# ---------------------------------------------------------------------------
# Manifold3D CSG helpers
# ---------------------------------------------------------------------------

def _require_cad() -> None:
    if mf is None or trimesh is None:
        sys.exit(
            "manifold3d と trimesh が必要だよ。以下でインストールしてね:\n"
            "  pip install trimesh manifold3d numpy"
        )


def man(m: trimesh.Trimesh) -> mf.Manifold:
    return mf.Manifold(
        mf.Mesh(
            vert_properties=np.asarray(m.vertices, np.float32),
            tri_verts=np.asarray(m.faces, np.uint32),
        )
    )


def tri(x: mf.Manifold) -> trimesh.Trimesh:
    m = x.to_mesh()
    return trimesh.Trimesh(m.vert_properties[:, :3], m.tri_verts)


def box(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float) -> mf.Manifold:
    return mf.Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def cyl_z(x: float, y: float, z0: float, z1: float, r0: float, r1: float | None = None, n: int = 48) -> mf.Manifold:
    if r1 is None:
        r1 = r0
    return mf.Manifold.cylinder(z1 - z0, r0, r1, n).translate([x, y, z0])


def cyl_x(y: float, z: float, x0: float, x1: float, r0: float, r1: float | None = None, n: int = 64) -> mf.Manifold:
    if r1 is None:
        r1 = r0
    return mf.Manifold.cylinder(x1 - x0, r0, r1, n).rotate([0, 90, 0]).translate([x0, y, z])


def sphere(cx: float, cy: float, cz: float, r: float, n: int = 72) -> mf.Manifold:
    return mf.Manifold.sphere(r, n).translate([cx, cy, cz])


def rrect(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float, r: float) -> mf.Manifold:
    return mf.Manifold.batch_hull(
        [cyl_z(x, y, z0, z1, r, n=32) for x in (x0 + r, x1 - r) for y in (y0 + r, y1 - r)]
    )


def union(parts: list[mf.Manifold]) -> mf.Manifold:
    return mf.Manifold.batch_boolean(parts, mf.OpType.Add)


# ---------------------------------------------------------------------------
# Part builders (all optimized for clean FDM printing)
# ---------------------------------------------------------------------------

def make_neck_collar(spec: RoundHeadSpec, short_neck_hl: mf.Manifold | None = None) -> mf.Manifold:
    """Unified 1-piece BLACK neck + collar (Plate 1, printed UPSIDE-DOWN flat-top-down!).

    Fuses Flashduck's -13 mm shortened neck (trimmed cleanly at z = +6.0 mm, preserving 100%
    of the OEM MG90S servo mount & screw holes below z = -5.5 mm) directly with the Ø57.6 mm
    neck collar (z = -5.0..+6.0 mm):
      * Wide-open top bay (X[-15.8,+22.5] x Y[-6.9,+6.9]) lets you drop the MG90S neck servo
        in from above and tighten BOTH servo screws (X=-8.65 & X=+19.55) with a screwdriver!
      * 4 asymmetric M2 pilot holes (8.5 mm deep) lock `round_head_base` straight down with
        4x M2x8 screws -> ZERO glue, ZERO wobble, ZERO spin, ZERO vertical pull-off!
      * Eliminates the old 12 mm neck stub inside the head (+12 mm extra wiring room under Pi Zero!).
    """
    collar_ring = cyl_z(0, 0, -5.0, spec.dome_cut_z, spec.collar_radius, spec.collar_radius, n=72)
    # Keep MG90S servo drop-in bay + both servo screw axes (X=-8.65 & X=+19.55) 100% open above z=-5.6
    servo_bay = rrect(-15.8, 22.5, -6.9, 6.9, -5.6, spec.dome_cut_z + 1.0, 2.0)
    collar_part = collar_ring - servo_bay
    # Leg/foot servo cable pass-through over the torso's top wire hole (x=17.3..25.4, y=+/-5.7),
    # open to the front of the collar so the 4 lower-body servo plugs feed straight up into the head.
    x0, x1, y0, y1 = spec.wire_pass
    collar_part = collar_part - rrect(x0, spec.collar_radius + 3.0, y0, y1, -5.6, spec.dome_cut_z + 1.0, 2.0)

    if short_neck_hl is not None:
        neck_trimmed = short_neck_hl ^ box(-35.0, 35.0, -35.0, 35.0, -25.0, spec.dome_cut_z)
        part = neck_trimmed + collar_part
        # Ensure clean pass-through above z=-5.6 (preserves OEM MG90S servo pocket below z=-5.6 untouched!)
        part = part - servo_bay
    else:
        # Standalone fallback when no source 3MF is given
        part = collar_part

    # 4 asymmetric poka-yoke M2 pilot holes (z = +6.0 down to -2.5 mm = 8.5 mm thread engagement)
    for x, y in spec.collar_screws:
        part = part - cyl_z(x, y, -2.5, spec.dome_cut_z + 1.0, 0.85, n=24)

    return part


def make_base(spec: RoundHeadSpec) -> mf.Manifold:
    """Wide flat-bottom single-color SKY-BLUE base cup (Ø84 mm, Plate 3, ZERO supports!).

    Because `base_split_z = 11.5 mm` sits strictly below the concentric red eye ring,
    this base cup is 100% single-color sky-blue. Its inner alignment lip registers the bottom
    rebate of both dome halves, which slide over it horizontally (front along -X, rear along +X).
    """
    R, r_in, zc = spec.R, spec.r_in, spec.zc

    outer = sphere(0, 0, zc, R) ^ box(-R - 2, R + 2, -R - 2, R + 2, spec.dome_cut_z, spec.base_split_z)
    bowl_cav = sphere(0, 0, zc, r_in) ^ box(-R, R, -R, R, spec.dome_cut_z + 3.0, spec.base_split_z + 2.0)
    base = outer - bowl_cav

    # Inner alignment lip (z = base_split_z .. base_split_z + 3.0) to register dome halves smoothly,
    # with 4 clearance notches around the dome screws (the dome's nut bosses now start above the lip,
    # z >= base_split_z + 3.4, so they pass over it while the halves slide on; notches kept unchanged).
    lip_r_out = math.sqrt(r_in ** 2 - (spec.base_split_z - zc) ** 2) + 1.1
    lip_r_in = lip_r_out - 1.4
    lip = cyl_z(0, 0, spec.base_split_z - 1.0, spec.base_split_z + 3.0, lip_r_out, n=72) - cyl_z(
        0, 0, spec.base_split_z - 2.0, spec.base_split_z + 4.0, lip_r_in, n=72
    )
    lip_notches = []
    for x, y in spec.shell_screws:
        ang_out = math.atan2(y, x)
        ox = 50.5 * math.cos(ang_out)
        oy = 50.5 * math.sin(ang_out)
        dir_x = -1.0 if x > -10.0 else 1.0
        lip_notches.append(
            mf.Manifold.hull(
                cyl_z(x, y, spec.base_split_z - 0.1, spec.base_split_z + 4.0, 4.8, n=28)
                + cyl_z(ox, oy, spec.base_split_z - 0.1, spec.base_split_z + 4.0, 4.8, n=20)
                + cyl_z(ox + dir_x * 8.0, oy, spec.base_split_z - 0.1, spec.base_split_z + 4.0, 2.4, n=16)
            )
        )
    lip = lip - union(lip_notches)
    base = base + (lip ^ sphere(0, 0, zc, R - 1.2))

    # 4 pillars supporting the electronics deck + 4 perimeter bosses for dome M2 bolts
    pillars = [cyl_z(x, y, spec.dome_cut_z + 2.0, spec.deck_z0, 3.2, n=32) for x, y in spec.pillars]
    bosses = [cyl_z(x, y, spec.dome_cut_z + 2.0, spec.base_split_z, 3.8, n=28) for x, y in spec.shell_screws]
    base = base + union(pillars + bosses)

    # USB-C rear-bottom breakout wall (17.6 x 21.5 mm Youmile board), completely outside collar
    usb_wall = box(-31.0, -29.2, -10.5, 10.5, spec.dome_cut_z + 2.0, spec.deck_z0 - 1.0)
    base = base + (usb_wall ^ sphere(0, 0, zc, R))

    # Central slot clearing the MG90S neck servo body (sticks up to z=+10 mm) + all 5 servo cables!
    base = base - rrect(-15.8, 18.8, -6.9, 6.9, spec.dome_cut_z - 1.0, spec.dome_cut_z + 4.5, 2.0)
    # Leg/foot servo cable pass-through (matches collar opening above the torso's top wire hole)
    x0, x1, y0, y1 = spec.wire_pass
    base = base - rrect(x0, x1, y0, y1, spec.dome_cut_z - 1.0, spec.dome_cut_z + 4.5, 2.0)

    # 4 asymmetric poka-yoke M2 clearance holes bolting `round_head_base` straight down onto `round_head_neck_collar`!
    for x, y in spec.collar_screws:
        base = base - cyl_z(x, y, spec.dome_cut_z - 1.0, spec.dome_cut_z + 4.5, 1.25, n=24)

    # USB-C plug hole exiting cleanly downward from flat rear underside
    base = base - rrect(-38.0, -31.0, -6.7, 6.7, spec.dome_cut_z - 2.0, spec.dome_cut_z + 4.5, 1.0)

    # M2 pilot holes in top of deck pillars + through-holes/counterbores in shell bosses
    for x, y in spec.pillars:
        base = base - cyl_z(x, y, spec.deck_z0 - 9.0, spec.deck_z0 + 1.0, 0.85, n=24)
    for x, y in spec.shell_screws:
        base = base - cyl_z(x, y, spec.dome_cut_z - 1.0, spec.base_split_z + 1.0, 1.25, n=24)
        base = base - cyl_z(x, y, spec.dome_cut_z - 1.0, spec.dome_cut_z + 3.0, 2.35, n=24)

    return base


def make_deck(spec: RoundHeadSpec) -> mf.Manifold:
    """Flat support-free electronics deck (Plate 4, Red).

    Carries:
      * Pi Zero 2W hanging underneath (4 mm spacers); with a 2x20 pin header fitted it hangs
        component side up and the header + Dupont housings pass up through the GPIO slot
      * PCA9685 on top (stock headers intact)
      * Vertical rear speaker on +2.5 mm plinth (clears USB-C resistors below)
      * Front-right MAX98357A amp pad
      * Front 2x M2 mounts for the internal wire-free `round_head_cam_mic_frame`
    """
    z0, z1 = spec.deck_z0, spec.deck_z1
    r_at_deck = math.sqrt(spec.r_in ** 2 - (z1 - spec.zc) ** 2) - 1.5

    plate = rrect(-34.0, 40.0, -37.0, 37.0, z0, z1, 6.0) ^ cyl_z(0, 0, z0 - 1, z1 + 1, r_at_deck, n=72)

    bosses = [
        cyl_z(x, y, z0, z1, 3.6, n=28)
        for x, y in spec.pillars + spec.pi_holes + spec.pca_holes + spec.cam_frame_holes
    ]
    pca_st = [cyl_z(x, y, z1 - 0.4, z1 + 3.0, 2.75, n=28) for x, y in spec.pca_holes]
    # Rear speaker cradle rails + 2.5 mm raised plinth
    spk_plinth_l = box(-33.5, -18.2, 12.0, 22.5, z1 - 0.3, z1 + 2.5)
    spk_plinth_r = box(-33.5, -18.2, -22.5, -12.0, z1 - 0.3, z1 + 2.5)
    spk_front_stop = box(-18.2, -16.8, -21.0, 21.0, z1 - 0.3, z1 + 8.5)
    spk_side_l = box(-32.5, -17.5, 22.8, 24.8, z1 - 0.3, z1 + 10.0)
    spk_side_r = box(-26.5, -17.5, -24.8, -22.8, z1 - 0.3, z1 + 10.0)
    # Front-right MAX98357A amp locating rim (x=20.0..37.2, y=-20.5..-1.5, clear of front CSI notch at x>=37.5!)
    # Back lip starts exactly at the GPIO slot's +X edge so nothing overhangs the slot.
    gx0, gx1, gy0, gy1 = spec.gpio_slot
    amp_rib_back = box(gx1, gx1 + 0.6, -20.5, -1.5, z1 - 0.3, z1 + 3.0)
    amp_rib_side = box(gx1, 35.5, -2.0, -0.5, z1 - 0.3, z1 + 3.0)

    # AtomS3R-CAM: the amp stands on the camera/mic frame instead, so the deck has no amp rim
    amp_ribs = [] if spec.is_atom else [amp_rib_back, amp_rib_side]

    deck = plate + union(
        bosses + pca_st + [spk_plinth_l, spk_plinth_r, spk_front_stop, spk_side_l, spk_side_r] + amp_ribs
    )
    deck = deck ^ cyl_z(0, 0, z0 - 1, z1 + 14.0, r_at_deck, n=72)

    # Wire routing cutouts (all verified >= 4.0 mm clear of every mounting boss, except the GPIO
    # slot ends which sit 3.0 mm from the +X Pi holes -- see verify_spec)
    # Pi Zero 2x20 GPIO header + Dupont housings pass up through this slot (header body 5.08 x 50.8 mm)
    deck = deck - rrect(gx0, gx1, gy0, gy1, z0 - 1, z1 + 1, spec.gpio_slot_r)
    deck = deck - rrect(-11.0, 1.5, -18.0, 18.0, z0 - 1, z1 + 1, 2.5)   # Center servo cable window
    if spec.is_atom:
        deck = deck - rrect(*spec.atom_notch, z0 - 1, z1 + 1, 0.6)     # Front notch for Atom + holder + USB-C plug
    else:
        deck = deck - rrect(37.2, 44.0, -13.6, 13.6, z0 - 1, z1 + 1, 0.8)   # Front upright Camera PCB + rear CSI ribbon drop-through!
    deck = deck - rrect(-44.0, -28.0, -10.5, 10.5, z0 - 1, z1 + 1, 2.0) # Rear USB-C wire/resistor notch

    # M2 pilot holes in PCA9685 standoffs & cam/mic frame mounting holes
    for x, y in spec.pca_holes:
        deck = deck - cyl_z(x, y, z0 - 1.0, z1 + 3.5, 0.85, n=24)
    for x, y in spec.cam_frame_holes:
        deck = deck - cyl_z(x, y, z0 - 1.0, z1 + 1.0, 1.2, n=24)

    # M2 clearance holes for Pi Zero hanging screws & base pillar bolts
    for x, y in spec.pi_holes + spec.pillars:
        deck = deck - cyl_z(x, y, z0 - 1.0, z1 + 1.0, 1.2, n=24)

    return deck


def make_cam_mic_frame(spec: RoundHeadSpec) -> mf.Manifold:
    """Internal wire-free Camera + INMP441 Mic carrier matched to REAL P5V04A/v2 25x23.86mm PCB!

    Exact upright Pi Camera v1.3/v2 geometry (SUNNY flex & rear 15-pin CSI connector at BOTTOM):
      * Lens center at (x=42.4, y=0, z=zc=36.66); PCB spans z=22.26..46.12 mm, y=-12.5..+12.5 mm.
      * 4x 3.5 mm tall M2 standoffs (x=37.7..41.2) at EXACT real hole pattern:
          upper pair: (y=+/-10.5, z=zc)        flanking the lens!
          lower pair: (y=+/-10.5, z=zc-12.5)   flanking the bottom SUNNY / CSI connector!
      * Open U-shaped backing frame (x=35.5..37.7) leaves 3.5 mm clear behind the entire PCB
        so the 22x6x3 mm rear CSI connector & downward ribbon cable drop cleanly through the
        front deck notch straight to the Pi Zero / CM5 underneath!
    """
    zc = spec.zc
    z1 = spec.deck_z1
    pcb_back_x = spec.cam_pcb_x_front - 1.2   # 41.2 mm
    frame_front_x = pcb_back_x - 3.2          # 38.0 mm (3.2 mm rear clearance for 2.6 mm CSI ZIF connector!)
    frame_back_x = frame_front_x - 2.2        # 35.8 mm

    # Left-side (+Y) bolted foot resting on top of deck (bolts at (35.5,17.5) & (28.5,13.0))
    foot_left = mf.Manifold.hull(
        cyl_z(35.5, 17.5, z1, z1 + 3.2, 4.0, n=28)
        + cyl_z(28.5, 13.0, z1, z1 + 3.2, 4.0, n=28)
        + box(frame_back_x, frame_front_x, 13.5, 17.5, z1, z1 + 3.2)
    )
    # 45 deg stiffening gusset between left foot and left vertical rail
    gusset_left = mf.Manifold.hull(
        box(frame_back_x, frame_front_x, 13.5, 16.5, z1, z1 + 10.5)
        + box(29.0, frame_front_x, 13.5, 16.5, z1, z1 + 3.2)
    )
    # Right-side (-Y) resting pad sitting on deck edge (outside Amp & camera notch) for symmetric stiffness
    foot_right = box(frame_back_x, frame_front_x + 1.8, -16.5, -13.5, z1, z1 + 3.2)

    # Upper vertical camera rails strictly ABOVE deck (z >= z1 = 29.0) + lower drop-down ears strictly INSIDE
    # deck's front notch (x >= 37.8, y = +/-9.0..+/-13.2) -> ZERO deck interference & ZERO CSI interference!
    rail_l = box(frame_back_x, frame_front_x, 8.8, 13.5, z1, zc + 10.5)
    rail_r = box(frame_back_x, frame_front_x, -13.5, -8.8, z1, zc + 10.5)
    drop_l = box(frame_front_x - 0.2, frame_front_x + 2.0, 9.0, 13.2, zc - 15.0, z1 + 2.0)
    drop_r = box(frame_front_x - 0.2, frame_front_x + 2.0, -13.2, -9.0, zc - 15.0, z1 + 2.0)
    # Top crossbar above the camera lens (z = zc + 5.5 .. zc + 10.5), keeping center behind CSI 100% open!
    top_bar = box(frame_back_x, frame_front_x, -13.5, 13.5, zc + 5.5, zc + 10.5)

    # 4x M2 standoffs matching EXACT P5V04A/v2 camera mounting holes (y=+/-10.5, z=zc & z=zc-12.5)
    cam_standoffs = [
        cyl_x(dy, zc + dz, frame_front_x - 0.2, pcb_back_x, 2.0 if dz < 0 else 2.4, n=24)
        for dy in (-10.5, 10.5)
        for dz in (0.0, -12.5)
    ]

    # Upper tilted arm holding INMP441 Mic (Ø20 mm)
    mic_z = zc + 22.0
    mic_x = 32.5
    mic_cup = (
        (cyl_x(0.0, 0.0, -3.5, 2.5, 11.8, n=48) - cyl_x(0.0, 0.0, -1.0, 3.5, 10.3, n=48))
        .rotate([0, -32, 0])
        .translate([mic_x, 0.0, mic_z])
    )
    mic_arm = mf.Manifold.hull(
        box(frame_back_x, frame_front_x, -7.5, 7.5, zc + 6.0, zc + 10.5)
        + box(mic_x - 3.5, mic_x + 1.0, -7.5, 7.5, mic_z - 7.5, mic_z - 2.0)
    )

    frame = union([foot_left, gusset_left, foot_right, rail_l, rail_r, drop_l, drop_r, top_bar, mic_arm, mic_cup] + cam_standoffs)
    frame = frame ^ sphere(0, 0, zc, spec.r_in - 1.2)

    # 4x M2 pilot holes at exact P5V04A/v2 camera hole pattern (21.0 x 12.5 mm: dz=0 & dz=-12.5!)
    for dy in (-10.5, 10.5):
        for dz in (0.0, -12.5):
            frame = frame - cyl_x(dy, zc + dz, frame_back_x - 1.0, pcb_back_x + 1.0, 0.85, n=20)
    # Center wire pass-through hole in back of mic cup (for direct-soldered INMP441 wires)
    frame = frame - cyl_x(0.0, 0.0, -6.0, 1.0, 5.5, n=24).rotate([0, -32, 0]).translate([mic_x, 0.0, mic_z])
    # 2x M2 pilot holes on left mounting foot matching deck `cam_frame_holes`
    for x, y in spec.cam_frame_holes:
        frame = frame - cyl_z(x, y, z1 - 1.0, z1 + 4.5, 0.85, n=24)

    return frame


def atom_body(spec: RoundHeadSpec, grow: float = 0.0) -> mf.Manifold:
    """AtomS3R-CAM body (rounded 24 x 24 x 13.5 mm box), `grow` mm larger on every side."""
    h, r = spec.atom_w / 2 + grow, spec.atom_corner_r + grow
    x0, x1 = spec.atom_back_x - grow, spec.atom_front_x + grow
    return mf.Manifold.batch_hull(
        [cyl_x(sy * (h - r), spec.zc + sz * (h - r), x0, x1, r, n=48) for sy in (-1, 1) for sz in (-1, 1)]
    )


def prism_z(pts: list[tuple[float, float]], z0: float, z1: float) -> mf.Manifold:
    """Extrude an XY polygon (counter-clockwise) from z0 to z1."""
    return mf.Manifold.extrude(mf.CrossSection([pts]), z1 - z0).translate([0.0, 0.0, z0])


def atom_snap_arm(spec: RoundHeadSpec, side: int) -> mf.Manifold:
    """One flexible side arm (side = +1 left / -1 right) whose hook holds the Atom's front edge.

    Stays below the reset button (-Y side, z 38.2..44.2). Bends in the XY plane, i.e. within the
    printed layers. Free length 13.7 mm, 1.6 mm thick, 0.9 mm hook overlap: about 1.15 % strain.
    """
    xb, xf = spec.atom_back_x, spec.atom_front_x + spec.atom_fit
    yi = spec.atom_w / 2 + spec.atom_fit
    yh = spec.atom_w / 2 - 0.9
    pts = [(xb - 0.5, yi), (xf, yi), (xf, yh), (xf + 0.5, yh), (xf + 1.3, yi),
           (xf + 1.3, yi + 0.8), (xf + 0.5, yi + 1.6), (xb - 0.5, yi + 1.6)]
    if side < 0:
        pts = [(x, -y) for x, y in reversed(pts)]
    return prism_z(pts, spec.deck_z1 + 0.5, 37.7)


ATOM_AMP_PLATE_Y = -16.5   # outer face of the amp plate (foam tape goes here)
ATOM_AMP_X0 = 21.4         # rear edge of the amp PCB
ATOM_AMP_Z0 = 32.6         # lower edge of the amp PCB (top of the right foot)


def make_atom_mic_frame(spec: RoundHeadSpec, arms: bool = True) -> mf.Manifold:
    """AtomS3R-CAM holder + INMP441 cup + amp plate, bolted to the deck from below (2x M2x6).

      * The Atom is pushed in from the front (-X), USB-C down. Back wall, top shelf and two lower
        corner cups (reaching through the deck notch) are rigid stops; two side arms snap over
        the front edge. An M2 screw into the Atom's back hole is possible but not required.
      * Everything around the USB-C port and Grove socket stays open.
      * The mic cup is the same as in `make_cam_mic_frame`. Its rim is opened by 8.4 mm at the
        bottom, where the Atom's top comes within 0.5 mm of the mic pocket.
      * The MAX98357A stands upright on the outer side of the right-hand plate (foam tape).

    Prints upright as exported (lower cups on the bed). The feet, amp plate and snap arms start
    about 7 mm above the bed and need supports there. `arms=False` omits the snap arms (fit checks).
    """
    zc, z1, fit = spec.zc, spec.deck_z1, spec.atom_fit
    half = spec.atom_w / 2
    xb = spec.atom_back_x - fit              # front face of the back wall
    xw = xb - 2.2                            # rear face of the back wall
    z_low = zc - half - fit - 2.4            # underside of the lower cups
    z_top = zc + half + fit + 1.8            # upper face of the top shelf
    wall_y = half + fit + 1.6                # outer face of the upper side walls

    # Back wall: narrow where it passes the deck notch, wider above the deck
    parts = [
        box(xw, xb, -13.0, 13.0, z_low, z1 + 4.0),
        box(xw, xb, -wall_y, wall_y, z1 + 0.5, z_top),
        box(xw, 40.0, -wall_y, wall_y, zc + half - 2.8, z_top),   # top shelf + corner cups (trimmed below)
        box(xw, 38.5, 7.6, 13.0, z_low, 25.9),
        box(xw, 38.5, -13.0, -7.6, z_low, 25.9),
    ]
    # Upper side walls grow out of the back wall at about 45 deg and stay above the reset button
    for y0, y1 in ((half - 2.0, wall_y), (-wall_y, -half + 2.0)):
        parts.append(mf.Manifold.hull(box(xw, xb, y0, y1, 43.2, z_top) + box(xw, xb + 1.6, y0, y1, 44.9, z_top)
                                      + box(xw, 40.0, y0, y1, z_top - 1.8, z_top)))

    # Feet (3.6 mm: an M2x6 screw stays 0.1 mm below the amp PCB), kept clear of the snap arms, + gusset on the left
    arm_lane = 14.9
    z_foot = ATOM_AMP_Z0
    foot_l = mf.Manifold.hull(cyl_z(35.5, 17.5, z1, z_foot, 4.0, n=28) + box(xw, xb, 12.5, 17.5, z1, z_foot))
    foot_r = mf.Manifold.hull(cyl_z(35.5, -17.5, z1, z_foot, 4.0, n=28) + box(xw, xb, -17.5, -12.5, z1, z_foot))
    foot_r += box(20.2, 36.0, -21.0, -arm_lane, z1, z_foot)
    lane = box(xb, 60.0, -arm_lane, arm_lane, z1 - 1.0, z1 + 5.0)
    parts += [foot_l - lane, foot_r - lane]
    parts.append(mf.Manifold.hull(box(xw, xb, 12.5, 17.5, z1, z_foot) + box(xw, xb, 12.5, wall_y, z1, z1 + 14.0)))
    # Amp plate (right), its rear locating lip and the web to the back wall
    parts += [
        box(20.2, 38.3, ATOM_AMP_PLATE_Y, -arm_lane, z1, 48.0),
        box(20.2, ATOM_AMP_X0, -19.0, -arm_lane, z1, 48.0),
        box(xw, xb, ATOM_AMP_PLATE_Y, -12.5, z1, 48.0),
    ]

    # Mic cup: same position and shape as the Pi camera frame
    mic_z, mic_x = zc + 22.0, 32.5

    def mic_pose(m: mf.Manifold) -> mf.Manifold:
        return m.rotate([0, -32, 0]).translate([mic_x, 0.0, mic_z])

    parts.append(mic_pose(cyl_x(0.0, 0.0, -3.5, 2.5, 11.8, n=48)))
    parts.append(mf.Manifold.hull(
        box(xw, xb + 4.0, -9.0, 9.0, z_top - 1.8, z_top)
        + box(mic_x - 3.5, mic_x + 1.0, -7.5, 7.5, mic_z - 7.5, mic_z - 2.0)
    ))

    frame = union(parts)
    frame -= atom_body(spec, fit) + atom_body(spec, fit).translate([8.0, 0.0, 0.0])
    frame -= mic_pose(cyl_x(0.0, 0.0, -1.0, 6.0, 10.3, n=48))
    frame -= mic_pose(cyl_x(0.0, 0.0, -7.5, 1.0, 5.5, n=24))                 # mic wires
    frame -= box(33.5, 46.0, -4.2, 4.2, zc + half - 1.0, mic_z - 7.0)         # cup rim opening above the Atom
    frame -= cyl_x(0.0, zc, xw - 1.0, xb + 1.0, 1.25, n=24)                   # optional M2 into the Atom
    for y0 in (-9.5, 5.0):                                                   # vents (the Atom runs warm)
        frame -= box(xw - 1.0, xb + 1.0, y0, y0 + 4.5, 31.0, 44.0)
    frame ^= sphere(0, 0, zc, spec.r_in - 1.2)
    if arms:   # not trimmed by the sphere: the hooks sit inside the open eye bore of the front dome
        frame += atom_snap_arm(spec, 1) + atom_snap_arm(spec, -1)
    for x, y in spec.cam_frame_holes:
        frame -= cyl_z(x, y, z1 - 1.0, z1 + 5.0, 0.85, n=24)
    return frame


def camera_frame_part(spec: RoundHeadSpec) -> tuple[str, mf.Manifold]:
    """(object name, solid) of the internal camera/mic frame for the selected camera."""
    if spec.is_atom:
        return "round_head_atom_mic_frame", make_atom_mic_frame(spec)
    return "round_head_cam_mic_frame", make_cam_mic_frame(spec)


def make_eye_ring(spec: RoundHeadSpec) -> mf.Manifold:
    """Clean separate RED concentric accent ring (Option B, Plate 4, 100% flat-back-down, ZERO supports!).

    Drops into a matching flat-bottomed circular pocket on `round_head_dome_front` (0.25 mm slip-fit)
    and is retained cleanly by the front lip of `round_head_eye_bezel` — zero AMS purges, razor-sharp seam!
    """
    R, zc = spec.R, spec.zc
    outer_dome = sphere(0, 0, zc, R + 0.8)
    ring_cyl = (
        cyl_x(0.0, zc, spec.eye_ring_back_x, R + 5.0, spec.eye_ring_outer_r, n=72)
        - cyl_x(0.0, zc, spec.eye_ring_back_x - 1.0, R + 6.0, spec.eye_outer_r + 0.25, n=72)
    )
    return ring_cyl ^ outer_dome


def make_dome_halves(spec: RoundHeadSpec) -> tuple[mf.Manifold, mf.Manifold]:
    """Wire-free sky-blue upper dome as a CLAMSHELL: front/rear halves split at x = 0 (the equator).

    The halves are NOT glued and the dome is NOT dropped on from above (the deck, Pi Zero and
    speaker overhang the nut bosses). Each half slides on horizontally at its final height and
    is held by its own 2 M2 screws (up through the base into captive hex nuts):
      * front half (+ eye ring + bezel) slides in from the front along -X,
      * rear half slides in from behind along +X; the rear tongue / front groove lap joint
        runs along X, so it engages during the slide in either order.
    The split sits at x = 0 because each half must not wrap past the equator: the base's
    alignment lip (z 10.5..14.5, r 42.1..43.5) is widest at x = 0, so any material past it
    would be dragged through the lip. For the same reason the nut bosses start above the lip
    (z >= 14.9), the front pair stays below the Pi Zero spacers (z <= 18.5), and the inner wall
    is relieved where the deck corners and the speaker reach into the cavity tapers
    (`verify_assembly` checks all of this with the real solids).

    `round_head_dome_front` includes a flat-bottomed circular pocket (x = 45.4 mm, Ø49.7 mm)
    that seats the separate flat-printed RED `round_head_eye_ring` with crisp concentric alignment!
    """
    R, r_in, zc = spec.R, spec.r_in, spec.zc
    split_x = 0.0
    fit_c = 0.5                                  # clearance of the slide-path reliefs below
    boss_z0 = spec.base_split_z + 3.4            # 14.9: nut bosses start 0.4 mm above the base lip top
    boss_top_front = spec.base_split_z + 7.0     # 18.5: 0.4 mm under the Pi Zero spacer / screw heads
    boss_top_rear = spec.deck_z0 - 4.0           # 22.5: under the deck, clear of the USB-C Dupont fan

    # --- Base hollow spherical shell from z = base_split_z to top ---
    outer = sphere(0, 0, zc, R) ^ box(-R - 2, R + 2, -R - 2, R + 2, spec.base_split_z, zc + R + 2)

    # Front inner cavity (x >= split_x): sphere up to x = +31 mm, then self-supporting taper
    # ending at x = 44.2 mm (leaves 1.2..4.6 mm solid sky-blue floor behind the x = 45.4 mm eye-ring pocket!)
    front_cav_main = sphere(0, 0, zc, r_in) ^ box(split_x - 1.0, 31.2, -R, R, 0.0, zc + R)
    r_at_31 = math.sqrt(max(r_in ** 2 - 31.0 ** 2, 1.0))
    front_cav_taper = cyl_x(0.0, zc, 31.0, 44.2, r_at_31, spec.eye_outer_r + 0.25, n=72)

    # Rear inner cavity (x <= split_x): sphere back to x = -27 mm, then 53 deg self-supporting cone to rear grille
    rear_cav_main = sphere(0, 0, zc, r_in) ^ box(-27.2, split_x + 1.0, -R, R, 0.0, zc + R)
    r_at_m27 = math.sqrt(max(r_in ** 2 - 27.0 ** 2, 1.0))
    rear_cav_taper = cyl_x(0.0, zc, -r_in, -27.0, 11.6, r_at_m27, n=72)

    dome = outer - (front_cav_main + front_cav_taper + rear_cav_main + rear_cav_taper)

    # Inner bottom registration rebate (z = base_split_z .. base_split_z + 3.2) + 45 deg chamfer
    lip_r_out = math.sqrt(r_in ** 2 - (spec.base_split_z - zc) ** 2) + 1.35
    lip_rebate = cyl_z(0, 0, spec.base_split_z - 1.0, spec.base_split_z + 3.2, lip_r_out, n=72)
    lip_chamfer = cyl_z(0, 0, spec.base_split_z + 3.1, spec.base_split_z + 5.2, lip_r_out, lip_r_out - 2.1, n=72)
    dome = dome - (lip_rebate + lip_chamfer)

    # 4 internal M2 hex-nut bosses (front 2 at +/-64 deg on solid cheek, rear 2 at +/-152 deg)
    # Solidly webbed radially into the dome wall (zero floating shells!) + ramped toward split_x.
    # They start ABOVE the base lip (boss_z0) so the halves can slide over it; the screw bridges
    # the 3.4 mm gap between the base boss top (z = base_split_z) and the dome boss.
    bosses = []
    for x, y in spec.shell_screws:
        ang_out = math.atan2(y, x)
        ox = 50.5 * math.cos(ang_out)
        oy = 50.5 * math.sin(ang_out)
        dir_x = -1.0 if x > split_x else 1.0
        top = boss_top_front if x > split_x else boss_top_rear
        web = mf.Manifold.hull(
            cyl_z(x, y, boss_z0, top, 4.4, n=28)
            + cyl_z(ox, oy, boss_z0, top, 4.4, n=20)
            + cyl_z(ox + dir_x * 8.0, oy, boss_z0, top, 2.0, n=16)
        )
        # Keep each boss strictly on its own side of split_x so splitting never leaves slivers
        side_box = (
            box(split_x + 1.0, R + 5.0, -R - 5.0, R + 5.0, spec.base_split_z, spec.deck_z0)
            if x > split_x
            else box(-R - 5.0, split_x - 1.0, -R - 5.0, R + 5.0, spec.base_split_z, spec.deck_z0)
        )
        bosses.append((web ^ sphere(0, 0, zc, R - 0.5)) ^ side_box)
    dome = dome + union(bosses)

    # Cut M2 vertical clearance holes + M2 hex-nut pockets open to the BOTTOM of each boss
    # (z = boss_z0 .. +2.0, AF 4.1 = snug press fit for a 4.0 mm M2 nut; >= 1.6 mm boss above it).
    # Push the nut up into the pocket before fitting the half; the screw from below then pulls it
    # against the pocket roof. Hex vertices point along +/-X so the pocket prints with a pointed,
    # self-supporting roof in both halves' print orientation (split face down).
    nut_af = 4.1
    for x, y in spec.shell_screws:
        dome = dome - cyl_z(x, y, spec.base_split_z - 1.0, spec.deck_z0, 1.2, n=24)
        dome = dome - cyl_z(x, y, boss_z0 - 1.0, boss_z0 + 2.0, nut_af / math.sqrt(3.0), n=6)

    # Front circular cutout for black mono-eye bezel (horizontal on bed when front half prints face-UP!)
    dome = dome - cyl_x(0.0, zc, 0.0, R + 10.0, spec.eye_outer_r + 0.25, n=72)

    # Forehead acoustic pinhole aligned with internal mic
    mic_z = zc + 22.0
    mic_x = 32.5
    mic_hole = cyl_x(0.0, 0.0, 0.0, 26.0, 1.5, n=24).rotate([0, -32, 0]).translate([mic_x, 0.0, mic_z])
    dome = dome - mic_hole

    # Rear speaker grille: 19-hole hex pattern (horizontal on top when rear half prints back-UP!)
    spk_z = zc + 6.0
    grille_holes = [cyl_x(0.0, spk_z, -R - 4.0, -r_in + 4.0, 1.7, n=20)]
    for ring_r, count in [(6.5, 6), (13.0, 12)]:
        for k in range(count):
            ang = 2.0 * math.pi * k / count
            hy = ring_r * math.cos(ang)
            hz = spk_z + ring_r * math.sin(ang)
            grille_holes.append(cyl_x(hy, hz, -R - 4.0, -r_in + 4.0, 1.7, n=20))
    dome = dome - union(grille_holes)

    # Subtle 0.4 mm external V-groove panel line chamfer at x = split_x
    r_seam_out = math.sqrt(max(R ** 2 - split_x ** 2, 1.0))
    v_f = cyl_x(0.0, zc, split_x - 0.01, split_x + 0.45, r_seam_out - 0.45, r_seam_out + 0.1, n=72)
    v_r = cyl_x(0.0, zc, split_x - 0.45, split_x + 0.01, r_seam_out + 0.1, r_seam_out - 0.45, n=72)
    v_groove = (cyl_x(0.0, zc, split_x - 0.45, split_x + 0.45, r_seam_out + 2.0, n=72)) - (v_f + v_r)
    dome = dome - v_groove

    # Slide-path reliefs (wall stays >= 3 mm, see verify_assembly report):
    # each half must have no material on the far side of a static part along its slide axis.
    # Front half slides -X: remove anything behind (-X of) the deck outline; rear half slides +X:
    # remove anything in front (+X) of the deck outline, the speaker and the USB-C Dupont fan.
    # In practice this only trims the cavity tapers where those corners reach into them.
    r_at_deck = math.sqrt(r_in ** 2 - (spec.deck_z1 - zc) ** 2) - 1.5   # same as make_deck
    deck_env = rrect(-34.0 - fit_c, 40.0 + fit_c, -37.0 - fit_c, 37.0 + fit_c,
                     spec.deck_z0 - fit_c, spec.deck_z1 + fit_c, 6.0 + fit_c) ^ cyl_z(
        0, 0, spec.deck_z0 - fit_c, spec.deck_z1 + fit_c, r_at_deck + fit_c, n=72)
    deck_sweep_front = mf.Manifold.hull(deck_env + deck_env.translate([-2.0 * R, 0.0, 0.0]))
    deck_sweep_rear = mf.Manifold.hull(deck_env + deck_env.translate([2.0 * R, 0.0, 0.0]))
    spk_sweep_rear = box(-33.5 - fit_c, split_x + 5.0, -22.0 - fit_c, 22.0 + fit_c,
                         spec.deck_z1 + 2.5 - fit_c, 62.5 + fit_c)  # speaker on its plinth, top z = 62.5
    # USB-C VCC/GND Dupont housings bent sideways (x -37.7..-35.1, |y| 6.7..24.3, z 24.6..42, see verify_spec)
    dupont_sweep_rear = union([
        box(-37.7 - fit_c, split_x + 5.0, y0 - fit_c, y1 + fit_c, 24.6 - fit_c, 42.0 + fit_c)
        for y0, y1 in ((6.7, 24.3), (-24.3, -6.7))
    ])

    # Split at x = split_x (0.0 mm) and add continuous MALE / FEMALE stepped lap-joint lip!
    front = dome ^ box(split_x, R + 5.0, -R - 5.0, R + 5.0, spec.base_split_z - 1.0, zc + R + 5.0)
    rear  = dome ^ box(-R - 5.0, split_x, -R - 5.0, R + 5.0, spec.base_split_z - 1.0, zc + R + 5.0)
    front = front - deck_sweep_front
    rear = rear - union([deck_sweep_rear, spk_sweep_rear, dupont_sweep_rear])

    # Full-arch Male/Female lap joint (starts 4 mm above base_split_z so bottom rebate stays clean):
    # Inner half of wall at seam (r_mid = r_in + 1.35 mm):
    r_seam_mid = math.sqrt(max((r_in + 1.35) ** 2 - split_x ** 2, 1.0))
    r_seam_in  = math.sqrt(max(r_in ** 2 - split_x ** 2, 1.0))
    lip_len = 3.0
    lap_z_clip = box(split_x - 2.0, split_x + lip_len + 2.0, -R, R, spec.base_split_z + 4.5, zc + R)

    # Male tongue on REAR shell extending +3.0 mm into front shell (with 0.5 mm tip lead-in chamfer for easy slip-fit!)
    male_base = (
        cyl_x(0.0, zc, split_x - 0.8, split_x + lip_len - 0.6, r_seam_mid - 0.15, n=72)
        - cyl_x(0.0, zc, split_x - 1.2, split_x + lip_len + 0.5, r_seam_in - 0.1, n=72)
    ) ^ lap_z_clip
    male_tip = (
        cyl_x(0.0, zc, split_x + lip_len - 0.65, split_x + lip_len, r_seam_mid - 0.15, r_seam_mid - 0.55, n=72)
        - cyl_x(0.0, zc, split_x + lip_len - 1.0, split_x + lip_len + 0.5, r_seam_in - 0.1, n=72)
    ) ^ lap_z_clip
    rear = rear + male_base + male_tip

    # Female recessed groove on FRONT shell (+0.25 mm radial clearance & +0.4 mm axial depth + 45 deg inner lead-in!)
    female_groove = (
        cyl_x(0.0, zc, split_x - 0.5, split_x + lip_len + 0.4, r_seam_mid + 0.15, n=72)
        ^ box(split_x - 0.5, split_x + lip_len + 0.4, -R, R, spec.base_split_z + 4.0, zc + R)
    )
    female_chamfer = (
        cyl_x(0.0, zc, split_x + lip_len + 0.35, split_x + lip_len + 2.0, r_seam_mid + 0.15, r_seam_in, n=72)
        ^ box(split_x + lip_len + 0.3, split_x + lip_len + 2.2, -R, R, spec.base_split_z + 4.0, zc + R)
    )
    front = front - (female_groove + female_chamfer)

    # Recessed flat-bottomed circular pocket for separate RED `round_head_eye_ring` (+0.25 mm radial slip-fit!)
    ring_pocket = cyl_x(0.0, zc, spec.eye_ring_back_x, R + 5.0, spec.eye_ring_outer_r + 0.25, n=72)
    front = front - ring_pocket
    return front, rear


def make_eye_bezel(spec: RoundHeadSpec) -> mf.Manifold:
    """Compact wire-free BLACK mono-eye bezel with PCB-hiding rear baffle (Plate 1, ZERO supports!).

    Features a 3.0 mm cylindrical sleeve seating cleanly in the red eye ring, a 45 deg chamfered
    front stop rim retaining the ring, a tight Ø9.5 mm rear baffle at x=46.0 mm hugging the
    black camera lens barrel (hiding 100% of the green PCB!), and a wide Ø34 mm dark conical
    dish giving 140+ deg unobstructed camera FoV!
    """
    R, zc = spec.R, spec.zc
    front_x = R + spec.eye_protrusion
    back_x = spec.bezel_rear_x
    flange_r = spec.eye_outer_r + 0.9  # 20.5 mm front stop rim overlapping inner edge of red ring

    # Rear seating sleeve (x = 46.0..49.0, r = 19.6 mm -> 0.25 mm slip-fit in Ø39.7 mm bore)
    sleeve = cyl_x(0.0, zc, back_x, 49.0, spec.eye_outer_r, n=72)
    # 45 deg support-free transition chamfer + compact front rim (clears red ring front at x = 48.66 mm!)
    chamfer = cyl_x(0.0, zc, 48.95, 49.85, spec.eye_outer_r, flange_r, n=72)
    front_rim = cyl_x(0.0, zc, 49.8, front_x, flange_r, n=72)
    nose_dome = sphere(front_x - 24.0, 0.0, zc, 28.0, n=72)
    bezel = (sleeve + chamfer + front_rim) ^ nose_dome

    # Exact Ø9.5 mm rear baffle aperture (x=46.0) flaring smoothly to Ø34.0 mm front dish (x=53.6)
    fov_cone = (
        cyl_x(0.0, zc, back_x - 1.0, back_x + 0.05, spec.bezel_bore_r, n=72)
        + cyl_x(0.0, zc, back_x, front_x, spec.bezel_bore_r, spec.bezel_front_open_r, n=72)
        + cyl_x(0.0, zc, front_x - 0.05, front_x + 1.0, spec.bezel_front_open_r, n=72)
    )
    bezel = bezel - fov_cone

    return bezel


def make_spacers() -> mf.Manifold:
    """4x 4 mm M2 spacers for hanging Raspberry Pi Zero 2W beneath the deck (Plate 1, support-free)."""
    return union(
        [cyl_z(i * 9.0, 0.0, 0.0, 4.0, 2.75, n=32) - cyl_z(i * 9.0, 0.0, -1.0, 5.0, 1.25, n=24) for i in range(4)]
    )


# ---------------------------------------------------------------------------
# 3MF helpers (Bambu Studio P1S 4 single-color plates)
# ---------------------------------------------------------------------------

def mesh_xml(m: trimesh.Trimesh) -> str:
    v = "".join(f'     <vertex x="{a:.6f}" y="{b:.6f}" z="{c:.6f}"/>\n' for a, b, c in m.vertices)
    t = "".join(f'     <triangle v1="{a}" v2="{b}" v3="{c}"/>\n' for a, b, c in m.faces)
    return f"   <mesh>\n    <vertices>\n{v}    </vertices>\n    <triangles>\n{t}    </triangles>\n   </mesh>\n"


def read_mesh(model: str, oid: int) -> trimesh.Trimesh:
    a = model.index(f'<object id="{oid}" type="model">')
    b = model.index("</object>", a)
    chunk = model[a:b]
    v = np.array(re.findall(r'<vertex x="([^"]+)" y="([^"]+)" z="([^"]+)"', chunk), float)
    f = np.array(re.findall(r'<triangle v1="(\d+)" v2="(\d+)" v3="(\d+)"', chunk), int)
    return trimesh.Trimesh(v, f, process=False)


def open_project(path: str) -> dict[str, bytes]:
    z = zipfile.ZipFile(path)
    names = z.namelist()
    if "3D/3dmodel.model" not in names:
        inner = next(n for n in names if n.lower().endswith(".3mf"))
        z = zipfile.ZipFile(io.BytesIO(z.read(inner)))
    return {n: z.read(n) for n in z.namelist()}


def extract_oem_neck_core(model: str, cfg: str, neck_offset_x: float = -6.7) -> mf.Manifold:
    """Crop the exact OEM neck-mating core from Flashduck's original head plate."""
    m = re.search(rf'assemble_item object_id="{PLATE_OBJ}"[^>]*transform="([^"]+)"', cfg)
    asm = np.array(list(map(float, m.group(1).split()))[9:12])
    local_to_head = asm + PLATE_TO_HEAD

    plate = read_mesh(model, PLATE_MESH)
    plate.apply_translation(local_to_head)
    plate.apply_translation([-neck_offset_x, -ORIG_NECK_CENTER_XY[1], -106.5])
    core = man(plate) ^ box(-23.0, 23.0, -18.0, 18.0, -1.0, 6.0)
    cm = tri(core)
    print(f"  extracted OEM neck core: bounds X[{cm.bounds[0][0]:.1f},{cm.bounds[1][0]:.1f}] "
          f"Y[{cm.bounds[0][1]:.1f},{cm.bounds[1][1]:.1f}] Z[{cm.bounds[0][2]:.1f},{cm.bounds[1][2]:.1f}]")
    return core


def make_short_neck(model: str, cfg: str, shorten_mm: float = 13.0) -> trimesh.Trimesh:
    """Shorten Flashduck's neck (oid=10) by removing `shorten_mm` from its straight Z=88..104 column."""
    if not (0.0 <= shorten_mm <= 15.0):
        sys.exit(f"--neck-shorten must be in [0, 15] mm (got {shorten_mm})")
    m = re.search(rf'assemble_item object_id="{NECK_OBJ}"[^>]*transform="([^"]+)"', cfg)
    tr = np.array(list(map(float, m.group(1).split())), float)
    rot = tr[:9].reshape(3, 3)
    trans = tr[9:12]

    neck = read_mesh(model, NECK_MESH)
    v_asm = neck.vertices @ rot + trans
    neck_asm = trimesh.Trimesh(v_asm, neck.faces, process=False)

    if shorten_mm > 0.0:
        cut_lo = 89.5
        cut_hi = cut_lo + shorten_mm
        nm = man(neck_asm)
        bot = nm ^ box(-60, 60, -60, 60, 70.0, cut_lo + 0.05)
        top = (nm ^ box(-60, 60, -60, 60, cut_hi - 0.05, 135.0)).translate([0.0, 0.0, -shorten_mm])
        short_asm = tri(bot + top)
    else:
        short_asm = neck_asm

    inv_rot = np.linalg.inv(rot)
    v_loc = (short_asm.vertices - trans) @ inv_rot
    out = trimesh.Trimesh(v_loc, short_asm.faces, process=False)
    print(f"  shortened neck (oid={NECK_OBJ}) by {shorten_mm:.1f} mm ({len(out.faces)} tris)")
    return out


def extract_short_neck_head_local(
    model: str, cfg: str, neck_offset_x: float = -6.7, neck_shorten: float = 13.0
) -> mf.Manifold:
    """Return the -13 mm shortened OEM neck directly in head-local coordinates (origin = neck shoulder)."""
    m = re.search(rf'assemble_item object_id="{NECK_OBJ}"[^>]*transform="([^"]+)"', cfg)
    tr = np.array(list(map(float, m.group(1).split())), float)
    rot, trans = tr[:9].reshape(3, 3), tr[9:12]
    short_loc = make_short_neck(model, cfg, shorten_mm=neck_shorten)
    v_hl = short_loc.vertices @ rot + trans - np.array([neck_offset_x, ORIG_NECK_CENTER_XY[1], 106.5 - neck_shorten])
    return man(trimesh.Trimesh(v_hl, short_loc.faces, process=False))


def build_all_parts(
    spec: RoundHeadSpec, short_neck_hl: mf.Manifold | None = None
) -> dict[str, list[tuple[str, int, trimesh.Trimesh]]]:
    """Build all printable single-color objects oriented flat-face-down for cleanest FDM printing."""
    base_sky = make_base(spec)
    front_sky, dome_rear = make_dome_halves(spec)

    # Map object_name -> (optional_rot_matrix, [(subpart_name, extruder_slot, Manifold)])
    rot_m90y = trimesh.transformations.rotation_matrix(-math.pi / 2, [0, 1, 0])
    rot_p90y = trimesh.transformations.rotation_matrix(math.pi / 2, [0, 1, 0])
    rot_180x = trimesh.transformations.rotation_matrix(math.pi, [1, 0, 0])

    frame_name, frame_solid = camera_frame_part(spec)

    grouped: dict[str, tuple[np.ndarray | None, list[tuple[str, int, mf.Manifold]]]] = {
        "round_head_neck_collar":   (rot_180x, [("round_head_neck_collar", 2, make_neck_collar(spec, short_neck_hl))]),
        "round_head_base":          (None,     [("round_head_base", 4, base_sky)]),
        "round_head_deck":          (None,     [("round_head_deck", 3, make_deck(spec))]),
        "round_head_eye_ring":      (rot_m90y, [("round_head_eye_ring", 3, make_eye_ring(spec))]),
        frame_name:                 (None,     [(frame_name, 2, frame_solid)]),
        "round_head_dome_front":    (rot_m90y, [("round_head_dome_front", 4, front_sky)]),
        "round_head_dome_rear":     (rot_p90y, [("round_head_dome_rear", 4, dome_rear)]),
        "round_head_eye_bezel":     (rot_m90y, [("round_head_eye_bezel", 2, make_eye_bezel(spec))]),
        "round_head_spacers":       (None,     [("round_head_spacers", 2, make_spacers())]),
    }

    out: dict[str, list[tuple[str, int, trimesh.Trimesh]]] = {}
    for obj_name, (rot, subs) in grouped.items():
        sub_meshes = []
        for sname, ext, solid in subs:
            m = tri(solid)
            if rot is not None:
                m.apply_transform(rot)
            sub_meshes.append((sname, ext, m))
        # Center all sub-parts of the same multi-material object using their SHARED bounding box!
        all_v = np.vstack([m.vertices for _, _, m in sub_meshes])
        shared_center = 0.5 * (all_v.min(0) + all_v.max(0))
        centered = []
        for sname, ext, m in sub_meshes:
            mc = m.copy()
            mc.apply_translation(-shared_center)
            centered.append((sname, ext, mc))
        out[obj_name] = centered
    return out


def export_stls(parts: dict[str, list[tuple[str, int, trimesh.Trimesh]]], out_dir: Path) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    for obj_name, subs in parts.items():
        all_v = np.vstack([m.vertices for _, _, m in subs])
        z_min = float(all_v[:, 2].min())
        for sname, ext, mesh in subs:
            m = mesh.copy()
            m.apply_translation([0.0, 0.0, -z_min])
            dst = out_dir / f"{sname}.stl"
            m.export(dst)
            sz = m.bounds[1] - m.bounds[0]
            print(f"  {dst.name:34s} (ext={ext}) {len(m.faces):6d} tris  {sz[0]:5.1f} x {sz[1]:5.1f} x {sz[2]:5.1f} mm  wt={m.is_watertight}")


def convert_3mf(
    source: str,
    output: str,
    spec: RoundHeadSpec,
    color_preset: str,
    neck_offset_x: float = -6.7,
    neck_shorten: float = 13.0,
) -> None:
    files = open_project(source)
    model = files["3D/3dmodel.model"].decode("utf-8")
    cfg = files["Metadata/model_settings.config"].decode("utf-8")
    if PLATE_NAME not in cfg:
        sys.exit("この3MFは想定しているバージョン（flashduckv2.0装配优化版）ではありません")

    short_neck_hl = extract_short_neck_head_local(model, cfg, neck_offset_x=neck_offset_x, neck_shorten=neck_shorten)
    parts = build_all_parts(spec, short_neck_hl=short_neck_hl)

    # 1. Cleanly remove unused old duck head/beak/jaw/eye-ring AND old separate neck (oid=10) from ALL sections
    #    (replaced by our unified 1-piece `round_head_neck_collar` on Plate 1!)
    for old_oid in OLD_HEAD_OIDS | {NECK_OBJ}:
        old_mid = old_oid - 1  # mesh object id precedes component wrapper id in this 3MF
        for del_id in (old_mid, old_oid):
            tag = f'<object id="{del_id}" type="model">'
            idx = model.find(tag)
            if idx != -1:
                end = model.index("</object>", idx) + len("</object>")
                model = model[:idx].rstrip(" \t") + model[end:]
        model = re.sub(rf'\s*<item objectid="{old_oid}"[^/]*/>', "", model)
        cfg = re.sub(rf'\s*<object id="{old_oid}">.*?</object>', "", cfg, flags=re.S)
        cfg = re.sub(
            rf'\s*<model_instance>\s*<metadata key="object_id" value="{old_oid}"/>.*?</model_instance>',
            "",
            cfg,
            flags=re.S,
        )
        cfg = re.sub(rf'\s*<assemble_item object_id="{old_oid}"[^/]*/>', "", cfg)

    # 2. Place all 9 printable objects on 4 100% SINGLE-COLOR Bambu P1S plates (zero AMS purge waste!):
    #    Plate 1 (Black, ext=2):    unified neck_collar, eye_bezel, cam_mic_frame, spacers (+ legs x2)
    #    Plate 2 (Yellow, ext=5):   feet x2 only
    #    Plate 3 (Sky Blue, ext=4): dome_front, dome_rear, base (+ torso, covers)
    #    Plate 4 (Red, ext=3):      deck, concentric eye_ring (BOTH 100% flat-back-down, ZERO supports!)
    placement = {
        "round_head_neck_collar":   (1, 2,  70.0,  100.0),
        "round_head_eye_bezel":     (1, 2,  52.0,  195.0),
        camera_frame_part(spec)[0]: (1, 2, 130.0,  212.0),
        "round_head_spacers":       (1, 2, 200.0,  212.0),
        "round_head_dome_front":    (3, 4, 118.0, -114.0),
        "round_head_dome_rear":     (3, 4, 206.0, -114.0),
        "round_head_base":          (3, 4, 198.0, -238.0),
        "round_head_deck":          (4, 3, 405.0, -180.0),
        "round_head_eye_ring":      (4, 3, 492.0, -180.0),
    }

    next_id = max(int(x) for x in re.findall(r'<object id="(\d+)"', model)) + 1
    new_objs_xml = ""
    new_items_xml = ""
    new_cfg_objs = ""
    plate_insts: dict[int, str] = {1: "", 2: "", 3: "", 4: ""}
    identify_id = 910

    for obj_name, subs in parts.items():
        pid, default_ext, px, py = placement[obj_name]
        all_v = np.vstack([m.vertices for _, _, m in subs])
        tz = -float(all_v[:, 2].min())

        comp_xml = ""
        part_cfg_xml = ""
        total_cnt = 0
        sub_ids = []
        for sname, ext, m in subs:
            mid = next_id
            next_id += 1
            sub_ids.append(mid)
            cnt = len(m.faces)
            total_cnt += cnt
            new_objs_xml += f'  <object id="{mid}" type="model">\n' + mesh_xml(m) + "  </object>\n"
            comp_xml += f'    <component objectid="{mid}" transform="1 0 0 0 1 0 0 0 1 0 0 0"/>\n'
            part_cfg_xml += (
                f'    <part id="{mid}" subtype="normal_part">\n'
                f'      <metadata key="name" value="{sname}"/>\n'
                f'      <metadata key="extruder" value="{ext}"/>\n'
                f'      <metadata key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/>\n'
                f'      <mesh_stat face_count="{cnt}" edges_fixed="0" degenerate_facets="0" '
                f'facets_removed="0" facets_reversed="0" backwards_edges="0"/>\n'
                f'    </part>\n'
            )

        wid = next_id
        next_id += 1
        new_objs_xml += f'  <object id="{wid}" type="model">\n   <components>\n{comp_xml}   </components>\n  </object>\n'
        new_items_xml += (
            f'  <item objectid="{wid}" transform="1 0 0 0 1 0 0 0 1 {px:.4f} {py:.4f} {tz:.4f}" '
            f'printable="1"/>\n'
        )
        new_cfg_objs += (
            f'  <object id="{wid}">\n'
            f'    <metadata key="name" value="{obj_name}"/>\n'
            f'    <metadata key="extruder" value="{default_ext}"/>\n'
            f'    <metadata face_count="{total_cnt}"/>\n'
            f'{part_cfg_xml}'
            f'  </object>\n'
        )
        plate_insts[pid] += (
            f'    <model_instance>\n      <metadata key="object_id" value="{wid}"/>\n'
            f'      <metadata key="instance_id" value="0"/>\n'
            f'      <metadata key="identify_id" value="{identify_id}"/>\n    </model_instance>\n'
        )
        identify_id += 1
        sz = all_v.max(0) - all_v.min(0)
        exts_str = "+".join(str(e) for _, e, _ in subs)
        print(f"  plate {pid} (ext={exts_str:3s}) {obj_name:26s} {total_cnt:6d} tris  {sz[0]:5.1f}x{sz[1]:5.1f}x{sz[2]:5.1f} mm")

    model = model.replace(" </resources>", new_objs_xml + " </resources>", 1)
    model = model.replace("</build>", new_items_xml + " </build>", 1)
    cfg = cfg.replace("  <plate>", new_cfg_objs + "  <plate>", 1)

    for pid, inst_xml in plate_insts.items():
        if not inst_xml:
            continue
        i_p = cfg.index(f'<metadata key="plater_id" value="{pid}"/>')
        e_p = cfg.index("</plate>", i_p)
        cfg = cfg[:e_p].rstrip() + "\n" + inst_xml + "  " + cfg[e_p:].lstrip()

    # Unify white ABS -> PLA and apply selected color preset (default: sky-red)
    ps = json.loads(files["Metadata/project_settings.config"])
    for k, v in ps.items():
        if isinstance(v, list) and len(v) == 5:
            v[3] = v[0]
    ps["filament_colour"] = list(COLORS[color_preset])

    files["3D/3dmodel.model"] = model.encode("utf-8")
    files["Metadata/model_settings.config"] = cfg.encode("utf-8")
    files["Metadata/project_settings.config"] = json.dumps(ps, ensure_ascii=False, indent=4).encode("utf-8")
    for stale in (
        "Metadata/cut_information.xml",
        "Metadata/plate_1.json",
        "Metadata/plate_2.json",
        "Metadata/plate_3.json",
        "Metadata/plate_4.json",
    ):
        files.pop(stale, None)

    order = ["[Content_Types].xml", "_rels/.rels"]
    with zipfile.ZipFile(output, "w", zipfile.ZIP_DEFLATED) as zout:
        for name in order + sorted(k for k in files if k not in order):
            zout.writestr(name, files[name])
    print("wrote", output)


def build_snapmaker_u1_project_settings(color_preset: str) -> dict:
    """Build native Snapmaker Orca `Metadata/project_settings.config` for Snapmaker U1 (0.4 nozzle).

    Uses 4 independent toolheads matching our 4 robot filament colors:
      T0 (ext=1): Black  (neck+collar, legs, eye bezel, cam/mic frame, spacers)
      T1 (ext=2): Red    (deck, concentric eye ring)
      T2 (ext=3): Sky    (torso, covers, base, dome front, dome rear)
      T3 (ext=4): Yellow (feet x2)
    """
    pal = COLORS[color_preset]  # [white, black, accent/red, body/sky, feet/yellow]
    u1_colors = [pal[1], pal[2], pal[3], pal[4]]
    n = 4
    return {
        "from": "project",
        "version": "2.2.0.4",
        # --- Machine: Snapmaker U1 (0.4 nozzle), 4 independent toolheads, 270x270x270 ---
        "printer_settings_id": "Snapmaker U1 (0.4 nozzle)",
        "printer_model": "Snapmaker U1",
        "printer_variant": "0.4",
        "printer_technology": "FFF",
        "gcode_flavor": "klipper",
        "single_extruder_multi_material": "0",
        "curr_bed_type": "Textured PEI Plate",
        "default_bed_type": "Textured PEI Plate",
        "bed_model": "Snapmaker U1_bed.stl",
        "bed_texture": "Snapmaker U1_bed.svg",
        "printable_area": ["0.5x1", "270.5x1", "270.5x271", "0.5x271"],
        "printable_height": "270.05",
        "nozzle_diameter": ["0.4"] * n,
        "nozzle_type": "stainless_steel",
        "nozzle_volume": "143",
        "auxiliary_fan": "1",
        "min_layer_height": ["0.08"] * n,
        "max_layer_height": ["0.32"] * n,
        "extruder_colour": u1_colors,
        "extruder_offset": ["0x0"] * n,
        "extruder_clearance_height_to_rod": "27.5",
        "extruder_clearance_radius": "72.5",
        "retraction_length": ["1.5"] * n,
        "retraction_speed": ["30"] * n,
        "deretraction_speed": ["30"] * n,
        "retraction_minimum_travel": ["1"] * n,
        "retract_when_changing_layer": ["1"] * n,
        "retract_length_toolchange": ["10"] * n,
        "retract_before_wipe": ["0%"] * n,
        "wipe": ["1"] * n,
        "wipe_distance": ["2"] * n,
        "z_hop": ["0.4"] * n,
        "z_hop_types": ["Auto Lift"] * n,
        "retract_lift_above": ["0"] * n,
        "retract_lift_below": ["269"] * n,
        "retract_lift_enforce": ["All Surfaces"] * n,
        "machine_tool_change_time": "5",
        "machine_max_speed_z": ["20", "12"],
        "machine_max_speed_e": ["30", "25"],
        "machine_max_jerk_z": ["3", "0.4"],
        "purge_in_prime_tower": "0",
        "enable_filament_ramming": "0",
        "ramming_pressure_advance_value": "0.02",
        "tool_change_temprature_wait": "0",
        "thumbnails": "48x48/PNG, 300x300/PNG",
        # --- Process: 0.20mm Standard @Snapmaker U1 (0.4 nozzle) + tree(auto) build-plate supports ---
        "print_settings_id": "0.20mm Standard @Snapmaker U1 (0.4 nozzle)",
        "layer_height": "0.2",
        "initial_layer_print_height": "0.25",
        "line_width": "0.42",
        "outer_wall_line_width": "0.42",
        "inner_wall_line_width": "0.45",
        "initial_layer_line_width": "0.5",
        "internal_solid_infill_line_width": "0.42",
        "sparse_infill_line_width": "0.45",
        "top_surface_line_width": "0.42",
        "support_line_width": "0.42",
        "wall_loops": "2",
        "top_shell_layers": "5",
        "top_shell_thickness": "1.0",
        "bottom_shell_layers": "3",
        "sparse_infill_density": "15%",
        "sparse_infill_pattern": "grid",
        "elefant_foot_compensation": "0.15",
        "wall_infill_order": "inner wall/outer wall/infill",
        "seam_position": "aligned",
        "seam_gap": "15%",
        "initial_layer_speed": "50",
        "initial_layer_infill_speed": "105",
        "outer_wall_speed": "200",
        "inner_wall_speed": "300",
        "sparse_infill_speed": "270",
        "internal_solid_infill_speed": "250",
        "gap_infill_speed": "250",
        "top_surface_speed": "200",
        "travel_speed": "500",
        "bridge_speed": "50",
        "bridge_flow": "1",
        "bridge_density": "100%",
        "detect_overhang_wall": "1",
        "overhang_1_4_speed": "0",
        "overhang_2_4_speed": "50",
        "overhang_3_4_speed": "30",
        "overhang_4_4_speed": "10",
        "enable_support": "1",
        "support_type": "tree(auto)",
        "support_style": "default",
        "support_on_build_plate_only": "1",
        "support_threshold_angle": "30",
        "support_top_z_distance": "0.2",
        "support_bottom_z_distance": "0.2",
        "support_object_xy_distance": "0.35",
        "support_interface_top_layers": "2",
        "support_interface_bottom_layers": "2",
        "support_interface_spacing": "0.5",
        "support_speed": "150",
        "tree_support_branch_diameter": "2",
        "tree_support_branch_angle": "45",
        "enable_prime_tower": "1",
        "prime_tower_width": "30",
        "prime_volume": "45",
        "prime_tower_brim_width": "5",
        "ooze_prevention": "1",
        "standby_temperature_delta": "-150",
        "preheat_time": "30",
        "exclude_object": "1",
        # --- Filaments: 4x Generic PLA @U1 0.4 nozzle (Black / Red / Sky-Blue / Yellow) ---
        "filament_settings_id": ["Generic PLA @U1 0.4 nozzle"] * n,
        "filament_type": ["PLA"] * n,
        "filament_vendor": ["Generic"] * n,
        "filament_colour": u1_colors,
        "default_filament_colour": u1_colors,
        "filament_diameter": ["1.75"] * n,
        "filament_density": ["1.24"] * n,
        "filament_flow_ratio": ["0.98"] * n,
        "filament_max_volumetric_speed": ["12"] * n,
        "nozzle_temperature": ["220"] * n,
        "nozzle_temperature_initial_layer": ["220"] * n,
        "nozzle_temperature_range_low": ["190"] * n,
        "nozzle_temperature_range_high": ["240"] * n,
        "textured_plate_temp": ["65"] * n,
        "textured_plate_temp_initial_layer": ["65"] * n,
        "hot_plate_temp": ["65"] * n,
        "hot_plate_temp_initial_layer": ["65"] * n,
        "cool_plate_temp": ["35"] * n,
        "cool_plate_temp_initial_layer": ["35"] * n,
        "fan_min_speed": ["100"] * n,
        "fan_max_speed": ["100"] * n,
        "close_fan_the_first_x_layers": ["1"] * n,
        "overhang_fan_speed": ["100"] * n,
        "overhang_fan_threshold": ["50%"] * n,
        "enable_overhang_bridge_fan": ["1"] * n,
        "additional_cooling_fan_speed": ["70"] * n,
        "slow_down_for_layer_cooling": ["1"] * n,
        "slow_down_layer_time": ["8"] * n,
        "slow_down_min_speed": ["20"] * n,
        "pressure_advance": ["0.02"] * n,
        "enable_pressure_advance": ["0"] * n,
        "filament_retract_length_toolchange": ["10"] * n,
        "filament_minimal_purge_on_wipe_tower": ["15"] * n,
        "filament_multitool_ramming": ["1"] * n,
        "filament_multitool_ramming_flow": ["20"] * n,
        "filament_multitool_ramming_volume": ["0.5"] * n,
        "filament_is_support": ["0"] * n,
    }


def convert_3mf_snapmaker_u1(
    source: str,
    output: str,
    spec: RoundHeadSpec,
    color_preset: str,
    neck_offset_x: float = -6.7,
    neck_shorten: float = 13.0,
) -> None:
    """Export a native 2-plate Snapmaker Orca 3MF for Snapmaker U1 (0.4 nozzle, 4 toolheads, 270x270 bed).

    Toolhead mapping (T0..T3 -> extruder 1..4):
      T0 (ext=1): Black  — unified neck+collar, legs x2, eye bezel, cam/mic frame, spacers
      T1 (ext=2): Red    — electronics deck, concentric eye ring
      T2 (ext=3): Sky    — torso, covers x2, base, dome_front, dome_rear
      T3 (ext=4): Yellow — feet x2

    Plates (270x270 bed, Orca 1.2x plate pitch = 324 mm):
      Plate 1 (Black + Red + Yellow, 10 parts): fast multi-toolhead print (top-right corner reserved for prime tower!)
      Plate 2 (Sky-Blue only, 6 parts):         100% single-toolhead print for blemish-free dome & body!
    """
    files = open_project(source)
    model_src = files["3D/3dmodel.model"].decode("utf-8")
    cfg_src = files["Metadata/model_settings.config"].decode("utf-8")
    if PLATE_NAME not in cfg_src:
        sys.exit("この3MFは想定しているバージョン（flashduckv2.0装配优化版）ではありません")

    short_neck_hl = extract_short_neck_head_local(model_src, cfg_src, neck_offset_x=neck_offset_x, neck_shorten=neck_shorten)
    new_parts = build_all_parts(spec, short_neck_hl=short_neck_hl)

    # Extract & center the 7 kept OEM lower-body meshes in their exact printable orientations from source 3MF
    def extract_printable_oem(oid: int, mid: int) -> trimesh.Trimesh:
        mi = re.search(rf'<item objectid="{oid}" transform="([^"]+)"', model_src)
        tr = list(map(float, mi.group(1).split()))
        rot = np.array(tr[:9]).reshape(3, 3)
        m = read_mesh(model_src, mid)
        v = m.vertices @ rot
        ctr = 0.5 * (v.min(0) + v.max(0))
        return trimesh.Trimesh(v - ctr, m.faces, process=False)

    frame_name = camera_frame_part(spec)[0]

    # Snapmaker U1 2-plate layout (Plate 1: origin [0.5, 1.0]; Plate 2: origin [324.5, 1.0])
    # Each entry: (name, plate_id, u1_extruder_1to4, local_x, local_y, Trimesh)
    plate2_x = 324.0
    u1_items: list[tuple[str, int, int, float, float, trimesh.Trimesh]] = [
        # --- Plate 1: Black (ext=1) + Red (ext=2) + Yellow (ext=4) [10 parts, top-right open for prime tower] ---
        ("foot_left",               1, 4,  45.0,  72.0, extract_printable_oem(12, 11)),
        ("foot_right",              1, 4, 102.0,  72.0, extract_printable_oem(14, 13)),
        ("round_head_deck",         1, 2, 180.0,  68.0, new_parts["round_head_deck"][0][2]),
        ("round_head_neck_collar",  1, 1,  54.0, 162.0, new_parts["round_head_neck_collar"][0][2]),
        ("leg_left",                1, 1, 120.0, 148.0, extract_printable_oem(16, 15)),
        ("leg_right",               1, 1, 120.0, 186.0, extract_printable_oem(18, 17)),
        ("round_head_eye_ring",     1, 2, 182.0, 154.0, new_parts["round_head_eye_ring"][0][2]),
        ("round_head_eye_bezel",    1, 1,  48.0, 224.0, new_parts["round_head_eye_bezel"][0][2]),
        (frame_name,                1, 1, 104.0, 224.0, new_parts[frame_name][0][2]),
        ("round_head_spacers",      1, 1, 160.0, 218.0, new_parts["round_head_spacers"][0][2]),
        # --- Plate 2: Sky-Blue only (ext=3) [6 parts, 100% single-toolhead] ---
        ("torso",                   2, 3,  42.0, 195.0, extract_printable_oem(8,  7)),
        ("round_head_dome_front",   2, 3, 116.0, 195.0, new_parts["round_head_dome_front"][0][2]),
        ("round_head_dome_rear",    2, 3, 210.0, 195.0, new_parts["round_head_dome_rear"][0][2]),
        ("torso_cover_right",       2, 3,  54.0,  72.0, extract_printable_oem(22, 21)),
        ("torso_cover_left",        2, 3, 124.0,  72.0, extract_printable_oem(24, 23)),
        ("round_head_base",         2, 3, 210.0,  74.0, new_parts["round_head_base"][0][2]),
    ]

    objs_xml = ""
    items_xml = ""
    cfg_objs_xml = ""
    plate_insts: dict[int, str] = {1: "", 2: ""}
    asm_xml = ""
    next_id = 1
    identify_id = 910

    for name, pid, ext, lx, ly, mesh in u1_items:
        mid = next_id
        wid = next_id + 1
        next_id += 2
        wx = lx + (plate2_x if pid == 2 else 0.0)
        wy = ly
        tz = -float(mesh.bounds[0][2])
        cnt = len(mesh.faces)
        sz = mesh.bounds[1] - mesh.bounds[0]

        objs_xml += f'  <object id="{mid}" type="model">\n' + mesh_xml(mesh) + "  </object>\n"
        objs_xml += (
            f'  <object id="{wid}" type="model">\n'
            f'   <components>\n'
            f'    <component objectid="{mid}" transform="1 0 0 0 1 0 0 0 1 0 0 0"/>\n'
            f'   </components>\n'
            f'  </object>\n'
        )
        items_xml += (
            f'  <item objectid="{wid}" transform="1 0 0 0 1 0 0 0 1 {wx:.4f} {wy:.4f} {tz:.4f}" printable="1"/>\n'
        )
        cfg_objs_xml += (
            f'  <object id="{wid}">\n'
            f'    <metadata key="name" value="{name}"/>\n'
            f'    <metadata key="extruder" value="{ext}"/>\n'
            f'    <metadata face_count="{cnt}"/>\n'
            f'    <part id="{mid}" subtype="normal_part">\n'
            f'      <metadata key="name" value="{name}"/>\n'
            f'      <metadata key="extruder" value="{ext}"/>\n'
            f'      <metadata key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/>\n'
            f'      <mesh_stat face_count="{cnt}" edges_fixed="0" degenerate_facets="0" '
            f'facets_removed="0" facets_reversed="0" backwards_edges="0"/>\n'
            f'    </part>\n'
            f'  </object>\n'
        )
        plate_insts[pid] += (
            f'    <model_instance>\n      <metadata key="object_id" value="{wid}"/>\n'
            f'      <metadata key="instance_id" value="0"/>\n'
            f'      <metadata key="identify_id" value="{identify_id}"/>\n    </model_instance>\n'
        )
        asm_xml += f'   <assemble_item object_id="{wid}" instance_id="0" transform="1 0 0 0 1 0 0 0 1 {wx:.4f} {wy:.4f} {tz:.4f}" offset="0 0 0" />\n'
        identify_id += 1
        print(f"  U1 plate {pid} (T{ext-1}/ext={ext}) {name:26s} {cnt:6d} tris  {sz[0]:5.1f}x{sz[1]:5.1f}x{sz[2]:5.1f} mm")

    new_model = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<model unit="millimeter" xml:lang="en-US" '
        'xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" '
        'xmlns:BambuStudio="http://schemas.bambulab.com/package/2021">\n'
        ' <metadata name="Application">Snapmaker_Orca-2.2.0</metadata>\n'
        ' <metadata name="BambuStudio:3mfVersion">1</metadata>\n'
        ' <resources>\n'
        + objs_xml
        + ' </resources>\n <build>\n'
        + items_xml
        + ' </build>\n</model>\n'
    )

    new_cfg = (
        '<?xml version="1.0" encoding="UTF-8"?>\n<config>\n'
        + cfg_objs_xml
        + '  <plate>\n'
        + '    <metadata key="plater_id" value="1"/>\n'
        + '    <metadata key="plater_name" value="U1_Plate1_Blk_Red_Yel"/>\n'
        + '    <metadata key="locked" value="false"/>\n'
        + plate_insts[1]
        + '  </plate>\n'
        + '  <plate>\n'
        + '    <metadata key="plater_id" value="2"/>\n'
        + '    <metadata key="plater_name" value="U1_Plate2_SkyBlue"/>\n'
        + '    <metadata key="locked" value="false"/>\n'
        + plate_insts[2]
        + '  </plate>\n'
        + '  <assemble>\n'
        + asm_xml
        + '  </assemble>\n</config>\n'
    )

    ps = build_snapmaker_u1_project_settings(color_preset)
    out_files = {
        "[Content_Types].xml": files["[Content_Types].xml"],
        "_rels/.rels": files["_rels/.rels"],
        "3D/3dmodel.model": new_model.encode("utf-8"),
        "Metadata/model_settings.config": new_cfg.encode("utf-8"),
        "Metadata/project_settings.config": json.dumps(ps, ensure_ascii=False, indent=4).encode("utf-8"),
    }
    order = ["[Content_Types].xml", "_rels/.rels"]
    with zipfile.ZipFile(output, "w", zipfile.ZIP_DEFLATED) as zout:
        for name in order + sorted(k for k in out_files if k not in order):
            zout.writestr(name, out_files[name])
    print("wrote Snapmaker U1 3MF:", output)


def export_assembled_3mf(
    source: str,
    output: str,
    spec: RoundHeadSpec,
    color_preset: str,
    neck_offset_x: float = -6.7,
    neck_shorten: float = 13.0,
    printer: str = "bambu-p1s",
) -> None:
    """Export a single full-robot ASSEMBLED multi-part Bambu Studio 3MF for 3D fit/alignment inspection.

    All 18 parts (feet, legs, torso+covers, -13 mm shortened neck, collar, base+chin visor,
    deck, 4x Pi spacers, cam/mic frame, front dome+visor, rear dome, eye bezel) are placed in
    their exact assembled 3D coordinates inside ONE multi-part object so Bambu Studio preserves
    every part's exact Z height and lets you toggle visibility of any part to inspect internals.
    """
    files = open_project(source)
    model_src = files["3D/3dmodel.model"].decode("utf-8")
    cfg_src = files["Metadata/model_settings.config"].decode("utf-8")
    if PLATE_NAME not in cfg_src:
        sys.exit("この3MFは想定しているバージョン（flashduckv2.0装配优化版）ではありません")

    def read_asm_mesh(oid: int, mid: int, override_mesh: trimesh.Trimesh | None = None) -> trimesh.Trimesh:
        m = re.search(rf'assemble_item object_id="{oid}"[^>]*transform="([^"]+)"', cfg_src)
        tr = np.array(list(map(float, m.group(1).split())), float)
        rot, trans = tr[:9].reshape(3, 3), tr[9:12]
        mesh = override_mesh if override_mesh is not None else read_mesh(model_src, mid)
        return trimesh.Trimesh(mesh.vertices @ rot + trans, mesh.faces, process=False)

    short_neck_hl = extract_short_neck_head_local(model_src, cfg_src, neck_offset_x=neck_offset_x, neck_shorten=neck_shorten)
    head_origin = np.array([neck_offset_x, 0.0, 106.5 - neck_shorten])

    def head_tri(solid: mf.Manifold) -> trimesh.Trimesh:
        m = tri(solid)
        m.apply_translation(head_origin)
        return m

    base_sky = make_base(spec)
    front_sky, dome_rear = make_dome_halves(spec)
    asm_spacers = union(
        [
            cyl_z(x, y, spec.deck_z0 - 4.0, spec.deck_z0, 2.75, n=32)
            - cyl_z(x, y, spec.deck_z0 - 5.0, spec.deck_z0 + 1.0, 1.25, n=24)
            for x, y in spec.pi_holes
        ]
    )

    frame_name, frame_solid = camera_frame_part(spec)

    # Map logical color slots for Bambu (2=Blk,3=Red,4=Sky,5=Yel) vs Snapmaker U1 (1=Blk,2=Red,3=Sky,4=Yel)
    ext_shift = -1 if printer == "snapmaker-u1" else 0
    bed_cx, bed_cy = (135.5, 136.0) if printer == "snapmaker-u1" else (128.0, 128.0)

    asm_parts: list[tuple[str, int, trimesh.Trimesh]] = [
        ("01_foot_left",                5 + ext_shift, read_asm_mesh(12, 11)),
        ("02_foot_right",               5 + ext_shift, read_asm_mesh(14, 13)),
        ("03_leg_left",                 2 + ext_shift, read_asm_mesh(16, 15)),
        ("04_leg_right",                2 + ext_shift, read_asm_mesh(18, 17)),
        ("05_torso",                    4 + ext_shift, read_asm_mesh(8,  7)),
        ("06_torso_cover_right",        4 + ext_shift, read_asm_mesh(22, 21)),
        ("07_torso_cover_left",         4 + ext_shift, read_asm_mesh(24, 23)),
        ("08_round_head_neck_collar",   2 + ext_shift, head_tri(make_neck_collar(spec, short_neck_hl))),
        ("09_round_head_base",          4 + ext_shift, head_tri(base_sky)),
        ("10_round_head_deck",          3 + ext_shift, head_tri(make_deck(spec))),
        ("11_round_head_spacers_x4",    2 + ext_shift, head_tri(asm_spacers)),
        (f"12_{frame_name}",            2 + ext_shift, head_tri(frame_solid)),
        ("13_round_head_dome_front",    4 + ext_shift, head_tri(front_sky)),
        ("14_round_head_dome_rear",     4 + ext_shift, head_tri(dome_rear)),
        ("15_round_head_eye_ring_red",  3 + ext_shift, head_tri(make_eye_ring(spec))),
        ("16_round_head_eye_bezel",     2 + ext_shift, head_tri(make_eye_bezel(spec))),
    ]

    # Center entire assembled robot around its shared bounding box center, then rest feet at Z=0 on Plate 1 (128, 128)
    all_v = np.vstack([m.vertices for _, _, m in asm_parts])
    shared_center = 0.5 * (all_v.min(0) + all_v.max(0))
    tz = float(shared_center[2] - all_v[:, 2].min())
    tot_sz = all_v.max(0) - all_v.min(0)

    objs_xml = ""
    comp_xml = ""
    parts_cfg_xml = ""
    total_faces = 0
    for idx, (pname, ext, mesh) in enumerate(asm_parts, start=1):
        mc = mesh.copy()
        mc.apply_translation(-shared_center)
        cnt = len(mc.faces)
        total_faces += cnt
        objs_xml += f'  <object id="{idx}" type="model">\n' + mesh_xml(mc) + "  </object>\n"
        comp_xml += f'    <component objectid="{idx}" transform="1 0 0 0 1 0 0 0 1 0 0 0"/>\n'
        parts_cfg_xml += (
            f'    <part id="{idx}" subtype="normal_part">\n'
            f'      <metadata key="name" value="{pname}"/>\n'
            f'      <metadata key="extruder" value="{ext}"/>\n'
            f'      <metadata key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/>\n'
            f'      <mesh_stat face_count="{cnt}" edges_fixed="0" degenerate_facets="0" '
            f'facets_removed="0" facets_reversed="0" backwards_edges="0"/>\n'
            f'    </part>\n'
        )

    wid = len(asm_parts) + 1
    objs_xml += f'  <object id="{wid}" type="model">\n   <components>\n{comp_xml}   </components>\n  </object>\n'

    header_end = model_src.index(" <resources>")
    new_model = (
        model_src[:header_end]
        + " <resources>\n"
        + objs_xml
        + " </resources>\n <build>\n"
        + f'  <item objectid="{wid}" transform="1 0 0 0 1 0 0 0 1 {bed_cx:.4f} {bed_cy:.4f} {tz:.4f}" printable="1"/>\n'
        + " </build>\n</model>\n"
    )

    new_cfg = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        "<config>\n"
        f'  <object id="{wid}">\n'
        '    <metadata key="name" value="flashduck_round_pizero_assembled"/>\n'
        f'    <metadata key="extruder" value="{4 + ext_shift}"/>\n'
        f'    <metadata face_count="{total_faces}"/>\n'
        f"{parts_cfg_xml}"
        "  </object>\n"
        "  <plate>\n"
        '    <metadata key="plater_id" value="1"/>\n'
        '    <metadata key="plater_name" value="Assembled_Check"/>\n'
        '    <metadata key="locked" value="false"/>\n'
        "    <model_instance>\n"
        f'      <metadata key="object_id" value="{wid}"/>\n'
        '      <metadata key="instance_id" value="0"/>\n'
        '      <metadata key="identify_id" value="901"/>\n'
        "    </model_instance>\n"
        "  </plate>\n"
        "  <assemble>\n"
        f'   <assemble_item object_id="{wid}" instance_id="0" transform="1 0 0 0 1 0 0 0 1 {bed_cx:.1f} {bed_cy:.1f} {tz:.4f}" offset="0 0 0" />\n'
        "  </assemble>\n"
        "</config>\n"
    )

    if printer == "snapmaker-u1":
        ps = build_snapmaker_u1_project_settings(color_preset)
    else:
        ps = json.loads(files["Metadata/project_settings.config"])
        for k, v in ps.items():
            if isinstance(v, list) and len(v) == 5:
                v[3] = v[0]
        ps["filament_colour"] = list(COLORS[color_preset])

    out_files = {
        k: v
        for k, v in files.items()
        if not (
            k.startswith("Metadata/plate_")
            or k.startswith("Metadata/top_")
            or k.startswith("Metadata/pick_")
            or k == "Metadata/cut_information.xml"
        )
    }
    out_files["3D/3dmodel.model"] = new_model.encode("utf-8")
    out_files["Metadata/model_settings.config"] = new_cfg.encode("utf-8")
    out_files["Metadata/project_settings.config"] = json.dumps(ps, ensure_ascii=False, indent=4).encode("utf-8")

    order = ["[Content_Types].xml", "_rels/.rels"]
    with zipfile.ZipFile(output, "w", zipfile.ZIP_DEFLATED) as zout:
        for name in order + sorted(k for k in out_files if k not in order):
            zout.writestr(name, out_files[name])
    print(f"wrote assembled 3MF: {output} ({len(asm_parts)} parts, {total_faces} tris, "
          f"size {tot_sz[0]:.1f}L x {tot_sz[1]:.1f}W x {tot_sz[2]:.1f}H mm)")


def verify_spec(spec: RoundHeadSpec) -> None:
    """Verify hole spacing, wire cutout margins, camera FoV, and 3D component/pin clearances."""
    r_at_deck = math.sqrt(spec.r_in ** 2 - (spec.deck_z1 - spec.zc) ** 2) - 1.5
    all_holes = (
        [("pi", p) for p in spec.pi_holes]
        + [("pca", p) for p in spec.pca_holes]
        + [("pil", p) for p in spec.pillars]
        + [("cam", p) for p in spec.cam_frame_holes]
    )

    for name, (x, y) in all_holes:
        rr = math.hypot(x, y)
        if rr + 4.0 >= r_at_deck:
            sys.exit(f"Geometry error: {name} hole ({x},{y}) too close to deck edge (r={rr:.1f} vs {r_at_deck:.1f})")

    min_d = 999.0
    for i in range(len(all_holes)):
        for j in range(i + 1, len(all_holes)):
            d = math.hypot(all_holes[i][1][0] - all_holes[j][1][0], all_holes[i][1][1] - all_holes[j][1][1])
            min_d = min(min_d, d)
            if d < 7.0:
                sys.exit(f"Geometry error: holes {all_holes[i]} & {all_holes[j]} overlap ({d:.2f} mm < 7.0 mm)")

    cutouts = [
        ("GPIO_slot",  *spec.gpio_slot),
        ("Servo_win", -11.0,  1.5, -18.0, 18.0),
        ("Atom_notch", *spec.atom_notch) if spec.is_atom else ("Cam_CSI",    37.5, 44.0, -13.5, 13.5),
        ("USBC_notch",-44.0,-28.0, -10.5, 10.5),
    ]
    # Only exception to the 4.0 mm rule: the widened GPIO header slot ends sit 3.0 mm from the
    # +X Pi Zero holes (1.8 mm wall around the M2 clearance hole), accepted for header pass-through.
    min_gap_exceptions = {("GPIO_slot", "pi"): 2.8}
    for cname, x0, x1, y0, y1 in cutouts:
        for hname, (hx, hy) in all_holes:
            need = min_gap_exceptions.get((cname, hname), 4.0)
            d = math.hypot(max(x0 - hx, 0.0, hx - x1), max(y0 - hy, 0.0, hy - y1))
            if d < need:
                sys.exit(f"Geometry error: {hname}({hx},{hy}) clipped by {cname} ({d:.1f} mm < {need:.1f} mm)")

    # 2x20 GPIO header body (5.08 x 50.8 mm) on the Pi's +X edge must pass up through the slot.
    hdr_x = max(x for x, _ in spec.pi_holes)
    hdr_y = sum(y for _, y in spec.pi_holes) / len(spec.pi_holes)
    hdr_w, hdr_l = 5.08, 50.8
    gx0, gx1, gy0, gy1 = spec.gpio_slot
    gr = spec.gpio_slot_r
    clr_x = min(hdr_x - hdr_w / 2 - gx0, gx1 - (hdr_x + hdr_w / 2))
    clr_y = min(hdr_y - hdr_l / 2 - gy0, gy1 - (hdr_y + hdr_l / 2))
    # Rounded slot corners: margin of each header body corner inside the rounded rectangle
    clr_corner = min(
        gr - math.hypot(max(gx0 + gr - cx, 0.0, cx - (gx1 - gr)), max(gy0 + gr - cy, 0.0, cy - (gy1 - gr)))
        for cx in (hdr_x - hdr_w / 2, hdr_x + hdr_w / 2)
        for cy in (hdr_y - hdr_l / 2, hdr_y + hdr_l / 2)
    )
    print(f"  [check] GPIO header {hdr_w}x{hdr_l} @({hdr_x:.2f},{hdr_y:.2f}) in slot: "
          f"x clearance {clr_x:.2f} mm/side, y clearance {clr_y:.2f} mm/end, corner {clr_corner:.2f} mm")
    if clr_x < 0.3 or clr_y < 0.5 or clr_corner < 0.0:
        sys.exit(f"Geometry error: GPIO header body does not clear deck slot "
                 f"(x {clr_x:.2f} < 0.3, y {clr_y:.2f} < 0.5, or corner {clr_corner:.2f} < 0)")

    for x, y in spec.shell_screws:
        if math.hypot(x, y) + 2.5 > spec.dome_cut_r:
            sys.exit(f"Geometry error: shell screw ({x:.1f},{y:.1f}) outside flat base r={spec.dome_cut_r:.1f}")
        for px, py in spec.pillars:
            if math.hypot(x - px, y - py) < 8.5:
                sys.exit(f"Geometry error: shell screw ({x:.1f},{y:.1f}) too close to pillar ({px:.1f},{py:.1f})")

    for x, y in spec.collar_screws:
        if math.hypot(x, y) + 3.5 > spec.collar_radius:
            sys.exit(f"Geometry error: collar screw ({x:.1f},{y:.1f}) too close to collar edge r={spec.collar_radius}")
        if abs(y) < 12.0:
            sys.exit(f"Geometry error: collar screw ({x:.1f},{y:.1f}) too close to MG90S servo bay")
        for px, py in spec.pillars + spec.shell_screws:
            if math.hypot(x - px, y - py) < 8.5:
                sys.exit(f"Geometry error: collar screw ({x:.1f},{y:.1f}) too close to ({px:.1f},{py:.1f})")

    mic_z = spec.zc + 22.0
    mic_x = 32.5
    envelopes = [
        ("MG90S Neck Servo top",    5.5,   0.0,  8.5, 25.5, 13.5,  4.0),
        ("Pi Zero + SD + CSI",      5.5,   1.0, 23.5, 30.0, 76.0,  6.0),
        ("PCA9685 + hdrs + plugs", -3.5,   0.0, 45.5, 27.0, 79.0, 28.0),
        ("Speaker + wire grommet",-25.5,   0.0, 47.0, 15.5, 49.0, 31.0),
        ("MAX98357A Amp + wires",  28.6, -11.0, 37.0, 17.5, 19.0, 15.0),
        ("Camera PCB (P5V04A)",    41.8,   0.0, spec.zc - 2.5, 1.5, 25.0, 24.0),
        ("INMP441 Mic (on frame)", mic_x,  0.0, mic_z, 10.0, 20.0, 13.0),
        ("USB-C rcpt + PCB + 5.1k",-33.5,   0.0, 15.75, 9.0, 19.0, 17.5),  # z 7..24.5 (plug from below)
        ("USB-C PCB top + 2x6 hdr",-32.05,  0.0, 27.75, 6.1, 19.0,  6.5),  # x -35.1..-29.0, z 24.5..31.0
        ("USB-C unused 8 pins",   -38.1,   0.0, 26.7,  6.0,  8.4,  3.4),  # middle 4 cols straight, to x -41.1
        # End columns (VCC y=+6.35 / GND y=-6.35) bent sideways at x=-36.4, then raised: lower row ~20 deg,
        # upper row ~30 deg (fan, so the 2 housings don't touch and the lower one clears the rear dome
        # nut-boss web top at z=22.5). Box = both 2.6x2.6x14 housings + wires turning up to z=42.
        ("USB-C VCC Dupont (+Y)", -36.4,  15.5, 33.3,  2.6, 17.6, 17.4),  # x -37.7..-35.1, y 6.7..24.3, z 24.6..42
        ("USB-C GND Dupont (-Y)", -36.4, -15.5, 33.3,  2.6, 17.6, 17.4),
        ("GPIO hdr Dupont + wires", 16.85,  1.0, 38.0,  6.0, 52.0, 18.0),  # housings + wire bend above deck
    ]
    if spec.is_atom:
        swap = ("MAX98357A Amp + wires", "Camera PCB (P5V04A)")
        envelopes = [e for e in envelopes if e[0] not in swap] + [
            (name, (x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2, x1 - x0, y1 - y0, z1 - z0)
            for name, (x0, x1, y0, y1, z0, z1) in atom_boxes(spec).items()
        ]
    for name, cx, cy, cz, sx, sy, sz in envelopes:
        md = max(
            math.sqrt((cx + dx) ** 2 + (cy + dy) ** 2 + (cz + dz - spec.zc) ** 2)
            for dx in (-sx / 2, sx / 2) for dy in (-sy / 2, sy / 2) for dz in (-sz / 2, sz / 2)
        )
        margin = spec.r_in - md
        print(f"  [check] {name:24s} sphere margin = {margin:+5.1f} mm")
        if margin < 0.0:
            sys.exit(f"Geometry error: {name} exceeds inner sphere by {-margin:.1f} mm (try larger --diameter)")

    for i in range(len(envelopes)):
        for j in range(i + 1, len(envelopes)):
            a, b = envelopes[i][1:], envelopes[j][1:]
            if all(abs(a[k] - b[k]) < (a[k + 3] + b[k + 3]) * 0.5 - 1e-6 for k in range(3)):
                sys.exit(f"Geometry error: {envelopes[i][0]} overlaps {envelopes[j][0]}")

    if spec.is_atom:
        # Worst case: entrance pupil (Ø1.2 mm) 3 mm behind the Atom's front face, and the published
        # FoV read as the horizontal angle of a 4:3 sensor (so the diagonal is wider).
        tan_diag = math.tan(math.radians(spec.atom_fov_deg / 2)) * 1.25
        bore_need = 0.6 + (spec.bezel_rear_x - spec.atom_front_x + 3.0) * tan_diag
        dish_need = 0.6 + (spec.R + spec.eye_protrusion - spec.atom_front_x + 3.0) * tan_diag
        print(f"  [check] Atom view cone (worst case, half-angle {math.degrees(math.atan(tan_diag)):.1f} deg): "
              f"r {bore_need:.2f} at bezel bore r {spec.bezel_bore_r:.2f}, "
              f"r {dish_need:.2f} at dish r {spec.bezel_front_open_r:.2f}")
        if bore_need > spec.bezel_bore_r or dish_need > spec.bezel_front_open_r:
            sys.exit("Geometry error: bezel clips the AtomS3R-CAM view cone")
        print(f"  [check] min hole spacing = {min_d:.2f} mm — ALL OK!")
        return

    lens_front_x = spec.cam_pcb_x_front + 5.8
    assert spec.bezel_bore_r >= 4.0, "Bezel rear baffle must clear Ø7.5 mm Pi Camera round lens barrel!"
    front_x = spec.R + spec.eye_protrusion
    unobstructed_fov = 2.0 * math.degrees(math.atan((spec.bezel_front_open_r - 2.0) / (front_x - lens_front_x)))
    print(f"  [check] min hole spacing = {min_d:.2f} mm, PCB-hiding baffle Ø{spec.bezel_bore_r*2:.1f} mm, "
          f"unobstructed camera FoV (Ø4mm pupil) = {unobstructed_fov:.1f} deg — ALL OK!")


def atom_boxes(spec: RoundHeadSpec) -> dict[str, tuple[float, float, float, float, float, float]]:
    """AtomS3R-CAM variant keep-out boxes (x0, x1, y0, y1, z0, z1), head-local mm.

    The Atom comes from the official drawing. The plugs, cable and amp are ASSUMPTIONS about
    purchased parts: compare them with the real ones.
    """
    zc, h = spec.zc, spec.atom_w / 2
    ux = spec.atom_front_x - spec.atom_usb_from_front
    zb = zc - h
    ax, ay, az = ATOM_AMP_X0, ATOM_AMP_PLATE_Y - 1.0, ATOM_AMP_Z0   # 1 mm foam tape behind the PCB
    return {
        "AtomS3R-CAM":            (spec.atom_back_x, spec.atom_front_x, -h, h, zb, zc + h),
        # Low-profile angled USB-C plug: 12 wide x 7 thick, ending 8 mm below the port, cable to the
        # rear. Its shoulder sits 0.55 mm off the port face because the Grove socket is 0.5 mm proud.
        "Atom USB-C plug":        (ux - 3.5, ux + 3.5, -6.0, 6.0, zb - 8.0, zb - 0.55),
        "Atom USB cable (front)": (21.0, ux - 3.5, -2.0, 2.0, zb - 8.0, zb - 4.0),
        "Atom USB cable (under Pi)": (-14.0, 21.0, -2.0, 2.0, 13.5, 17.5),
        # Pi micro-USB (OTG) plug: port on the Pi's -X edge, y = -7.9, centre 1.3 mm above the PCB
        # top (z = 22.5). Only 2.7 mm are left up to the deck, so the plug may be 5 mm thick at most.
        "Pi micro-USB plug":      (-24.0, -9.6, -13.4, -2.4, 21.3, 26.3),
        # MAX98357A standing upright: 17.5 x 19 mm PCB with parts/soldered wires, and a screw
        # terminal 10 x 12 mm, 10 mm high, at the LOWER edge (pin row up)
        "MAX98357A PCB + wires":  (ax, ax + 17.5, ay - 4.0, ay, az, az + 19.0),
        "MAX98357A terminal":     (ax + 3.75, ax + 13.75, ay - 11.6, ay - 4.0, az + 0.5, az + 12.5),
    }


def atom_envelopes(spec: RoundHeadSpec) -> list[tuple[str, mf.Manifold]]:
    """Solids for `atom_boxes` (real Atom outline) plus the mic and the nearby screw heads."""
    zc = spec.zc
    boxes = atom_boxes(spec)
    zb = boxes["AtomS3R-CAM"][4]
    # Grove socket: 12.4 mm wide, rear 5.2 mm of the body, 0.5 mm proud of the USB-C side
    grove = box(spec.atom_back_x, spec.atom_back_x + 5.2, -6.2, 6.2, zb - 0.5, zb + 1.0)
    ux = spec.atom_front_x - spec.atom_usb_from_front
    shell = box(ux - 1.3, ux + 1.3, -4.2, 4.2, zb - 1.0, zb)     # visible part of the plug's metal shell
    env = [("AtomS3R-CAM", atom_body(spec) + grove)]
    env += [(name, box(*dims) + shell if name == "Atom USB-C plug" else box(*dims))
            for name, dims in boxes.items() if name != "AtomS3R-CAM"]
    env.append(("INMP441 mic", cyl_x(0.0, 0.0, -1.0, 2.5, 10.0, n=48).rotate([0, -32, 0])
                .translate([32.5, 0.0, zc + 22.0])))
    env += [(f"frame screw head ({x:.1f},{y:.1f})", cyl_z(x, y, spec.deck_z0 - 2.0, spec.deck_z0, 2.0, n=32))
            for x, y in spec.cam_frame_holes]
    env += [(f"pillar screw head ({x:.1f},{y:.1f})", cyl_z(x, y, spec.deck_z1, spec.deck_z1 + 2.0, 2.0, n=32))
            for x, y in spec.pillars[:2]]
    return env


def assembly_envelopes(spec: RoundHeadSpec) -> list[tuple[str, mf.Manifold]]:
    """ASSEMBLY ENVELOPE TABLE: real-part keep-out volumes used by `verify_assembly` (head-local mm).

    These are assumptions about the purchased parts, not printed geometry. Boxes are
    (x0, x1, y0, y1, z0, z1); cylinders are noted. Change them here if a part differs.
    """
    zc = spec.zc
    boxes = [
        # name                              x0      x1      y0     y1     z0         z1
        ("Pi Zero 2W (component side up)",   -9.5,   20.5,  -31.5,  33.5,  19.6,      26.0),
        ("Pi Zero microSD overhang",           0.0,   12.0,   33.5,  36.0,  22.5,      24.5),
        ("PCA9685 + plugs",                  -17.0,   10.0,  -30.5,  30.5,  31.5,      59.5),
        ("Speaker",                          -33.5,  -18.2,  -22.0,  22.0,  31.5,      62.5),
        ("GPIO Dupont + wires",               14.46,  19.54, -24.4,  26.4,  25.0,      47.0),
        ("MAX98357A amp",                     20.5,   37.0,  -20.5,  -1.5,  29.0,      33.0),
        ("USB-C board + header",             -35.1,  -29.2,   -8.8,   8.8,   7.0,      31.0),
        ("USB-C unused straight pins",       -41.1,  -35.1,   -4.2,   4.2,  24.2,      29.3),
        # Bent-sideways VCC/GND Dupont housings + wires (same boxes as verify_spec)
        ("USB-C VCC Dupont (+Y)",            -37.7,  -35.1,    6.7,  24.3,  24.6,      42.0),
        ("USB-C GND Dupont (-Y)",            -37.7,  -35.1,  -24.3,  -6.7,  24.6,      42.0),
        # P5V04A camera PCB (front face at cam_pcb_x_front); lens cylinder added below
        ("Camera PCB",                        spec.cam_pcb_x_front - 1.2, spec.cam_pcb_x_front,
                                                              -12.5,  12.5,  zc - 14.4, zc + 9.5),
    ]
    if spec.is_atom:
        boxes = [b for b in boxes if b[0] not in ("MAX98357A amp", "Camera PCB")]
    env = [(name, box(*dims)) for name, *dims in boxes]
    # Pi spacers + M2 screw heads: cylinders r 2.5, z 18.9..26.5 at every Pi hole
    env += [(f"Pi spacer+screw ({x:.1f},{y:.1f})", cyl_z(x, y, 18.9, 26.5, 2.5, n=32)) for x, y in spec.pi_holes]
    if spec.is_atom:
        return env + atom_envelopes(spec)
    # Camera lens barrel: cylinder along X, r 3.75, x 42.4 .. 48.2 on the optical axis (y=0, z=zc)
    env.append(("Camera lens", cyl_x(0.0, zc, spec.cam_pcb_x_front, spec.cam_pcb_x_front + 5.8, 3.75, n=48)))
    return env


def verify_atom_mount(spec: RoundHeadSpec, tol: float = 0.05) -> bool:
    """AtomS3R-CAM variant: static fit of the Atom, plugs, cable, amp, mic and holder, plus insertion.

    Every pair that involves a variant part is tested. A pair must not overlap and must keep
    `MIN_GAP`, except the pairs in `rules`, which touch or sit close on purpose.
    """
    MIN_GAP = 0.4
    deck, holder = make_deck(spec), make_atom_mic_frame(spec)
    atom_env = atom_envelopes(spec)
    variant = [("deck", deck), ("holder", holder)] + atom_env
    names = {n for n, _ in variant}
    # Neck servo top as in verify_spec; the rest are the shared envelopes
    others = [("base", make_base(spec)), ("eye_bezel", make_eye_bezel(spec)),
              ("MG90S neck servo top", box(-7.25, 18.25, -6.75, 6.75, 6.5, 10.5))]
    others += [e for e in assembly_envelopes(spec) if e[0] not in names]

    rules: dict[frozenset[str], tuple[float, str]] = {
        frozenset(("deck", "holder")): (0.0, "feet seated on the deck"),
        frozenset(("deck", "base")): (0.0, "deck seated on the pillars"),
        frozenset(("holder", "AtomS3R-CAM")): (0.18, "locating pocket"),
        frozenset(("holder", "INMP441 mic")): (0.0, "mic seated in its cup"),
        frozenset(("holder", "MAX98357A PCB + wires")): (0.0, "amp PCB edge on the foot"),
        frozenset(("MAX98357A PCB + wires", "MAX98357A terminal")): (0.0, "same part"),
        frozenset(("AtomS3R-CAM", "Atom USB-C plug")): (0.0, "plugged in"),
        frozenset(("Atom USB-C plug", "Atom USB cable (front)")): (0.0, "same part"),
        frozenset(("Atom USB cable (front)", "Atom USB cable (under Pi)")): (0.0, "same part"),
        frozenset(("deck", "Pi micro-USB plug")): (0.2, "plug at most 5 mm thick"),
        frozenset(("Pi Zero 2W (component side up)", "Pi micro-USB plug")): (0.0, "plugged in"),
        frozenset(("deck", "GPIO Dupont + wires")): (0.3, "shared slot, same limit as verify_spec"),
        frozenset(("deck", "PCA9685 + plugs")): (-1.0, "shared part, unchanged from picam"),
        frozenset(("deck", "Speaker")): (-1.0, "shared part, unchanged from picam"),
    }
    for n, _ in assembly_envelopes(spec):
        if n.startswith(("Pi spacer", "frame screw", "pillar screw")):
            rules[frozenset(("deck", n))] = (0.0, "screwed to the deck")
        if n.startswith("frame screw"):
            rules[frozenset(("holder", n))] = (0.0, "deck clamped between screw and foot")

    ok = True
    print("  [atom] static fit of the AtomS3R-CAM variant (pairs > 3 mm apart omitted):")
    for i, (an, a) in enumerate(variant):
        for bn, b in variant[i + 1:] + others:
            need, why = rules.get(frozenset((an, bn)), (MIN_GAP, ""))
            v, g = (a ^ b).volume(), a.min_gap(b, 3.0)
            bad = need >= 0.0 and (v > tol or g < need - 1e-3)
            ok &= not bad
            if bad or (g < 3.0 and need >= 0.0):
                print(f"    {'FAIL ' if bad else ''}{an} vs {bn}: overlap {max(v, 0.0):.2f}  gap {g:.2f}"
                      + (f"  [intended: {why}]" if why else ""))

    below = holder ^ box(-60.0, 60.0, -60.0, 60.0, 0.0, spec.deck_z1 - 0.05)
    g = below.min_gap(deck, 3.0)
    ok &= g >= 0.2
    print(f"    {'' if g >= 0.2 else 'FAIL '}holder inside the deck notch: gap {g:.2f}")

    def sweep(label: str, moving: mf.Manifold, d: tuple[float, float, float], dist: float,
              obstacles: list[tuple[str, mf.Manifold]], step: float = 0.5) -> None:
        nonlocal ok
        n = int(math.ceil(dist / step))
        for k in range(n, -1, -1):
            m = moving.translate([c * k * step for c in d])
            for oname, o in obstacles:
                v = (m ^ o).volume()
                if v > tol:
                    ok = False
                    print(f"    FAIL {label}: hits {oname} at {k * step:.1f} mm before the end ({v:.2f} mm^3)")
                    return
        print(f"    {label}: OK, no overlap in {n + 1} poses")

    print("  [atom] assembly steps:")
    env = dict(atom_env)
    atom = env["AtomS3R-CAM"]
    rigid = make_atom_mic_frame(spec, arms=False)
    # Arms opened as rigid links about their roots until the hooks clear the body
    open_arms = []
    for side in (1, -1):
        arm = atom_snap_arm(spec, side)
        length = spec.atom_front_x + spec.atom_fit - spec.atom_back_x
        ang = math.degrees(math.atan(1.05 / length)) * side
        root = [spec.atom_back_x - spec.atom_fit, side * (spec.atom_w / 2 + spec.atom_fit + 0.8), 0.0]
        free = arm ^ box(root[0] + 0.3, 60.0, -30.0, 30.0, 0.0, 60.0)
        opened = free.translate([-c for c in root]).rotate([0, 0, ang]).translate(root)
        open_arms.append(("opened snap arm", opened))
        g = opened.min_gap((rigid + deck) ^ box(root[0] + 2.5, 60.0, -30.0, 30.0, 0.0, 60.0), 3.0)
        print(f"    snap arm {'+Y' if side > 0 else '-Y'}: {g:.2f} mm left to holder/deck when opened")
        if g < 0.1:
            ok = False
            print("    FAIL: snap arm cannot open far enough")
    sweep("Atom into the holder, -X, snap arms opened", atom, (1, 0, 0), 20.0,
          [("holder", rigid), ("deck", deck)] + open_arms)
    held = (atom.translate([1.5, 0.0, 0.0]) ^ holder).volume()
    print(f"    snap arms closed, Atom pushed 1.5 mm forward: blocked by {held:.1f} mm^3 of hook")
    if held < 1.0:
        ok = False
        print("    FAIL: the snap hooks do not retain the Atom")
    sweep("holder onto the deck, -Z", holder, (0, 0, 1), 12.0, [("deck", deck)])
    plug = env["Atom USB-C plug"]
    sweep("USB-C plug into the Atom, +Z (deck not yet on the base)", plug, (0, 0, -1), 15.0,
          [("holder", holder), ("deck", deck)])
    hanging = union([env[n] for n in ("Atom USB-C plug", "Atom USB cable (front)", "Atom USB cable (under Pi)")]
                    + [holder, atom])
    sweep("deck with Atom and cable onto the base, -Z", hanging, (0, 0, 1), 25.0, others[:1] + others[2:3])

    for pname, part in (("deck", deck), ("holder", holder)):
        bodies, wt = len(part.decompose()), tri(part).is_watertight
        ok &= bodies == 1 and wt
        print(f"    {'' if bodies == 1 and wt else 'FAIL '}{pname}: {bodies} body, watertight={wt}")
    print(f"  [atom] {'ALL OK' if ok else 'FAILED'}")
    return ok


def verify_assembly(spec: RoundHeadSpec, halves: tuple[mf.Manifold, mf.Manifold] | None = None,
                    step: float = 0.5, tol: float = 0.05) -> bool:
    """Real-solid fit check of the clamshell dome against the parts it closes over.

    1. Static: every dome-side part (front half + eye ring + eye bezel, rear half) in its final
       position vs base, deck, cam/mic frame and every `assembly_envelopes` entry: overlap volume
       must be <= `tol` mm^3; the minimum gap of each pair is printed.
    2. Motion: the front assembly slides in along -X, the rear half along +X (horizontal, at the
       final height). Every `step` mm from fully clear to seated the moving part must not overlap
       any static part. Checked for both installation orders (the other half already seated).
    Returns True on success, prints every violation and returns False otherwise.
    """
    front, rear = halves if halves is not None else make_dome_halves(spec)
    statics = [
        ("base", make_base(spec)),
        ("deck", make_deck(spec)),
        ("cam_mic_frame", camera_frame_part(spec)[1]),
    ] + assembly_envelopes(spec)
    front_asm = [("dome_front", front), ("eye_ring", make_eye_ring(spec)), ("eye_bezel", make_eye_bezel(spec))]
    rear_asm = [("dome_rear", rear)]
    ok = True

    def bb(m: mf.Manifold) -> tuple[np.ndarray, np.ndarray]:
        b = m.bounding_box()
        return np.array(b[:3]), np.array(b[3:])

    def overlap_vol(a: mf.Manifold, b: mf.Manifold) -> float:
        (a0, a1), (b0, b1) = bb(a), bb(b)
        if np.any(a1 < b0) or np.any(b1 < a0):
            return 0.0
        return (a ^ b).volume()

    # Gaps: the dome halves rest ON the base top face (z = base_split_z) and touch each other at the
    # split plane, so their true gap is 0 by design. For the base a second, "lateral" gap is also
    # printed against the part of the base above the seating face (alignment lip, pillars, USB-C wall).
    # Overlap is always computed against the whole base in the true pose.
    base_above_seat = statics[0][1] ^ box(-100.0, 100.0, -100.0, 100.0, spec.base_split_z + 0.01, 100.0)

    def gaps(m: mf.Manifold, sname: str, s: mf.Manifold, search: float) -> tuple[float, float | None]:
        g = m.min_gap(s, search)
        g_lat = m.min_gap(base_above_seat, search) if sname == "base" else None
        return g, g_lat

    def fmt_gap(g: float, g_lat: float | None, search: float) -> str:
        t = f"{g:5.2f}" if g < search else f">={search:.1f}"
        if g_lat is not None:
            t += f" (lateral {g_lat:.2f})" if g_lat < search else f" (lateral >={search:.1f})"
        return t

    print("  [assembly] static fit, final position (overlap mm^3, min gap mm; pairs > 3 mm apart omitted):")
    for mname, mpart in front_asm + rear_asm:
        others = statics + (front_asm if mpart is rear else rear_asm)
        for sname, spart in others:
            v = overlap_vol(mpart, spart)
            if v > tol:
                ok = False
                print(f"    FAIL {mname} vs {sname}: overlap {v:.2f} mm^3")
                continue
            g, g_lat = gaps(mpart, sname, spart, 3.0)
            if g < 3.0:
                print(f"    {mname:10s} vs {sname:32s} overlap {max(v, 0.0):5.2f}  gap {fmt_gap(g, g_lat, 3.0)}")

    def motion(label: str, moving: list[tuple[str, mf.Manifold]], direction: float,
               obstacles: list[tuple[str, mf.Manifold]]) -> bool:
        lo = min(bb(m)[0][0] for _, m in moving)
        hi = max(bb(m)[1][0] for _, m in moving)
        olo = min(bb(m)[0][0] for _, m in obstacles)
        ohi = max(bb(m)[1][0] for _, m in obstacles)
        # Start fully clear in X (moving parts entirely beyond every obstacle on the approach side)
        d_clear = (ohi - lo) if direction > 0 else (hi - olo)
        n = int(math.ceil((d_clear + 0.5) / step))
        closest: dict[str, tuple[float, float | None, float, float]] = {}  # pair -> (gap, lateral, offset, key gap)
        for k in range(n, -1, -1):
            d = direction * k * step
            for mname, mpart in moving:
                mp = mpart.translate([d, 0.0, 0.0])
                m0, m1 = bb(mp)
                for oname, opart in obstacles:
                    v = overlap_vol(mp, opart)
                    if v > tol:
                        print(f"    FAIL {label}: {mname} hits {oname} at offset {d:+.1f} mm "
                              f"(overlap {v:.2f} mm^3)")
                        return False
                    o0, o1 = bb(opart)
                    if np.any(m1 < o0 - 1.0) or np.any(o1 < m0 - 1.0):
                        continue
                    g, g_lat = gaps(mp, oname, opart, 1.0)
                    key = f"{mname} vs {oname}"
                    eff = g_lat if g_lat is not None else g
                    if key not in closest or eff < closest[key][3]:
                        closest[key] = (g, g_lat, d, eff)
        near = sorted((v[3], key, v) for key, v in closest.items() if v[3] < 1.0)
        print(f"    {label}: OK, no overlap in {n + 1} poses ({step} mm steps, offset "
              f"{direction * n * step:+.1f} -> 0)" + ("" if near else "; nothing within 1.0 mm"))
        for _, key, (g, g_lat, d, _eff) in near:
            print(f"      closest {key:44s} {fmt_gap(g, g_lat, 1.0)} at offset {d:+.1f}")
        return True

    print("  [assembly] installation paths (front slides in along -X, rear along +X):")
    ok &= motion("front first, -X", front_asm, +1.0, statics)
    ok &= motion("rear after front, +X", rear_asm, -1.0, statics + front_asm)
    ok &= motion("rear first, +X", rear_asm, -1.0, statics)
    ok &= motion("front after rear, -X", front_asm, +1.0, statics + rear_asm)
    if spec.is_atom:
        ok &= verify_atom_mount(spec, tol)
    print(f"  [assembly] {'ALL OK' if ok else 'FAILED'}")
    return ok


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("source", nargs="?", help="downloaded Flashduck .zip or .3mf (optional if --stl-dir/--check is used)")
    ap.add_argument("output", nargs="?", help="output .3mf path")
    ap.add_argument("--stl-dir", type=Path, help="export standalone STL files to this directory")
    ap.add_argument("--assembled", type=str, help="export full-robot assembled 3MF for 3D fit/alignment inspection")
    ap.add_argument("--check", action="store_true", help="verify geometry, hole spacing, pin/wire clearances and (with manifold3d) the real-solid dome assembly only")
    ap.add_argument("--diameter", type=float, default=104.0, help="outer sphere diameter in mm (default: 104.0)")
    ap.add_argument("--eye-dia", type=float, default=39.2, help="black mono-eye bezel outer diameter in mm")
    ap.add_argument("--neck-offset-x", type=float, default=-6.7, help="OEM neck X center in original Flashduck head coords (measured: -6.7)")
    ap.add_argument("--neck-shorten", type=float, default=13.0, help="shorten OEM neck straight middle column in mm (0..15, default: 13.0)")
    ap.add_argument("--colors", choices=sorted(COLORS), default="sky-red", help="3MF filament color preset (default: sky-red)")
    ap.add_argument("--printer", choices=["bambu-p1s", "snapmaker-u1"], default="bambu-p1s",
                    help="target slicer/printer profile for 3MF export (default: bambu-p1s)")
    ap.add_argument("--camera", choices=["picam", "atoms3r-cam"], default="picam",
                    help="camera inside the head (default: picam). atoms3r-cam changes the deck and the "
                         "camera/mic frame; --stl-dir then exports only those two parts")
    args = ap.parse_args()

    if not args.check and not args.stl_dir and not (args.source and (args.output or args.assembled)):
        ap.error("Specify --check, --stl-dir <dir>, or <source.zip/.3mf> (<output.3mf> and/or --assembled <asm.3mf>)")

    spec = RoundHeadSpec(
        diameter=args.diameter,
        dome_cut_r=args.diameter * 0.405,
        eye_outer_r=args.eye_dia * 0.5,
        camera=args.camera,
    )
    print(f"RoundHeadSpec: D={spec.diameter:.1f}mm (flat base Ø{spec.dome_cut_r*2:.1f}mm), "
          f"domeH={spec.dome_height:.1f}mm, totH={spec.total_height:.1f}mm, "
          f"eye=Ø{spec.eye_outer_r*2:.1f}mm, colors={args.colors}")
    verify_spec(spec)
    if args.check:
        if mf is None or trimesh is None:
            print("  [assembly] NOTICE: manifold3d/trimesh not installed -> real-solid assembly check SKIPPED "
                  "(pip install trimesh manifold3d numpy)")
        elif not verify_assembly(spec):
            sys.exit("Geometry error: dome assembly check failed (see [assembly] lines above)")
    if args.check and not args.stl_dir and not (args.source and args.output):
        return 0

    _require_cad()
    if args.stl_dir:
        short_neck_hl = None
        if args.source:
            f0 = open_project(args.source)
            short_neck_hl = extract_short_neck_head_local(
                f0["3D/3dmodel.model"].decode("utf-8"),
                f0["Metadata/model_settings.config"].decode("utf-8"),
                neck_offset_x=args.neck_offset_x,
                neck_shorten=args.neck_shorten,
            )
        parts = build_all_parts(spec, short_neck_hl=short_neck_hl)
        if spec.is_atom:
            parts = {k: v for k, v in parts.items() if k in ("round_head_deck", camera_frame_part(spec)[0])}
        export_stls(parts, args.stl_dir)

    if args.source and args.output:
        if args.printer == "snapmaker-u1":
            convert_3mf_snapmaker_u1(args.source, args.output, spec, args.colors,
                                     neck_offset_x=args.neck_offset_x, neck_shorten=args.neck_shorten)
        else:
            convert_3mf(args.source, args.output, spec, args.colors,
                        neck_offset_x=args.neck_offset_x, neck_shorten=args.neck_shorten)

    if args.source and args.assembled:
        export_assembled_3mf(args.source, args.assembled, spec, args.colors,
                             neck_offset_x=args.neck_offset_x, neck_shorten=args.neck_shorten,
                             printer=args.printer)

    return 0


if __name__ == "__main__":
    sys.exit(main())
