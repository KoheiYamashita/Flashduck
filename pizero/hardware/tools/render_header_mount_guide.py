#!/usr/bin/env python3
"""Render a to-scale 2D guide showing how the two pin-header boards mount in the round head.

Subjects:
  (1) Raspberry Pi Zero 2W with a soldered 2x20 GPIO header: hangs under the deck
      COMPONENT SIDE UP so the header + Dupont housings pass up through the deck GPIO slot.
  (2) USB-C breakout with a 2x6 header (2 rows in z): only the two END columns (VCC +Y /
      GND -Y) are bent sideways, then raised ~20 deg (lower row) / ~30 deg (upper row), so 4
      single Dupont housings lie along y behind the speaker. Bending both rows 90 deg up is not
      used (the lower row would hit the upper row). Clearances in CLR were measured against the
      real make_round_head solids.

Output: pizero/hardware/images/round_head_header_mount.png (about 2400 px wide).

Coordinates are head-local mm (+X forward / camera, +Y left, +Z up) and match
`make_round_head.RoundHeadSpec`. Values not in the spec (board, header, Dupont and
speaker sizes) are CAD estimates and are drawn approximately.

Usage:
  python3 render_header_mount_guide.py [-o OUTPUT.png]

Dependencies:
  pip install matplotlib shapely numpy   (+ trimesh manifold3d are optional for make_round_head)
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import sys

import matplotlib

matplotlib.use("Agg")
from matplotlib import font_manager  # noqa: E402
import matplotlib.patches as mpatches  # noqa: E402
from matplotlib.path import Path as MPath  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from shapely.geometry import Point, box as sbox  # noqa: E402
from shapely.ops import unary_union  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
from make_round_head import RoundHeadSpec  # noqa: E402

HERE = Path(__file__).resolve().parent
DEFAULT_OUT = HERE.parent / "images" / "round_head_header_mount.png"

# ---------------------------------------------------------------------------
# Font (Japanese)
# ---------------------------------------------------------------------------

FONT_CANDIDATES = [
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/noto-cjk/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/opentype/noto/NotoSansCJKjp-Regular.otf",
]
FONT_BOLD_CANDIDATES = [
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc",
    "/usr/share/fonts/noto-cjk/NotoSansCJK-Bold.ttc",
]


def setup_font() -> str:
    for p in FONT_CANDIDATES + FONT_BOLD_CANDIDATES:
        if Path(p).exists():
            font_manager.fontManager.addfont(p)
    names = {f.name for f in font_manager.fontManager.ttflist}
    for name in ("Noto Sans CJK JP", "Noto Sans JP", "IPAexGothic", "IPAGothic", "TakaoGothic"):
        if name in names:
            plt.rcParams["font.family"] = name
            plt.rcParams["axes.unicode_minus"] = False
            return name
    sys.exit("日本語フォントが見つからないよ（fc-list :lang=ja で確認してね）")


# ---------------------------------------------------------------------------
# Colours
# ---------------------------------------------------------------------------

C_PI = "#2f9e5b"          # (1) Pi Zero PCB
C_PI_LIGHT = "#bfe6cc"
C_USB = "#7b4fb3"         # (2) USB-C breakout PCB
C_HDR = "#262626"         # pin header plastic
C_PIN = "#c9a227"         # pins (gold)
C_DUP = "#f08c00"         # Dupont housings
C_WIRES = ["#d62828", "#1d4ed8", "#111111", "#e9c46a", "#2a9d8f", "#8338ec"]
C_SHELL = "#d4d8dd"
C_SHELL_EDGE = "#8a9099"
C_DECK = "#f6cfcb"
C_DECK_EDGE = "#c0726a"
C_OTHER = "#e9e9e9"
C_OTHER_EDGE = "#9a9a9a"
C_PCA = "#dfe7f2"
C_PCA_EDGE = "#8496b0"
C_SERVO = "#cfcfcf"
C_BAD = "#e03131"
C_GOOD = "#2b8a3e"
C_TEXT = "#222222"

FS = 12.5        # base label font size (pt) at dpi 150 -> legible at 2400 px wide
FS_SMALL = 11.5
FS_TITLE = 16


# ---------------------------------------------------------------------------
# Geometry (head-local mm). Values from RoundHeadSpec where available.
# ---------------------------------------------------------------------------

# Clearances measured against the real make_round_head solids (manifold3d Manifold.min_gap /
# intersection volume, head-local mm; housings modelled as 2.6 x 2.6 x 14 boxes, wires as Ø1.5).
CLR = {
    "deck_edge": 1.10,      # housings <-> deck rear edge (x = -34.0)
    "spk_plinth": 1.60,     # housings <-> speaker plinth / speaker envelope (x = -33.5)
    "web_lower": 1.15,      # lower housing (20 deg) <-> rear dome nut-boss web top (z = 25.5)
    "shell_lower": 2.74,    # lower housing <-> dome_rear inner wall
    "shell_upper": 3.94,    # upper housing (30 deg) <-> dome_rear inner wall
    "pins_shell": 6.09,     # 8 unused straight pins <-> dome_rear inner wall
    "pins_base": 4.10,      # 8 unused straight pins <-> base
    "web_flat": -25.1,      # (rejected) lower housing horizontal: overlaps the web by 25 mm^3
}


class Geo:
    def __init__(self, spec: RoundHeadSpec) -> None:
        self.spec = spec
        s = spec
        self.zc, self.R, self.r_in = s.zc, s.R, s.r_in
        self.floor0 = s.dome_cut_z                      # 6.0  flat bottom
        self.floor1 = s.dome_cut_z + 3.0                # 9.0  floor top (bowl cavity starts here)
        self.deck0, self.deck1 = s.deck_z0, s.deck_z1   # 26.5 / 29.0
        self.slot = s.gpio_slot                         # (13.8, 19.9, -25.0, 27.0)
        self.r_at_deck = math.sqrt(s.r_in ** 2 - (s.deck_z1 - s.zc) ** 2) - 1.5
        # deck cut-outs (x0, x1, y0, y1, corner r) -- same as make_deck()
        gx0, gx1, gy0, gy1 = s.gpio_slot
        self.deck_cuts = [
            (gx0, gx1, gy0, gy1, s.gpio_slot_r),
            (-11.0, 1.5, -18.0, 18.0, 2.5),      # centre servo cable window
            (37.2, 44.0, -13.6, 13.6, 0.8),      # front camera notch
            (-44.0, -28.0, -10.5, 10.5, 2.0),    # rear USB-C notch
        ]
        # floor openings at y = 0 (servo slot + wire pass, USB plug hole)
        wx0, wx1, _, _ = s.wire_pass
        self.floor_holes_y0 = [(-15.8, max(18.8, wx1)), (-38.0, -31.0)]

        # Pi Zero 2W (hangs under deck on 4 mm spacers)
        px = [p[0] for p in s.pi_holes]
        py = [p[1] for p in s.pi_holes]
        self.pi_cx, self.pi_cy = (min(px) + max(px)) / 2, (min(py) + max(py)) / 2   # 5.5, 1.0
        self.pi_x0, self.pi_x1 = self.pi_cx - 15.0, self.pi_cx + 15.0
        self.pi_y0, self.pi_y1 = self.pi_cy - 32.5, self.pi_cy + 32.5
        self.spacer_h = 4.0
        self.pi_top = self.deck0 - self.spacer_h          # 22.5 PCB face toward the deck
        self.pi_t = 1.4
        self.pi_hole_x = sorted(set(px))                  # -6.0, 17.0
        self.spacer_r = 2.75
        # GPIO 2x20 header
        self.hdr_cx = 17.0
        self.hdr_x0, self.hdr_x1 = self.hdr_cx - 2.54, self.hdr_cx + 2.54
        self.hdr_y0, self.hdr_y1 = self.pi_cy - 25.4, self.pi_cy + 25.4
        self.hdr_body_h = 2.54
        self.pin_top = 31.0
        self.dup_h = 14.0
        # PCA9685
        self.pca_cx = sum(p[0] for p in s.pca_holes) / 4
        self.pca_x0, self.pca_x1 = self.pca_cx - 12.5, self.pca_cx + 12.5
        self.pca_y0, self.pca_y1 = -30.5, 30.5
        self.pca_z0 = self.deck1 + 3.0
        self.pca_t = 1.6
        self.pca_top = 59.0
        # speaker
        self.spk = (-33.5, -18.2, -22.0, 22.0, 31.5, 62.5)
        # amp
        self.amp = (20.5, 37.0, -20.5, -1.5, self.deck1, 33.0)
        # neck servo top (context only)
        self.servo = (-7.0, 18.0, -6.7, 6.7, 10.5)
        # USB-C breakout
        self.usb_wall = (-31.0, -29.2, -10.5, 10.5, s.dome_cut_z + 2.0, s.deck_z0 - 1.0)
        self.usb_pcb = (-32.6, -31.0, -8.8, 8.8, 9.0, 30.5)
        self.usb_rcpt = (-35.8, -32.6, -4.5, 4.5, 9.0, 16.3)
        self.usb_hole = (-38.0, -31.0, -6.7, 6.7)
        # 2x6 header on the rear face near the top: 2 rows stacked in z, 6 columns along y.
        # Both rows: VCC in the +Y end column, GND in the -Y end column; middle 4 columns unused.
        self.usb_rows_z = (25.46, 28.0)                  # lower / upper row centre
        self.usb_hdr_z = 28.0                            # (upper row; kept for the "before" sketch)
        self.usb_hdr_body = (-35.1, -32.6)
        self.usb_hdr_zr = (24.19, 29.27)                 # header plastic z range (2 rows)
        self.usb_hdr_y = 7.62
        self.usb_pin_end = -41.1                         # straight pin tip
        self.usb_bend_x = -36.4
        self.usb_pin_ys = [-6.35 + 2.54 * i for i in range(6)]
        self.usb_end_y = 6.35                            # VCC column y=+6.35, GND column y=-6.35
        # Verified arrangement (make_round_head solids): end-column pins bent sideways at x=-36.4,
        # then raised in the Y-Z plane -- lower row ~20 deg, upper row ~30 deg (fan) so the 2 housings
        # never touch and the lower one clears the rear dome nut-boss web (top z=25.5).
        self.usb_row_deg = {25.46: 20.0, 28.0: 30.0}
        self.usb_dup_x = (-37.7, -35.1)
        self.usb_dup_u = (1.25, 15.25)                   # housing span along the pin, from the bend
        self.usb_dup_w = 2.6
        # rear dome M2 nut-boss webs (dome_rear), top z = deck_z0 - 1
        self.web_top = s.deck_z0 - 1.0
        self.web_z0 = s.base_split_z
        webs = []
        for x, y in s.shell_screws:
            if x > -10.0:
                continue
            a = math.atan2(y, x)
            ox, oy = 50.5 * math.cos(a), 50.5 * math.sin(a)
            fp = unary_union([Point(x, y).buffer(4.4), Point(ox, oy).buffer(4.4),
                              Point(ox + 8.0, oy).buffer(2.0)]).convex_hull
            webs.append(fp.intersection(Point(0, 0).buffer(s.R - 0.5, quad_segs=96))
                        .intersection(sbox(-100, -100, -11.0, 100)))
        self.web_fp = webs                                # XY footprints (2)
        self.rear_screws = [p for p in s.shell_screws if p[0] < -10.0]

    def rear_cav_r(self, x: float) -> float:
        """Radius (about the y=0, z=zc axis) of dome_rear's conical rear cavity at x (x <= -27)."""
        s = self.spec
        r27 = math.sqrt(s.r_in ** 2 - 27.0 ** 2)
        return 11.6 + (r27 - 11.6) * (x + s.r_in) / (s.r_in - 27.0)

    def usb_housing(self, sign: int, zr: float) -> np.ndarray:
        """(y, z) corners of one Dupont housing seen along X (sign +1: VCC/+Y, -1: GND/-Y)."""
        th = math.radians(self.usb_row_deg[zr])
        u0, u1 = self.usb_dup_u
        w = self.usb_dup_w / 2
        pts = []
        for u, v in ((u0, -w), (u1, -w), (u1, w), (u0, w)):
            yy = self.usb_end_y + u * math.cos(th) - v * math.sin(th)
            zz = zr + u * math.sin(th) + v * math.cos(th)
            pts.append((sign * yy, zz))
        return np.array(pts)

    def usb_wire(self, sign: int, zr: float) -> np.ndarray:
        """(y, z) wire route from a housing end: up and inward behind the speaker, then over it."""
        th = math.radians(self.usb_row_deg[zr])
        c, sn = math.cos(th), math.sin(th)
        u1 = self.usb_dup_u[1]
        e = np.array([self.usb_end_y + u1 * c, zr + u1 * sn])
        off = 0.0 if zr > 26 else 1.4
        ctrl = np.array([e, e + 3.0 * np.array([c, sn]), (17.0 + off, 42.0), (10.0 + off, 52.0),
                         (4.0 + off * 0.6, 59.0), (3.0 + off * 0.4, 63.5), (2.0 + off * 0.4, 65.5)])
        d = np.r_[0, np.cumsum(np.hypot(*np.diff(ctrl, axis=0).T))]
        t = np.linspace(0, d[-1], 120)
        yy, zz = np.interp(t, d, ctrl[:, 0]), np.interp(t, d, ctrl[:, 1])
        k = 6
        yy = np.convolve(np.r_[[yy[0]] * k, yy, [yy[-1]] * k], np.ones(2 * k + 1) / (2 * k + 1), mode="valid")
        zz = np.convolve(np.r_[[zz[0]] * k, zz, [zz[-1]] * k], np.ones(2 * k + 1) / (2 * k + 1), mode="valid")
        return np.c_[sign * yy, zz]



    def shell_r_in_at(self, z: float) -> float:
        return math.sqrt(max(self.r_in ** 2 - (z - self.zc) ** 2, 0.0))

    def shell_r_out_at(self, z: float) -> float:
        return math.sqrt(max(self.R ** 2 - (z - self.zc) ** 2, 0.0))


# ---------------------------------------------------------------------------
# Drawing helpers
# ---------------------------------------------------------------------------

def rect(ax, x0, x1, y0, y1, fc, ec="#555555", lw=1.0, z=2, ls="-", alpha=1.0, hatch=None):
    p = mpatches.Rectangle((x0, y0), x1 - x0, y1 - y0, facecolor=fc, edgecolor=ec, lw=lw,
                           zorder=z, linestyle=ls, alpha=alpha, hatch=hatch)
    ax.add_patch(p)
    return p


def shp_patch(ax, geom, fc, ec, lw=1.0, z=1, ls="-", alpha=1.0, hatch=None, tf=None):
    """Add a shapely (Multi)Polygon (with holes) as a PathPatch. tf maps (x, y) -> (u, v)."""
    geoms = getattr(geom, "geoms", [geom])
    for g in geoms:
        verts, codes = [], []
        for ring in [g.exterior] + list(g.interiors):
            pts = np.asarray(ring.coords)
            if tf is not None:
                pts = np.array([tf(x, y) for x, y in pts])
            verts.extend(pts.tolist())
            codes.extend([MPath.MOVETO] + [MPath.LINETO] * (len(pts) - 2) + [MPath.CLOSEPOLY])
        ax.add_patch(mpatches.PathPatch(MPath(verts, codes), facecolor=fc, edgecolor=ec, lw=lw,
                                        zorder=z, linestyle=ls, alpha=alpha, hatch=hatch))


def rrect_shp(x0, x1, y0, y1, r):
    r = min(r, (x1 - x0) / 2 - 1e-3, (y1 - y0) / 2 - 1e-3)
    return sbox(x0 + r, y0 + r, x1 - r, y1 - r).buffer(r, quad_segs=12)


def label(ax, text, xy, xytext, fs=FS, color=C_TEXT, ha="left", va="center", weight="normal",
          lc="#444444", box=True, z=20, arrow="-"):
    bbox = dict(boxstyle="round,pad=0.25", fc="white", ec="none", alpha=0.9) if box else None
    if xy is None:
        ax.text(*xytext, text, fontsize=fs, color=color, ha=ha, va=va, weight=weight, zorder=z, bbox=bbox)
        return
    ax.annotate(text, xy=xy, xytext=xytext, fontsize=fs, color=color, ha=ha, va=va, weight=weight,
                zorder=z, bbox=bbox,
                arrowprops=dict(arrowstyle=arrow, color=lc, lw=1.1, shrinkA=2, shrinkB=1)
                if xy is not None else None)


def text(ax, x, y, s, fs=FS, color=C_TEXT, ha="center", va="center", weight="normal", box=False, z=20,
         rot=0):
    bbox = dict(boxstyle="round,pad=0.25", fc="white", ec="none", alpha=0.9) if box else None
    ax.text(x, y, s, fontsize=fs, color=color, ha=ha, va=va, weight=weight, zorder=z, bbox=bbox,
            rotation=rot)


def dim(ax, p0, p1, s, off=(0, 0), fs=FS_SMALL, color="#1c5bb8", ha="center", va="center", z=22,
        text_xy=None):
    """Two-headed dimension arrow from p0 to p1 with text."""
    ax.annotate("", xy=p1, xytext=p0, zorder=z,
                arrowprops=dict(arrowstyle="<|-|>", color=color, lw=1.3, shrinkA=0, shrinkB=0,
                                mutation_scale=10))
    if text_xy is None:
        text_xy = ((p0[0] + p1[0]) / 2 + off[0], (p0[1] + p1[1]) / 2 + off[1])
    ax.text(*text_xy, s, fontsize=fs, color=color, ha=ha, va=va, zorder=z,
            bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="none", alpha=0.9))


def badge(ax, x, y, s, color, fs=18, z=30):
    ax.text(x, y, s, fontsize=fs, color="white", ha="center", va="center", weight="bold", zorder=z,
            bbox=dict(boxstyle="circle,pad=0.18", fc=color, ec="white", lw=1.5))


def scalebar(ax, x, y, length=10.0, fs=FS_SMALL):
    ax.plot([x, x + length], [y, y], color="#333333", lw=2.5, solid_capstyle="butt", zorder=25)
    for xx in (x, x + length):
        ax.plot([xx, xx], [y - 0.8, y + 0.8], color="#333333", lw=1.5, zorder=25)
    ax.text(x + length / 2, y + 1.3, f"{length:g} mm", fontsize=fs, ha="center", va="bottom", zorder=25)


def hide_ticks(ax, edge=None, lw=3.0):
    ax.set_xticks([])
    ax.set_yticks([])
    for sp in ax.spines.values():
        if edge is None:
            sp.set_visible(False)
        else:
            sp.set_edgecolor(edge)
            sp.set_linewidth(lw)


def collision(ax, x0, x1, y0, y1, z=15):
    rect(ax, x0, x1, y0, y1, fc="none", ec=C_BAD, lw=2.0, z=z, hatch="xxxx")
    plt.rcParams["hatch.color"] = C_BAD


# ---------------------------------------------------------------------------
# Side-section (X-Z) building blocks
# ---------------------------------------------------------------------------

def draw_shell_xz(ax, g: Geo, z=1):
    outer = Point(0, g.zc).buffer(g.R, quad_segs=128).intersection(sbox(-100, g.floor0, 100, 200))
    inner = Point(0, g.zc).buffer(g.r_in, quad_segs=128).intersection(sbox(-100, g.floor1, 100, 200))
    shell = outer.difference(inner)
    for hx0, hx1 in g.floor_holes_y0:
        shell = shell.difference(sbox(hx0, g.floor0 - 1, hx1, g.floor1 + 0.01))
    shp_patch(ax, shell, C_SHELL, C_SHELL_EDGE, lw=1.0, z=z)


def deck_segments_y0(g: Geo):
    """Deck x-extent at y = 0, minus cut-outs."""
    x_lo = max(-34.0, -g.r_at_deck)
    x_hi = min(40.0, g.r_at_deck)
    cuts = sorted((c[0], c[1]) for c in g.deck_cuts if c[2] <= 0.0 <= c[3])
    segs, cur = [], x_lo
    for c0, c1 in cuts:
        if c1 <= cur:
            continue
        if c0 > cur:
            segs.append((cur, min(c0, x_hi)))
        cur = max(cur, c1)
    if cur < x_hi:
        segs.append((cur, x_hi))
    return [s for s in segs if s[1] - s[0] > 0.1]


def draw_deck_xz(ax, g: Geo, z=3, pca_standoffs=True):
    for x0, x1 in deck_segments_y0(g):
        rect(ax, x0, x1, g.deck0, g.deck1, C_DECK, C_DECK_EDGE, lw=1.0, z=z)
    # speaker front stop (on deck, full section at y=0)
    rect(ax, -18.2, -16.8, g.deck1, g.deck1 + 8.5, C_DECK, C_DECK_EDGE, lw=0.8, z=z)
    # amp locating rib at the slot's +X edge
    gx1 = g.slot[1]
    rect(ax, gx1, gx1 + 0.6, g.deck1, g.deck1 + 3.0, C_DECK, C_DECK_EDGE, lw=0.8, z=z)
    if pca_standoffs:   # PCA standoffs sit at y=+/-28 (behind the cut) -> dashed
        for x in sorted({p[0] for p in g.spec.pca_holes}):
            rect(ax, x - 2.75, x + 2.75, g.deck1, g.pca_z0, C_DECK, C_DECK_EDGE, lw=0.8, z=z - 0.5,
                 ls="--", alpha=0.7)


def draw_servo_xz(ax, g: Geo, z_bottom=-3.0, z=2):
    x0, x1, _, _, ztop = g.servo
    rect(ax, x0, x1, z_bottom, ztop, C_SERVO, "#8f8f8f", lw=1.0, z=z)


def draw_pca_xz(ax, g: Geo, z=4, label_it=False):
    rect(ax, g.pca_x0, g.pca_x1, g.pca_z0, g.pca_z0 + g.pca_t, C_PCA, C_PCA_EDGE, lw=1.2, z=z)
    rect(ax, g.pca_x0 + 0.5, g.pca_x1 - 0.5, g.pca_z0 + g.pca_t, g.pca_top, C_PCA, C_PCA_EDGE, lw=0.8,
         z=z - 0.2, ls="--", alpha=0.45)


def draw_speaker_xz(ax, g: Geo, z=4):
    x0, x1, _, _, z0, z1 = g.spk
    rect(ax, x0, x1, z0, z1, C_OTHER, C_OTHER_EDGE, lw=1.2, z=z)


def draw_amp_xz(ax, g: Geo, z=4):
    x0, x1, _, _, z0, z1 = g.amp
    rect(ax, x0, x1, z0, z1, "#f3e3ef", "#b48aa8", lw=1.0, z=z)


def draw_spacers_xz(ax, g: Geo, z=4.5):
    for x in g.pi_hole_x:
        rect(ax, x - g.spacer_r, x + g.spacer_r, g.pi_top, g.deck0, "#c4c4c4", "#555555", lw=1.0, z=z,
             ls="--")


def draw_wires_up(ax, xs, z0, z1, bend_dx=-6.0, z=9, lw=2.0):
    for i, x in enumerate(xs):
        t = np.linspace(0, 1, 30)
        xx = x + bend_dx * t ** 2
        zz = z0 + (z1 - z0) * t
        ax.plot(xx, zz, color=C_WIRES[i % len(C_WIRES)], lw=lw, zorder=z, solid_capstyle="round")


def draw_pi_after_xz(ax, g: Geo, z=6, wires=True, pins_hidden=True, wire_dx=-5.0):
    """Pi component side UP, header up through the slot, Dupont dropped into slot."""
    t0, t1 = g.pi_top - g.pi_t, g.pi_top
    rect(ax, g.pi_x0, g.pi_x1, t0, t1, C_PI, "#1b6b3c", lw=1.2, z=z)
    # SoC / RAM on component side (up)
    rect(ax, -1.0, 11.0, t1, t1 + 1.2, "#3b3b3b", "#222222", lw=0.6, z=z)
    # solder stubs (down)
    for x in (g.hdr_cx - 1.27, g.hdr_cx + 1.27):
        rect(ax, x - 0.32, x + 0.32, t0 - 1.5, t0, C_PIN, "#8a6d10", lw=0.4, z=z)
    hb0, hb1 = t1, t1 + g.hdr_body_h
    rect(ax, g.hdr_x0, g.hdr_x1, hb0, hb1, C_HDR, "#000000", lw=0.8, z=z + 0.5)
    d0, d1 = hb1, hb1 + g.dup_h
    rect(ax, g.hdr_x0, g.hdr_x1, d0, d1, C_DUP, "#a85d00", lw=1.2, z=z + 1)
    ax.plot([g.hdr_cx, g.hdr_cx], [d0, d1], color="#a85d00", lw=0.8, zorder=z + 1.1)
    if pins_hidden:
        for x in (g.hdr_cx - 1.27, g.hdr_cx + 1.27):
            ax.plot([x, x], [hb1, g.pin_top], color="#5c4a08", lw=1.0, ls=(0, (2, 1.5)), zorder=z + 1.2)
    if wires:
        draw_wires_up(ax, [g.hdr_cx - 1.27, g.hdr_cx + 1.27], d1, d1 + 7.0, bend_dx=wire_dx, z=z + 0.8)


def draw_pi_before_xz(ax, g: Geo, z=6):
    """Pi component side DOWN, header pointing down (the current, wrong state)."""
    t0, t1 = g.pi_top - g.pi_t, g.pi_top
    rect(ax, g.pi_x0, g.pi_x1, t0, t1, C_PI, "#1b6b3c", lw=1.2, z=z)
    rect(ax, -1.0, 11.0, t0 - 1.2, t0, "#3b3b3b", "#222222", lw=0.6, z=z)
    for x in (g.hdr_cx - 1.27, g.hdr_cx + 1.27):
        rect(ax, x - 0.32, x + 0.32, t1, t1 + 1.5, C_PIN, "#8a6d10", lw=0.4, z=z)
    hb1, hb0 = t0, t0 - g.hdr_body_h            # 21.1 .. 18.56
    rect(ax, g.hdr_x0, g.hdr_x1, hb0, hb1, C_HDR, "#000000", lw=0.8, z=z + 0.5)
    pin_tip = hb0 - 6.0                          # ~12.6
    d0, d1 = hb0, hb0 - g.dup_h                  # 18.56 .. 4.56
    rect(ax, g.hdr_x0, g.hdr_x1, d1, d0, C_DUP, "#a85d00", lw=1.2, z=z + 1, alpha=0.85)
    ax.plot([g.hdr_cx, g.hdr_cx], [d1, d0], color="#a85d00", lw=0.8, zorder=z + 1.1)
    for x in (g.hdr_cx - 1.27, g.hdr_cx + 1.27):
        ax.plot([x, x], [hb0, pin_tip], color="#5c4a08", lw=1.0, ls=(0, (2, 1.5)), zorder=z + 1.2)
    return pin_tip, d1


def draw_usb_common_xz(ax, g: Geo, z=6):
    wx0, wx1, _, _, wz0, wz1 = g.usb_wall
    rect(ax, wx0, wx1, wz0, wz1, C_SHELL, C_SHELL_EDGE, lw=1.0, z=z - 1)
    x0, x1, _, _, z0, z1 = g.usb_pcb
    rect(ax, x0, x1, z0, z1, C_USB, "#4b2d75", lw=1.2, z=z)
    rx0, rx1, _, _, rz0, rz1 = g.usb_rcpt
    rect(ax, rx0, rx1, rz0, rz1, "#b8bcc2", "#5f6670", lw=1.2, z=z + 0.5)
    # receptacle opening (bottom)
    ax.plot([rx0 + 0.6, rx1 - 0.6], [rz0 + 0.4, rz0 + 0.4], color="#222222", lw=2.0, zorder=z + 0.6)
    hx0, hx1 = g.usb_hdr_body
    rect(ax, hx0, hx1, *g.usb_hdr_zr, C_HDR, "#000000", lw=0.8, z=z + 0.5)


def draw_usb_after_xz(ax, g: Geo, z=6, wires=True, wire_end=None):
    """Side view (X-Z): middle pins straight; the 4 sideways Dupont housings lie at |y| > 6.8 (off the
    y = 0 section), so they are drawn as their dashed side projection."""
    draw_usb_common_xz(ax, g, z)
    hx0 = g.usb_hdr_body[0]
    for zr in g.usb_rows_z:
        ax.plot([hx0, g.usb_pin_end], [zr, zr], color=C_PIN, lw=2.2, zorder=z + 1, solid_capstyle="butt")
    dx0, dx1 = g.usb_dup_x
    tops = []
    for zr in g.usb_rows_z:
        pts = g.usb_housing(1, zr)
        rect(ax, dx0, dx1, pts[:, 1].min(), pts[:, 1].max(), C_DUP, "#a85d00", lw=1.1, z=z + 1.5, ls="--",
             alpha=0.55)
        tops.append(pts[:, 1].max())
    if wires:
        zt = wire_end if wire_end is not None else 66.0
        for i, zr in enumerate(g.usb_rows_z):
            w = g.usb_wire(1, zr)
            zz = w[:, 1]
            xx = np.where(zz < 58.0, g.usb_bend_x, g.usb_bend_x + (zz - 58.0) / (zz.max() - 58.0) * 4.0)
            xx = xx + (i - 0.5) * 0.9
            wc = ("#d62828", "#111111")[i]     # side projection: VCC (+Y) and GND (-Y) wires overlap
            ax.plot(xx, zz, color=wc, lw=2.0, zorder=z + 1.4)
            t = np.linspace(0, 1, 30)
            ax.plot(xx[-1] + (-20.0 - xx[-1]) * t, zz[-1] + (zt - zz[-1]) * t ** 2, color=wc, lw=2.0,
                    zorder=z + 1.4)
    return tops


def draw_usb_before_xz(ax, g: Geo, z=6):
    draw_usb_common_xz(ax, g, z)
    hx0 = g.usb_hdr_body[0]
    pin_end = hx0 - 6.0
    dup_end = pin_end - g.dup_h
    for k, zz in enumerate(g.usb_rows_z):
        ax.plot([hx0, pin_end], [zz, zz], color=C_PIN, lw=2.2, zorder=z + 1, solid_capstyle="butt")
        rect(ax, dup_end, pin_end, zz - 1.25, zz + 1.25, C_DUP, "#a85d00", lw=1.0, z=z + 1.5, alpha=0.9)
        ax.plot([dup_end - 4.0, dup_end], [zz, zz], color=C_WIRES[k], lw=2.0, zorder=z + 1.4)
    return pin_end, dup_end


def poly(ax, pts, fc, ec, lw=1.0, z=2, ls="-", alpha=1.0, tf=None, hatch=None):
    pts = np.asarray(pts, float)
    if tf is not None:
        pts = np.array([tf(a, b) for a, b in pts])
    ax.add_patch(mpatches.Polygon(pts, closed=True, facecolor=fc, edgecolor=ec, lw=lw, zorder=z, linestyle=ls,
                                  alpha=alpha, hatch=hatch))


def box_xy(x0, x1, y0, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def draw_usb_top(ax, g: Geo, tf, lw_scale=1.0, wires=True, z=8):
    """USB-C board seen from above (X-Y), drawn through tf(x, y) -> (u, v)."""
    def line(xs, ys, **kw):
        uv = np.array([tf(a, b) for a, b in zip(xs, ys)])
        ax.plot(uv[:, 0], uv[:, 1], **kw)
    x0, x1, y0, y1, _, _ = g.usb_pcb
    poly(ax, box_xy(x0, x1, y0, y1), C_USB, "#4b2d75", lw=1.0 * lw_scale, z=z, tf=tf)
    hx0, hx1 = g.usb_hdr_body
    poly(ax, box_xy(hx0, hx1, -g.usb_hdr_y, g.usb_hdr_y), C_HDR, "#000000", lw=0.8 * lw_scale, z=z, tf=tf)
    for yy in g.usb_pin_ys[1:-1]:                       # 4 unused middle columns, straight
        line([hx0, g.usb_pin_end], [yy, yy], color=C_PIN, lw=2.0 * lw_scale, zorder=z + 0.5,
             solid_capstyle="butt")
    dx0, dx1 = g.usb_dup_x
    for sign in (1, -1):
        for zr in g.usb_rows_z:                           # lower row first, upper (30 deg) on top
            hy = g.usb_housing(sign, zr)[:, 0]
            th = math.radians(g.usb_row_deg[zr])
            ys = sign * (g.usb_end_y + g.usb_dup_u[0] * math.cos(th))
            line([hx0, g.usb_bend_x, g.usb_bend_x], [sign * g.usb_end_y, sign * g.usb_end_y, ys], color=C_PIN,
                 lw=2.0 * lw_scale, zorder=z + 0.5)
            poly(ax, box_xy(dx0, dx1, hy.min(), hy.max()), C_DUP, "#a85d00", lw=1.0 * lw_scale, z=z + 1,
                 tf=tf, alpha=0.9)
        if wires:
            for i, zr in enumerate(g.usb_rows_z):
                w = g.usb_wire(sign, zr)
                xx = np.where(w[:, 1] < 58.0, g.usb_bend_x, g.usb_bend_x + (w[:, 1] - 58.0) / (w[:, 1].max() - 58.0) * 4.0)
                xx = xx + (i - 0.5) * 0.9
                yy = w[:, 0]
                line(list(xx) + [-20.0], list(yy) + [yy[-1]], color="#d62828" if sign > 0 else "#111111",
                     lw=1.8 * lw_scale, zorder=z + 0.8)


# ---------------------------------------------------------------------------
# Panels
# ---------------------------------------------------------------------------

def panel_a(ax, g: Geo):
    ax.set_title("A　全体の断面（y = 0 で切って横から見た図・前 → 右）", loc="left", fontsize=FS_TITLE,
                 weight="bold", pad=8)
    draw_shell_xz(ax, g)
    draw_servo_xz(ax, g, z_bottom=-4.0)
    draw_deck_xz(ax, g)
    draw_pca_xz(ax, g)
    draw_speaker_xz(ax, g)
    draw_amp_xz(ax, g)
    draw_spacers_xz(ax, g)
    draw_pi_after_xz(ax, g, wires=True)
    draw_usb_after_xz(ax, g, wires=True, wire_end=67.0)
    # camera PCB (context)
    rect(ax, g.spec.cam_pcb_x_front - 1.6, g.spec.cam_pcb_x_front, g.zc - 2.5 - 12.0, g.zc - 2.5 + 12.0,
         C_OTHER, C_OTHER_EDGE, lw=1.0, z=4)

    # labels (muted parts)
    a45 = math.radians(135)
    label(ax, "頭のシェル", (g.R * math.cos(a45) + 1.0, g.zc + g.R * math.sin(a45) - 1.0), (-66, 94),
          fs=FS_SMALL)
    label(ax, "底板", (-40.0, 7.5), (-66, 3.0), fs=FS_SMALL)
    label(ax, "棚（デッキ）", (30.0, 27.7), (54, 14.0), fs=FS_SMALL)
    label(ax, "アンプ", (35.0, 31.5), (54, 24.0), fs=FS_SMALL)
    label(ax, "カメラ", (g.spec.cam_pcb_x_front - 0.8, g.zc + 8), (54, 60), fs=FS_SMALL)
    label(ax, "ネックサーボ（参考）", (12.0, 3.0), (24, -3.0), fs=FS_SMALL)
    x0, x1, _, _, z0, z1 = g.spk
    text(ax, (x0 + x1) / 2, (z0 + z1) / 2, "スピーカー", fs=FS_SMALL, rot=90, color="#555555")
    text(ax, g.pca_cx, 47.0, "PCA9685\n＋ヘッダ\n／プラグ", fs=FS_SMALL, color="#4a5d7a")
    # subjects
    label(ax, "Pi Zero 2W\n（部品面を上）", (-8.5, g.pi_top - 0.7), (-27, 16.5), fs=FS_SMALL, color=C_PI,
          weight="bold", lc=C_PI)
    label(ax, "USB-C 基板", (-31.8, 20.0), (-66, 34), fs=FS, color=C_USB, weight="bold", lc=C_USB)
    badge(ax, g.hdr_cx + 9.0, 44.0, "①", C_PI)
    badge(ax, -45.0, 52.0, "②", C_USB)
    ax.plot([g.hdr_cx + 6.9, g.hdr_cx + 2.8], [42.5, 38.5], color=C_PI, lw=1.5, zorder=29)
    ax.plot([-43.3, -38.0], [49.7, 36.5], color=C_USB, lw=1.5, zorder=29)
    label(ax, "Dupont×4 は横向き\n（±Y 側の奥・点線、D 参照）", (-37.7, 30.5), (-66, 22.5), fs=FS_SMALL,
          color="#a85d00", lc="#a85d00")
    scalebar(ax, 54, 88)
    ax.set_xlim(-67, 72)
    ax.set_ylim(-6, 98)
    ax.set_aspect("equal")
    hide_ticks(ax)


def panel_b(ax, g: Geo):
    ax.set_title("B　棚を上から見た図（前 → 上）", loc="left", fontsize=FS_TITLE, weight="bold", pad=8)

    def tf(x, y):
        return (-y, x)

    # shell inner circle at deck height (context)
    ax.add_patch(mpatches.Circle((0, 0), g.shell_r_in_at(g.deck1), fc="none", ec=C_SHELL_EDGE, lw=1.2,
                                 ls="--", zorder=1))
    deck = rrect_shp(-34.0, 40.0, -37.0, 37.0, 6.0).intersection(Point(0, 0).buffer(g.r_at_deck, quad_segs=96))
    for x0, x1, y0, y1, r in g.deck_cuts:
        deck = deck.difference(rrect_shp(x0, x1, y0, y1, r))
    for x, y in g.spec.pi_holes + g.spec.pillars:
        deck = deck.difference(Point(x, y).buffer(1.2))
    shp_patch(ax, deck, C_DECK, C_DECK_EDGE, lw=1.2, z=2, tf=tf)

    # Pi beneath (dashed)
    rect(ax, -g.pi_y1, -g.pi_y0, g.pi_x0, g.pi_x1, C_PI_LIGHT, C_PI, lw=2.0, z=3, ls="--", alpha=0.45)
    rect(ax, -g.pi_y1, -g.pi_y0, g.pi_x0, g.pi_x1, "none", C_PI, lw=2.0, z=7, ls="--")
    # microSD (+Y end) and CSI (-Y end), drawn dashed under the deck
    rect(ax, -(g.pi_y1 + 2.0), -(g.pi_y1 - 12.0), g.pi_cx - 6.0, g.pi_cx + 6.0, "#a9a9a9", "#555555", lw=1.0,
         z=7, ls="--", alpha=0.9)
    rect(ax, -(g.pi_y0 + 4.0), -g.pi_y0, g.pi_cx - 8.5, g.pi_cx + 8.5, "#efe3c0", "#8a6d10", lw=1.0, z=7,
         ls="--", alpha=0.95)
    # PCA9685
    rect(ax, -g.pca_y1, -g.pca_y0, g.pca_x0, g.pca_x1, C_PCA, C_PCA_EDGE, lw=1.4, z=4, alpha=0.8)
    # speaker, amp
    x0, x1, y0, y1, _, _ = g.spk
    rect(ax, -y1, -y0, x0, x1, C_OTHER, C_OTHER_EDGE, lw=1.4, z=4)
    x0, x1, y0, y1, _, _ = g.amp
    rect(ax, -y1, -y0, x0, x1, "#f3e3ef", "#b48aa8", lw=1.2, z=4)
    # GPIO header + Dupont in slot (seen from above: Dupont tops)
    rect(ax, -g.hdr_y1, -g.hdr_y0, g.hdr_x0, g.hdr_x1, C_DUP, "#a85d00", lw=1.2, z=8)
    ax.plot([-g.hdr_y1, -g.hdr_y0], [g.hdr_cx, g.hdr_cx], color="#a85d00", lw=0.8, zorder=8.1)
    # USB-C board + header + 4 sideways Dupont housings (lying along y behind the speaker)
    draw_usb_top(ax, g, tf=lambda x, y: (-y, x), lw_scale=0.8)

    # camera ribbon route (CSI at -Y end -> front notch), under the deck
    route = np.array([(g.pi_cx, g.pi_y0 - 1.0), (g.pi_cx + 8, g.pi_y0 - 4.5), (30.0, -33.5), (37.0, -26.0),
                      (40.5, -13.0)])
    t = np.linspace(0, 1, 80)
    # smooth with a simple Catmull-Rom-ish interpolation
    from numpy import interp
    d = np.r_[0, np.cumsum(np.hypot(*np.diff(route, axis=0).T))]
    s = t * d[-1]
    rx, ry = interp(s, d, route[:, 0]), interp(s, d, route[:, 1])
    k = 7
    rx = np.convolve(np.r_[[rx[0]] * k, rx, [rx[-1]] * k], np.ones(2 * k + 1) / (2 * k + 1), mode="valid")
    ry = np.convolve(np.r_[[ry[0]] * k, ry, [ry[-1]] * k], np.ones(2 * k + 1) / (2 * k + 1), mode="valid")
    ax.plot(-ry[:-3], rx[:-3], color="#1c5bb8", lw=3.0, ls=(0, (4, 2)), zorder=10)
    ax.annotate("", xy=(-ry[-1], rx[-1]), xytext=(-ry[-5], rx[-5]), zorder=10,
                arrowprops=dict(arrowstyle="-|>", color="#1c5bb8", lw=3.0, mutation_scale=22))

    # labels (short lines: the panel is narrow)
    label(ax, "前（カメラ）", None, (0, 57), ha="center", fs=FS, weight="bold")
    label(ax, "後ろ", None, (0, -57), ha="center", fs=FS_SMALL, color="#555555")
    label(ax, "① GPIO\nスロット\n6.1×52 mm", (-24.0, g.hdr_cx), (-71, 30), fs=FS_SMALL, color=C_PI,
          lc=C_PI, weight="bold")
    label(ax, "microSD\n（+Y 端）", (-(g.pi_y1 - 4.0), g.pi_cx - 2.0), (-71, 10), fs=FS_SMALL, color=C_PI,
          lc=C_PI)
    label(ax, "Pi Zero 2W\n棚の下\n（点線）", (-(g.pi_y1 - 1.0), -6.5), (-71, -12), fs=FS_SMALL, color=C_PI,
          lc=C_PI)
    label(ax, "スピーカー", (-14.0, -26.0), (-71, -38), fs=FS_SMALL)
    label(ax, "カメラ配線は\n−Y 端から\n前の切欠きへ", (-ry[45], rx[45]), (49, 45), fs=FS_SMALL,
          color="#1c5bb8", lc="#1c5bb8", weight="bold")
    label(ax, "アンプ", (14.0, 28.5), (49, 22), fs=FS_SMALL)
    label(ax, "PCA9685", (14.0, 4.0), (49, 6), fs=FS_SMALL)
    label(ax, "カメラ\nCSI 側\n（−Y 端）", (-(g.pi_y0 + 2.0), g.pi_cx - 7.5), (49, -14), fs=FS_SMALL,
          color=C_PI, lc=C_PI)
    label(ax, "② USB-C 基板＋Dupont×4\n（両端の列を横向きに）", (12.0, -36.4), (14, -50), fs=FS_SMALL,
          color=C_USB, lc=C_USB, weight="bold")
    ax.set_xlim(-72, 72)
    ax.set_ylim(-60, 62)
    ax.set_aspect("equal")
    scalebar(ax, -70, 52)
    hide_ticks(ax)


def subpanel_header(ax, good: bool, s: str):
    color = C_GOOD if good else C_BAD
    mark = "○" if good else "×"
    ax.set_title(f"{mark}  {s}", loc="left", fontsize=FS_TITLE + 1, weight="bold", color=color, pad=6)
    hide_ticks(ax, edge=color, lw=3.0)


def _c_context(ax, g: Geo):
    draw_shell_xz(ax, g)
    # Over most of the header's length (|y| > 6.9) the floor is solid -> show that floor band dashed
    rect(ax, -15.8, 27.5, g.floor0, g.floor1, C_SHELL, C_SHELL_EDGE, lw=1.0, z=0.8, ls="--", alpha=0.7)
    draw_servo_xz(ax, g, z_bottom=-4.0)
    draw_deck_xz(ax, g)
    draw_amp_xz(ax, g)
    draw_spacers_xz(ax, g)
    text(ax, 4.0, 1.5, "ネックサーボ", fs=FS_SMALL, color="#555555")
    text(ax, 7.5, g.deck0 + 1.25, "棚", fs=FS_SMALL, color=C_DECK_EDGE)
    text(ax, 28.5, 31.0, "アンプ", fs=FS_SMALL, color="#8a5f7f")
    ax.set_xlim(-16, 34)
    ax.set_ylim(-1, 47)
    ax.set_aspect("equal")


def panel_c_before(ax, g: Geo):
    subpanel_header(ax, False, "いまの状態（部品面が下）")
    _c_context(ax, g)
    pin_tip, d_bot = draw_pi_before_xz(ax, g)
    collision(ax, g.hdr_x0, g.servo[1], d_bot, g.servo[4])
    collision(ax, g.servo[1], g.hdr_x1, d_bot, g.floor1)
    label(ax, "スペーサー（奥・点線）", (g.pi_hole_x[0] - 1.0, 24.5), (-15, 31.8), fs=FS_SMALL, color="#555555")
    label(ax, "部品面が下", (3.0, g.pi_top - g.pi_t - 1.2), (-15, 18.0), fs=FS_SMALL, color=C_PI, lc=C_PI)
    label(ax, "ピン先 z ≈ %.1f\n（コネクタの中）" % pin_tip, (g.hdr_x0 + 0.2, pin_tip), (-15, 13.0),
          fs=FS_SMALL)
    label(ax, "ヘッダが下向き\n台座 z 21.1→18.6", (g.hdr_x1, 19.8), (21.5, 22.5), fs=FS_SMALL)
    label(ax, "Dupont が下へ\n突き出す\n（下端 z ≈ %.1f）" % d_bot, (g.hdr_x1, 13.0), (21.5, 14.0),
          fs=FS_SMALL, color="#a85d00", lc="#a85d00")
    label(ax, "ネックサーボと\n底板にぶつかる！", (g.hdr_x1, 7.0), (21.5, 3.0), fs=FS, color=C_BAD, lc=C_BAD,
          weight="bold")
    label(ax, "このままでは Dupont を挿せない", None, (-15, 43.5), fs=FS, color=C_BAD, weight="bold")
    scalebar(ax, -15, 36.5)


def panel_c_after(ax, g: Geo):
    subpanel_header(ax, True, "こう付ける（部品面を上）")
    _c_context(ax, g)
    draw_pi_after_xz(ax, g, wires=True, wire_dx=0.0)
    # spacer dimension (left of the Pi edge)
    sx = g.pi_hole_x[0]
    dx = g.pi_x0 - 2.3
    dim(ax, (dx, g.pi_top), (dx, g.deck0), "", text_xy=(dx, g.deck0))
    ax.plot([dx - 0.8, g.pi_x0], [g.pi_top, g.pi_top], color="#1c5bb8", lw=0.8, zorder=21)
    label(ax, "スペーサー 4 mm", (dx - 0.2, (g.pi_top + g.deck0) / 2), (-15.5, 18.8), fs=FS_SMALL,
          color="#1c5bb8", lc="#1c5bb8")
    # slot width dimension above the Dupont housings
    sz = 45.0
    for xx in g.slot[:2]:
        ax.plot([xx, xx], [g.deck1, sz + 0.8], color="#1c5bb8", lw=0.8, ls=":", zorder=21)
    dim(ax, (g.slot[0], sz), (g.slot[1], sz), "", text_xy=(g.slot[0], sz))
    label(ax, "棚の GPIO スロット %.1f mm 幅（長さ %.0f mm）" % (g.slot[1] - g.slot[0], g.slot[3] - g.slot[2]),
          None, (13.0, sz), ha="right", fs=FS_SMALL, weight="bold")
    # pin tip above deck top: dimension on the deck segment left of the slot
    px = g.slot[0] - 1.6
    ax.plot([px - 0.6, g.hdr_x0], [g.pin_top, g.pin_top], color="#1c5bb8", lw=0.8, ls=":", zorder=21)
    dim(ax, (px, g.deck1), (px, g.pin_top), "", text_xy=(px, g.pin_top))
    label(ax, "ピン先は棚の上に約 %.0f mm\n→ Dupont は穴の中に落として挿す" % (g.pin_top - g.deck1),
          (px - 0.2, g.pin_top - 0.2), (-15.5, 38.0), fs=FS_SMALL, color="#1c5bb8", lc="#1c5bb8",
          weight="bold")
    label(ax, "部品面を上（棚側）に", (-4.0, g.pi_top - g.pi_t), (-15, 13.5), fs=FS_SMALL, color=C_PI, lc=C_PI)
    label(ax, "ヘッダは上向き\n台座 z 22.5→25.0", (g.hdr_x1, 23.8), (21.5, 22.5), fs=FS_SMALL)
    label(ax, "Dupont（2列）\n台座の上に着座", (g.hdr_x1, 36.0), (22.5, 40.5), fs=FS_SMALL, color="#a85d00",
          lc="#a85d00")
    label(ax, "下はすっきり\n（サーボと干渉なし）", None, (21.5, 15.0), fs=FS_SMALL, color=C_GOOD,
          weight="bold")


def panel_d_before(ax, g: Geo):
    subpanel_header(ax, False, "ピンをまっすぐ後ろに出したまま")
    draw_shell_xz(ax, g)
    draw_deck_xz(ax, g, pca_standoffs=False)
    draw_speaker_xz(ax, g)
    pin_end, dup_end = draw_usb_before_xz(ax, g)
    zz = g.usb_hdr_z
    xin = -g.shell_r_in_at(zz)
    xout = -g.shell_r_out_at(zz)
    collision(ax, xout - 0.3, xin, zz - 1.6, zz + 1.6)
    face = g.usb_pcb[0]
    need = face - dup_end
    have = face - xin
    dim(ax, (face, zz + 9.0), (dup_end, zz + 9.0), "必要：約 %.1f mm" % need, off=(0, 2.2))
    ax.plot([face, face], [zz + 1.5, zz + 10.0], color="#1c5bb8", lw=0.8, ls=":", zorder=21)
    ax.plot([dup_end, dup_end], [zz + 1.4, zz + 10.0], color="#1c5bb8", lw=0.8, ls=":", zorder=21)
    dim(ax, (face, zz - 8.0), (xin, zz - 8.0), "使えるのは約 %.1f mm" % have, off=(0, -2.2), color=C_BAD)
    ax.plot([face, face], [zz - 1.5, zz - 9.0], color=C_BAD, lw=0.8, ls=":", zorder=21)
    ax.plot([xin, xin], [zz - 1.5, zz - 9.0], color=C_BAD, lw=0.8, ls=":", zorder=21)
    label(ax, "シェルを突き抜ける！", (xout + 0.5, zz + 1.0), (-58, 46), fs=FS, color=C_BAD, lc=C_BAD,
          weight="bold")
    text(ax, -25.85, 47.0, "スピーカー", fs=FS_SMALL, rot=90, color="#555555")
    label(ax, "USB-C 基板", (-31.8, 22.0), (-23, 14.0), fs=FS_SMALL, color=C_USB, lc=C_USB)
    ax.set_xlim(-60, -12)
    ax.set_ylim(1, 57)
    ax.set_aspect("equal")
    scalebar(ax, -59, 2.5)


def _wire_color(sign: int) -> str:
    return "#d62828" if sign > 0 else "#111111"     # VCC red / GND black


def panel_d_rear(ax, g: Geo):
    """REAR VIEW (Y-Z): looking from behind the head toward the front. +Y (VCC side) is on the LEFT."""
    subpanel_header(ax, True, "両端の列だけ横に曲げる（後ろから見た図）")
    s = g.spec
    xs = g.usb_dup_x[0]                                  # section plane at the housings' rear face

    def tf(y, z):
        return (-y, z)

    # far context: head silhouette
    sil = Point(0, g.zc).buffer(g.R, quad_segs=128).intersection(sbox(-100, g.floor0, 100, 200))
    shp_patch(ax, sil, "#eef1f4", C_SHELL_EDGE, lw=0.8, z=0.5)
    # pillars (x = -23), deck (x >= -34), speaker plinths / rails, speaker (x >= -33.5) -- all farther away
    for px, py in s.pillars:
        if px < 0:
            rect(ax, -py - 3.2, -py + 3.2, g.floor1 - 1.0, g.deck0, "#dfe3e8", "#9aa3ad", lw=0.8, z=1)
    rect(ax, -37.0, 37.0, g.deck0, g.deck1, C_DECK, C_DECK_EDGE, lw=0.8, z=1.2, alpha=0.8)
    for y0, y1 in ((12.0, 22.5), (-22.5, -12.0)):
        rect(ax, -y1, -y0, g.deck1 - 0.3, g.deck1 + 2.5, C_DECK, C_DECK_EDGE, lw=0.8, z=1.3)
    rect(ax, -24.8, -22.8, g.deck1, g.deck1 + 10.0, C_DECK, C_DECK_EDGE, lw=0.8, z=1.3)
    rect(ax, 22.8, 24.8, g.deck1, g.deck1 + 10.0, C_DECK, C_DECK_EDGE, lw=0.8, z=1.3)
    x0, x1, y0, y1, z0, z1 = g.spk
    rect(ax, -y1, -y0, z0, z1, C_OTHER, C_OTHER_EDGE, lw=1.2, z=1.5)
    text(ax, 0, 50.0, "スピーカー（奥）", fs=FS_SMALL, color="#555555")
    # section of the rear dome + base at x = xs
    r_out = math.sqrt(g.R ** 2 - xs ** 2)
    ring = Point(0, g.zc).buffer(r_out, quad_segs=128).intersection(sbox(-100, g.floor0, 100, 200))
    cav = unary_union([
        Point(0, g.zc).buffer(g.rear_cav_r(xs), quad_segs=128).intersection(sbox(-100, s.base_split_z, 100, 200)),
        Point(0, g.zc).buffer(math.sqrt(g.r_in ** 2 - xs ** 2), quad_segs=128)
        .intersection(sbox(-100, g.floor1, 100, s.base_split_z + 0.01)),
        sbox(-6.7, g.floor0 - 1, 6.7, g.floor1 + 0.01),           # USB-C plug hole in the floor
    ])
    shp_patch(ax, ring.difference(cav), C_SHELL, C_SHELL_EDGE, lw=1.0, z=2, tf=tf)
    # rear dome M2 nut-boss webs: projection of the part at x >= xs (z = 11.5 .. 25.5)
    for fp in g.web_fp:
        part = fp.intersection(sbox(xs, -100, 0, 100))
        if part.is_empty:
            continue
        ya, yb = part.bounds[1], part.bounds[3]
        rect(ax, -yb, -ya, g.web_z0, g.web_top, "#c9ced6", "#6b7480", lw=1.2, z=2.5, hatch="///")
    # board, receptacle, header
    x0, x1, y0, y1, z0, z1 = g.usb_pcb
    rect(ax, -y1, -y0, z0, z1, C_USB, "#4b2d75", lw=1.2, z=4)
    rx0, rx1, ry0, ry1, rz0, rz1 = g.usb_rcpt
    rect(ax, -ry1, -ry0, rz0, rz1, "#b8bcc2", "#5f6670", lw=1.2, z=4.5)
    rect(ax, -ry1 + 0.8, -ry0 - 0.8, rz0 + 0.6, rz0 + 2.0, "#333333", "#111111", lw=0.6, z=4.6)
    rect(ax, -g.usb_hdr_y, g.usb_hdr_y, *g.usb_hdr_zr, C_HDR, "#000000", lw=0.8, z=5)
    # 8 unused pins, end-on
    for yy in g.usb_pin_ys[1:-1]:
        for zr in g.usb_rows_z:
            rect(ax, -yy - 0.45, -yy + 0.45, zr - 0.45, zr + 0.45, C_PIN, "#8a6d10", lw=0.6, z=6)
    # bent end-column pins + housings + wires
    for sign in (1, -1):
        for zr in g.usb_rows_z:
            th = math.radians(g.usb_row_deg[zr])
            u1 = g.usb_dup_u[1] - 6.0
            yy = [sign * g.usb_end_y, sign * (g.usb_end_y + u1 * math.cos(th))]
            zz = [zr, zr + u1 * math.sin(th)]
            ax.plot([-yy[0], -yy[1]], zz, color=C_PIN, lw=2.4, zorder=6, solid_capstyle="butt")
            poly(ax, g.usb_housing(sign, zr), C_DUP, "#a85d00", lw=1.2, z=7, tf=tf, alpha=0.95)
            ax.plot([-yy[0], -yy[1]], zz, color="#5c4a08", lw=1.0, ls=(0, (2, 1.5)), zorder=7.2)
        for k, zr in enumerate(g.usb_rows_z):
            w = g.usb_wire(sign, zr)
            ax.plot(-w[:, 0], w[:, 1], color=_wire_color(sign), lw=1.8, zorder=6.8, alpha=1.0 if k else 0.8)

    # --- callouts ---
    label(ax, "VCC の列（+Y）", (-g.usb_end_y, g.usb_hdr_zr[0]), (-38.5, 16.5), fs=FS_SMALL, color="#d62828",
          lc="#d62828", weight="bold")
    label(ax, "GND の列（−Y）", (g.usb_end_y, g.usb_hdr_zr[0]), (24.5, 16.5), fs=FS_SMALL, color="#111111",
          weight="bold")
    label(ax, "両端の列だけ外向き（横）に曲げる", (-g.usb_end_y - 2.0, 26.2), (-38.5, 71.0), fs=FS, weight="bold",
          color=C_GOOD, lc=C_GOOD)
    label(ax, "同じ列の上下2本は\n下段 約20°・上段 約30° 起こす\n（上を多めに → 接触しない）",
          (-17.5, 33.5), (-38.5, 63.0), fs=FS_SMALL, color="#a85d00", lc="#a85d00")
    label(ax, "未使用（そのまま or 切る）\n中の4列×2段", (2.54, 28.0), (13.0, 71.0), fs=FS_SMALL, lc="#8a6d10")
    # web clearance (lower housing <-> nut-boss web top)
    wy = 14.5
    th = math.radians(g.usb_row_deg[g.usb_rows_z[0]])
    hb = g.usb_rows_z[0] + (wy - g.usb_end_y - g.usb_dup_w / 2 * math.sin(th)) / math.cos(th) * math.sin(th) \
        - g.usb_dup_w / 2 * math.cos(th)
    for sg in (1, -1):
        ax.plot([-sg * (wy - 2.5), -sg * (wy + 2.5)], [g.web_top, g.web_top], color="#1c5bb8", lw=0.8, ls=":",
                zorder=21)
    dim(ax, (wy, g.web_top), (wy, hb), "", text_xy=(wy, hb))
    label(ax, "リブ上端（z %.1f）\nまで最小 %.2f mm" % (g.web_top, CLR["web_lower"]),
          (wy + 0.3, (g.web_top + hb) / 2), (20.5, 33.5), fs=FS_SMALL, color="#1c5bb8", lc="#1c5bb8")
    label(ax, "ナット台座＋補強リブ\n（後ろ半ドーム）", (-17.5, 17.0), (-38.5, 8.5), fs=FS_SMALL, color="#4a525c")
    label(ax, "内壁まで 下段 %.1f／上段 %.1f mm" % (CLR["shell_lower"], CLR["shell_upper"]),
          (-23.0, 33.0), (-38.5, 45.0), fs=FS_SMALL, color="#1c5bb8", lc="#1c5bb8")
    label(ax, "配線は上へ → スピーカーの\n後ろを通って上から前へ", (14.0, 46.0), (13.5, 59.0), fs=FS_SMALL)
    # USB-C plugs in from below
    ax.annotate("", xy=(0, g.usb_rcpt[4] + 0.3), xytext=(0, -3.0), zorder=23,
                arrowprops=dict(arrowstyle="-|>", color=C_GOOD, lw=3.0, mutation_scale=22))
    label(ax, "USB-C は底から挿す", (0.8, -1.0), (8.0, 1.0), fs=FS, color=C_GOOD, lc=C_GOOD, weight="bold")
    text(ax, -36.0, -2.8, "← +Y（左）", fs=FS_SMALL, color="#555555", ha="left")
    text(ax, 36.0, -2.8, "−Y（右）→", fs=FS_SMALL, color="#555555", ha="right")
    ax.set_xlim(-40, 40)
    ax.set_ylim(-5, 74)
    ax.set_aspect("equal")
    scalebar(ax, 27, 4.0)


def panel_d_top(ax, g: Geo):
    """Top view (X-Y) zoom of the rear: front up, +Y on the left (same as panel B)."""
    s = g.spec
    ax.set_title("○ 上から見た拡大（前 → 上）", loc="left", fontsize=FS_TITLE + 1, weight="bold", color=C_GOOD,
                 pad=6)
    hide_ticks(ax, edge=C_GOOD, lw=3.0)

    def tf(x, y):
        return (-y, x)

    zs = 27.0
    dz = zs - g.zc
    # shell section at z = zs (rear cone + sphere)
    xs_ = np.linspace(-g.r_in + 0.01, 0, 400)
    rin = [math.sqrt(max((g.rear_cav_r(x) if x <= -27.0 else math.sqrt(g.r_in ** 2 - x ** 2)) ** 2 - dz ** 2, 0))
           for x in xs_]
    cav = sbox(-1, -1, 0, 0)
    pts = [(x, r) for x, r in zip(xs_, rin) if r > 0] + [(x, -r) for x, r in zip(xs_[::-1], rin[::-1]) if r > 0]
    from shapely.geometry import Polygon
    cav = Polygon(pts).buffer(0)
    outer = Point(0, 0).buffer(math.sqrt(g.R ** 2 - dz ** 2), quad_segs=128)
    shp_patch(ax, outer.difference(cav).intersection(sbox(-60, -60, -8, 60)), C_SHELL, C_SHELL_EDGE, lw=1.0, z=1,
              tf=tf)
    # deck (z 26.5..29) with rear USB-C notch
    deck = rrect_shp(-34.0, 40.0, -37.0, 37.0, 6.0).intersection(Point(0, 0).buffer(g.r_at_deck, quad_segs=96))
    for x0, x1, y0, y1, r in g.deck_cuts:
        deck = deck.difference(rrect_shp(x0, x1, y0, y1, r))
    for x, y in s.pi_holes + s.pillars:
        deck = deck.difference(Point(x, y).buffer(1.2))
    shp_patch(ax, deck, C_DECK, C_DECK_EDGE, lw=1.0, z=2, tf=tf)
    # nut-boss webs (below, z <= 25.5) dashed
    for fp in g.web_fp:
        shp_patch(ax, fp.intersection(cav), "#c9ced6", "#6b7480", lw=1.0, z=2.5, ls="--", tf=tf, alpha=0.7,
                  hatch="///")
    # speaker (above the deck)
    x0, x1, y0, y1, _, _ = g.spk
    rect(ax, -y1, -y0, x0, x1, C_OTHER, C_OTHER_EDGE, lw=1.2, z=3)
    text(ax, 10.0, -20.0, "スピーカー（棚の上）", fs=FS_SMALL, color="#555555")
    draw_usb_top(ax, g, tf=tf, z=8)

    # callouts
    hx = g.usb_dup_x[1]
    for yy, xe, txt, ty in ((-15.0, -34.0, "棚の後端まで %.1f mm" % CLR["deck_edge"], -7.5),
                            (15.0, x0, "スピーカー台まで %.1f mm" % CLR["spk_plinth"], -7.5)):
        ax.annotate("", xy=(-yy, hx), xytext=(-yy, hx - 3.0), zorder=22,
                    arrowprops=dict(arrowstyle="-|>", color="#1c5bb8", lw=1.2, mutation_scale=9))
        ax.annotate("", xy=(-yy, xe), xytext=(-yy, xe + 3.0), zorder=22,
                    arrowprops=dict(arrowstyle="-|>", color="#1c5bb8", lw=1.2, mutation_scale=9))
    label(ax, "棚の後端まで %.1f mm" % CLR["deck_edge"], (15.0, -32.0), (24.0, -26.0), fs=FS_SMALL,
          color="#1c5bb8", lc="#1c5bb8")
    label(ax, "スピーカー台まで %.1f mm" % CLR["spk_plinth"], (-15.0, -32.5), (-44.0, -27.0), fs=FS_SMALL,
          color="#1c5bb8", lc="#1c5bb8")
    label(ax, "VCC（+Y）Dupont×2", (-14.0, -37.0), (-44.0, -42.5), fs=FS_SMALL, color="#d62828", lc="#d62828",
          weight="bold")
    label(ax, "GND（−Y）Dupont×2", (14.0, -37.0), (24.0, -42.5), fs=FS_SMALL, color="#111111", weight="bold")
    label(ax, "未使用（そのまま or 切る）\n内壁まで %.1f mm" % CLR["pins_shell"], (0.0, -40.6), (-6.0, -45.0),
          fs=FS_SMALL, ha="left", lc="#8a6d10")
    label(ax, "USB-C 基板", (-8.0, -31.8), (-44.0, -18.0), fs=FS_SMALL, color=C_USB, lc=C_USB)
    label(ax, "ナット台座＋リブ\n（棚より下・点線）", (19.0, -40.5), (31.0, -35.0), fs=FS_SMALL, color="#4a525c",
          lc="#4a525c")
    text(ax, -40.0, -48.3, "後ろ ↓", fs=FS_SMALL, color="#555555")
    ax.set_xlim(-46, 46)
    ax.set_ylim(-50, -14)
    ax.set_aspect("equal")


def panel_why_not_up(ax, g: Geo):
    """Why the old 'bend 90 deg up' plan is not used: the 2 rows collide."""
    subpanel_header(ax, False, "ピンを上に曲げる（使わない）")
    x0, x1, _, _, z0, z1 = g.usb_pcb
    rect(ax, x0, x1, 12.0, z1, C_USB, "#4b2d75", lw=1.2, z=4)
    hx0, hx1 = g.usb_hdr_body
    rect(ax, hx0, hx1, *g.usb_hdr_zr, C_HDR, "#000000", lw=0.8, z=5)
    bx = g.usb_bend_x
    for k, zr in enumerate(g.usb_rows_z):
        ax.plot([hx0, bx, bx], [zr, zr, 36.0], color=C_PIN if k else "#b8860b", lw=2.6, zorder=6,
                solid_joinstyle="round")
    ax.add_patch(mpatches.Circle((bx, g.usb_rows_z[1]), 1.5, fc="none", ec=C_BAD, lw=2.5, zorder=8))
    text(ax, bx, 37.3, "上段・下段が\n同じ所を通る", fs=FS_SMALL, color=C_BAD, va="bottom", weight="bold")
    label(ax, "上段", None, (-31.5 + 1.0, g.usb_rows_z[1] + 0.2), fs=FS_SMALL, ha="left")
    label(ax, "下段", None, (-31.5 + 1.0, g.usb_rows_z[0] - 0.2), fs=FS_SMALL, ha="left")
    text(ax, -49.3, 13.0, "上に曲げない理由：\nピンは上下2段。両方を\n90° 上に曲げると\n下段が上段にぶつかる",
         fs=FS_SMALL, color=C_BAD, ha="left", va="bottom")
    ax.set_xlim(-50, -26)
    ax.set_ylim(12, 40)
    ax.set_aspect("equal")


def legend(ax):
    ax.axis("off")
    items = [
        (C_PI, "① Pi Zero 2W 基板"),
        (C_USB, "② USB-C 基板"),
        (C_HDR, "ピンヘッダ（台座）"),
        (C_PIN, "ピン（点線＝コネクタ内）"),
        (C_DUP, "Dupont コネクタ"),
        (C_DECK, "棚（デッキ）"),
        (C_SHELL, "頭のシェル／底板"),
        (C_OTHER, "その他の部品"),
    ]
    handles = [mpatches.Patch(facecolor=c, edgecolor="#555555", label=s) for c, s in items]
    handles.append(mpatches.Patch(facecolor="white", edgecolor=C_BAD, hatch="xxxx", label="ぶつかる所"))
    ax.legend(handles=handles, loc="center", ncol=5, fontsize=FS, frameon=False, handlelength=2.2,
              handleheight=1.2, columnspacing=1.6)


def big_arrow(fig, x, y):
    fig.text(x, y, "⇒", fontsize=40, ha="center", va="center", color="#555555")


def render(out: Path) -> str:
    font = setup_font()
    plt.rcParams["hatch.linewidth"] = 1.0
    plt.rcParams["hatch.color"] = C_BAD
    g = Geo(RoundHeadSpec())

    W, H = 16.0, 33.9
    fig = plt.figure(figsize=(W, H), dpi=150, facecolor="white")

    def ax_in(x, y, w, h):   # inches from top-left
        return fig.add_axes([x / W, 1 - (y + h) / H, w / W, h / H])

    fig.text(0.5, 1 - 0.45 / H, "ピンヘッダ付きの取り付け方（Pi Zero 2W / USB-C 基板）", ha="center", va="center",
             fontsize=24, weight="bold")
    fig.text(0.5, 1 - 0.95 / H, "① Pi は部品面を上にして吊るし、ヘッダを棚のスロットに通す　　"
             "② USB-C 基板は 2×6 ピンの両端の列（VCC／GND）だけ横に曲げて Dupont を挿す", ha="center", va="center", fontsize=FS + 1,
             color="#444444")

    a = ax_in(0.3, 1.6, 8.6, 7.2)
    panel_a(a, g)
    a.set_anchor("N")
    b = ax_in(9.1, 1.6, 6.6, 7.2)
    panel_b(b, g)
    b.set_anchor("N")

    fig.text(0.3 / W, 1 - 9.3 / H, "C　拡大 ①：Pi Zero 2W のピンヘッダ（横から見た断面）", fontsize=FS_TITLE + 1,
             weight="bold", ha="left", va="center")
    c1 = ax_in(0.3, 10.1, 7.3, 7.3 * 48 / 50)
    panel_c_before(c1, g)
    c2 = ax_in(8.4, 10.1, 7.3, 7.3 * 48 / 50)
    panel_c_after(c2, g)
    big_arrow(fig, 8.0 / W, 1 - 13.6 / H)

    fig.text(0.3 / W, 1 - 17.9 / H,
             "D　拡大 ②：USB-C 基板の 2×6 ピンヘッダ（左：横から見た断面・前 → 右／右：後ろから見た図）",
             fontsize=FS_TITLE + 1, weight="bold", ha="left", va="center")
    d1 = ax_in(0.3, 18.7, 7.3, 7.3 * 56 / 48)
    panel_d_before(d1, g)
    d2 = ax_in(8.4, 18.7, 7.3, 7.3 * 56 / 48)
    panel_d_rear(d2, g)
    big_arrow(fig, 8.0 / W, 1 - 23.0 / H)
    e1 = ax_in(0.3, 27.9, 4.4, 4.6)
    panel_why_not_up(e1, g)
    e2 = ax_in(5.0, 27.9, 10.7, 4.6)
    panel_d_top(e2, g)

    lg = ax_in(0.3, 32.9, 15.4, 0.6)
    legend(lg)
    fig.text(0.985, 0.006, "寸法は CAD 上の想定値。実物で要確認", ha="right", va="bottom", fontsize=FS_SMALL,
             color="#666666")
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=150, facecolor="white")
    plt.close(fig)
    return font


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-o", "--output", type=Path, default=DEFAULT_OUT)
    args = ap.parse_args()
    font = render(args.output)
    print(f"wrote {args.output} (font: {font})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
