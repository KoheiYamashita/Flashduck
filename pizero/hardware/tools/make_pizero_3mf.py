#!/usr/bin/env python3
"""Build the Pi Zero 2W version of the Flashduck print project.

The original Flashduck model is published on MakerWorld under the MakerWorld
Exclusive License, so this repository does not contain it. Download it
yourself (MakerWorld model 3485383, "flashduckv2.0装配优化版.3mf", or the zip
that holds it) and run:

    pip install trimesh manifold3d numpy
    python3 make_pizero_3mf.py <downloaded .zip or .3mf> flashduck_pizero.3mf

What it does:
  * head bottom plate (beak): adds 4 pillars for the electronics deck, a wall
    for the USB-C board and a hole for the plug (all inside the head)
  * adds the electronics deck and 4 Pi spacers to plate 4
  * switches the white ABS slot to PLA
  * --colors blue-red (default): body blue, beak/mouth red, neck/legs black,
    feet/eye ring yellow; --colors original keeps the designer's colours

Coordinates below are in the assembled head frame of that 3MF version.
"""

from __future__ import annotations

import argparse
import io
import json
import re
import sys
import zipfile

import manifold3d as mf
import numpy as np
import trimesh

PLATE_OBJ, PLATE_MESH = 26, 25
PLATE_NAME = "最新全套鸭子1129.stl_15"
PLATE_TO_HEAD = np.array([-259.0, 0.0, 106.5])  # plate's place under the head shell
DECK_Z0, DECK_Z1 = 132.0, 134.5
PILLARS = [(35, 26, 3.0), (35, -26, 3.0), (-31, 23.5, 3.0), (-31, -23.5, 3.0)]
PI_HOLES = [(x, y) for x in (-23.5, 34.5) for y in (-11.5, 11.5)]   # Pi hangs under the deck
PCA_HOLES = [(x, y) for x in (-22.0, 34.0) for y in (-24.0, -5.0)]  # PCA9685 on top
COLORS = {
    "blue-red": ["#FFFFFF", "#000000", "#D8342A", "#0A3FA8", "#F4EE2A"],
    "original": ["#FFFFFF", "#000000", "#FF6A13", "#FFFFFF", "#F4EE2A"],
}


def man(m: trimesh.Trimesh) -> mf.Manifold:
    return mf.Manifold(mf.Mesh(vert_properties=np.asarray(m.vertices, np.float32),
                               tri_verts=np.asarray(m.faces, np.uint32)))


def tri(x: mf.Manifold) -> trimesh.Trimesh:
    m = x.to_mesh()
    return trimesh.Trimesh(m.vert_properties[:, :3], m.tri_verts)


def box(x0, x1, y0, y1, z0, z1):
    return mf.Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def cyl(x, y, z0, z1, r, n=48):
    return mf.Manifold.cylinder(z1 - z0, r, r, n).translate([x, y, z0])


def rrect(x0, x1, y0, y1, z0, z1, r):
    return mf.Manifold.batch_hull([cyl(x, y, z0, z1, r) for x in (x0 + r, x1 - r)
                                   for y in (y0 + r, y1 - r)])


def union(parts):
    return mf.Manifold.batch_boolean(parts, mf.OpType.Add)


def modify_plate(plate_head: trimesh.Trimesh) -> mf.Manifold:
    p = man(plate_head)
    add = [cyl(x, y, 107.5, DECK_Z0, r) for x, y, r in PILLARS]
    add.append(box(-32.0, -30.3, -11, 11, 109.0, 128))      # USB-C board backing wall
    add.append(box(-40.5, -30.3, -12, 12, 106.5, 109.6))    # solid floor around the plug hole
    p = p + union(add)
    p = p - rrect(-38.75, -31.75, -6.7, 6.7, 100, 109.7, 1.0)  # USB-C plug hole
    for x, y, _ in PILLARS:
        p = p - cyl(x, y, DECK_Z0 - 9, DECK_Z0 + 1, 0.85, 24)  # M2 pilot holes
    return p


def make_deck() -> mf.Manifold:
    d = rrect(-28.5, 36.5, -28, 30.5, DECK_Z0, DECK_Z1, 5)
    d = d + rrect(-35, -25, 19, 27.5, DECK_Z0, DECK_Z1, 3) + rrect(-35, -25, -27.5, -19, DECK_Z0, DECK_Z1, 3)
    for w in [(-15, 27, -19.5, -9.5), (-25.5, -17, -13, 13), (-13, 25, -1.8, 1.2), (-4, 30, 6, 24)]:
        d = d - rrect(*w, DECK_Z0 - 1, DECK_Z1 + 1, 2)
    d = d + union([cyl(x, y, DECK_Z0, DECK_Z1, 3.6) for x, y, _ in PILLARS] +
                  [cyl(x, y, DECK_Z0, DECK_Z1, 3.5) for x, y in PI_HOLES + PCA_HOLES])
    d = d + union([cyl(x, y, DECK_Z1 - 0.5, DECK_Z1 + 3, 2.75) for x, y in PCA_HOLES])
    for x, y in PCA_HOLES:
        d = d - cyl(x, y, DECK_Z1 - 1.5, DECK_Z1 + 3.5, 0.85, 24)
    for x, y in PI_HOLES + [(x, y) for x, y, _ in PILLARS]:
        d = d - cyl(x, y, DECK_Z0 - 1, DECK_Z1 + 1, 1.2, 24)
    return d


def make_spacers() -> mf.Manifold:
    return union([cyl(i * 9, 0, 0, 4, 2.75) - cyl(i * 9, 0, -1, 5, 1.25, 24) for i in range(4)])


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
    if "3D/3dmodel.model" not in names:  # a zip that contains the .3mf
        inner = next(n for n in names if n.lower().endswith(".3mf"))
        z = zipfile.ZipFile(io.BytesIO(z.read(inner)))
    return {n: z.read(n) for n in z.namelist()}


def set_extruder(cfg: str, oid: int, ext: int) -> str:
    return re.sub(rf'(<object id="{oid}">\s*<metadata key="name" value="[^"]+"/>\s*'
                  rf'<metadata key="extruder" value=")\d+(")', rf"\g<1>{ext}\2", cfg)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("source", help="downloaded Flashduck .zip or .3mf")
    ap.add_argument("output", help="output .3mf")
    ap.add_argument("--colors", choices=sorted(COLORS), default="blue-red")
    args = ap.parse_args()

    files = open_project(args.source)
    model = files["3D/3dmodel.model"].decode("utf-8")
    cfg = files["Metadata/model_settings.config"].decode("utf-8")
    if PLATE_NAME not in cfg:
        sys.exit("この3MFは想定しているバージョン（flashduckv2.0装配优化版）ではありません")

    m = re.search(rf'assemble_item object_id="{PLATE_OBJ}"[^>]*transform="([^"]+)"', cfg)
    asm = np.array(list(map(float, m.group(1).split()))[9:12])
    local_to_head = asm + PLATE_TO_HEAD

    plate = read_mesh(model, PLATE_MESH)
    plate.apply_translation(local_to_head)
    new_plate = tri(modify_plate(plate))
    new_plate.apply_translation(-local_to_head)
    deck = tri(make_deck())
    deck_center = deck.bounds.mean(0)
    deck.apply_translation(-deck_center)
    spacers = tri(make_spacers())
    spacers.apply_translation(-spacers.bounds.mean(0))
    print(f"plate {len(new_plate.faces)} faces, deck {len(deck.faces)}, spacers {len(spacers.faces)}")

    # --- 3dmodel.model ---
    a = model.index(f'<object id="{PLATE_MESH}" type="model">')
    b = model.index("</object>", a) + len("</object>")
    model = model[:a] + f'<object id="{PLATE_MESH}" type="model">\n' + mesh_xml(new_plate) + "  </object>" + model[b:]
    new = ""
    for mid, wid, mm in [(29, 30, deck), (31, 32, spacers)]:
        new += f'  <object id="{mid}" type="model">\n' + mesh_xml(mm) + "  </object>\n"
        new += (f'  <object id="{wid}" type="model">\n   <components>\n    <component objectid="{mid}" '
                f'transform="1 0 0 0 1 0 0 0 1 0 0 0"/>\n   </components>\n  </object>\n')
    model = model.replace(" </resources>", new + " </resources>", 1)
    ox, oy = 305.0, -307.8  # plate 4 origin in the project's global frame
    items = (f'  <item objectid="30" transform="1 0 0 0 1 0 0 0 1 {ox + 90:.4f} {oy + 40:.4f} '
             f'{-deck.bounds[0][2]:.4f}" printable="1"/>\n'
             f'  <item objectid="32" transform="1 0 0 0 1 0 0 0 1 {ox + 200:.4f} {oy + 40:.4f} '
             f'{-spacers.bounds[0][2]:.4f}" printable="1"/>\n')
    model = model.replace("</build>", items + "</build>", 1)
    m = re.search(rf'<item objectid="{PLATE_OBJ}" transform="([^"]+)"', model)
    tr = list(map(float, m.group(1).split()))
    z = (new_plate.vertices @ np.array(tr[:9]).reshape(3, 3))[:, 2] + tr[11]
    tr[11] -= z.min()  # sit flat on the bed
    model = model.replace(m.group(0), f'<item objectid="{PLATE_OBJ}" transform="' +
                          " ".join(repr(float(x)) for x in tr) + '"')

    # --- model_settings.config ---
    n = len(new_plate.faces)
    cfg = re.sub(rf'(<object id="{PLATE_OBJ}">.*?<metadata face_count=")\d+', rf"\g<1>{n}", cfg, flags=re.S)
    cfg = re.sub(rf'(<object id="{PLATE_OBJ}">.*?<mesh_stat face_count=")\d+', rf"\g<1>{n}", cfg, flags=re.S)

    def obj(wid, mid, name, count):
        return (f'  <object id="{wid}">\n    <metadata key="name" value="{name}"/>\n'
                f'    <metadata key="extruder" value="3"/>\n    <metadata face_count="{count}"/>\n'
                f'    <part id="{mid}" subtype="normal_part">\n      <metadata key="name" value="{name}"/>\n'
                f'      <metadata key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/>\n'
                f'      <mesh_stat face_count="{count}" edges_fixed="0" degenerate_facets="0" '
                f'facets_removed="0" facets_reversed="0" backwards_edges="0"/>\n    </part>\n  </object>\n')

    cfg = cfg.replace("  <plate>", obj(30, 29, "PiZero_electronics_deck", len(deck.faces)) +
                      obj(32, 31, "PiZero_spacers_4mm_x4", len(spacers.faces)) + "  <plate>", 1)
    inst = lambda oid, iid: (f'    <model_instance>\n      <metadata key="object_id" value="{oid}"/>\n'
                             f'      <metadata key="instance_id" value="0"/>\n'
                             f'      <metadata key="identify_id" value="{iid}"/>\n    </model_instance>\n')
    i4 = cfg.index('<metadata key="plater_id" value="4"/>')
    e4 = cfg.index("</plate>", i4)
    cfg = cfg[:e4] + inst(30, 901) + inst(32, 902) + "  " + cfg[e4:].lstrip()
    # original extruder slots: 2 black (neck, legs), 3 orange (beak, mouth), 4 white (body), 5 yellow
    for oid in (30, 32):
        cfg = set_extruder(cfg, oid, 3)

    # --- project_settings.config: white ABS -> PLA, colours ---
    ps = json.loads(files["Metadata/project_settings.config"])
    for k, v in ps.items():
        if isinstance(v, list) and len(v) == 5:
            v[3] = v[0]
    ps["filament_colour"] = list(COLORS[args.colors])

    files["3D/3dmodel.model"] = model.encode("utf-8")
    files["Metadata/model_settings.config"] = cfg.encode("utf-8")
    files["Metadata/project_settings.config"] = json.dumps(ps, ensure_ascii=False, indent=4).encode("utf-8")
    files.pop("Metadata/plate_4.json", None)  # stale slice data for plate 4

    order = ["[Content_Types].xml", "_rels/.rels"]
    with zipfile.ZipFile(args.output, "w", zipfile.ZIP_DEFLATED) as zout:
        for name in order + sorted(k for k in files if k not in order):
            zout.writestr(name, files[name])
    print("wrote", args.output)
    return 0


if __name__ == "__main__":
    sys.exit(main())
