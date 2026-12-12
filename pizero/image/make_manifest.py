#!/usr/bin/env python3
"""Write a Raspberry Pi Imager 2 manifest for the Flashduck Pi Zero image.

Imager 2 offers OS customisation (hostname, user, Wi-Fi, SSH) only when it
knows the image's customisation format. A plain "Use custom" image gets
none, so this script describes the image with "init_format": "cloudinit-rpi"
(the format of current Raspberry Pi OS, which the image is built from).

Release builds (CI):
    make_manifest.py --image out/flashduck.img.xz --url https://.../flashduck.img.xz \
        --extract-size N --extract-sha256 HEX --out flashduck.rpi-imager-manifest

Local file you downloaded (artifact):
    python3 make_manifest.py --image ~/Downloads/flashduck-pizero.img.xz
  -> writes flashduck-pizero.rpi-imager-manifest next to the image; double-click it
     (or Imager: App Options > Content Repository > Use custom file).
"""

from __future__ import annotations

import argparse
import datetime as dt
import hashlib
import json
import lzma
import pathlib
import sys
import urllib.request

OFFICIAL = "https://downloads.raspberrypi.com/os_list_imagingutility_v4.json"
ICON = "https://raw.githubusercontent.com/KoheiYamashita/Flashduck/pizero/pizero/image/flashduck-icon.png"
DEVICE_TAGS = ["pi3-64bit"]  # Raspberry Pi Zero 2 W (64-bit)
FALLBACK_DEVICE = {
    "name": "Raspberry Pi Zero 2 W",
    "tags": ["pi3-64bit", "pi3-32bit"],
    "default": True,
    "icon": "",
    "description": "Raspberry Pi Zero 2 W",
    "matching_type": "inclusive",
    "capabilities": [],
}
CHUNK = 4 * 1024 * 1024


def sha256_and_size(path: pathlib.Path, decompress: bool = False) -> tuple[str, int]:
    h, n = hashlib.sha256(), 0
    opener = lzma.open if decompress else open
    with opener(path, "rb") as f:
        while chunk := f.read(CHUNK):
            h.update(chunk)
            n += len(chunk)
    return h.hexdigest(), n


def zero2w_device() -> dict:
    try:
        with urllib.request.urlopen(OFFICIAL, timeout=30) as r:
            data = json.load(r)
        for dev in data.get("imager", {}).get("devices", []):
            if dev.get("name", "").startswith("Raspberry Pi Zero 2"):
                dev = dict(dev)
                dev["default"] = True
                return dev
    except Exception as exc:  # offline: use the known entry
        print(f"warning: could not read the official device list ({exc}); using built-in entry",
              file=sys.stderr)
    return dict(FALLBACK_DEVICE)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--image", required=True, type=pathlib.Path, help=".img.xz to describe")
    ap.add_argument("--url", help="download URL (default: file:// URL of --image)")
    ap.add_argument("--extract-size", type=int, help="uncompressed size (computed if omitted)")
    ap.add_argument("--extract-sha256", help="uncompressed sha256 (computed if omitted)")
    ap.add_argument("--out", type=pathlib.Path, help="manifest path")
    ap.add_argument("--name", default="Flashduck (Pi Zero 2W)")
    ap.add_argument("--version", default="")
    args = ap.parse_args()

    image = args.image.resolve()
    if not image.exists():
        sys.exit(f"{image} がありません")
    print("checksum (download)...")
    dl_sha, dl_size = sha256_and_size(image)
    if args.extract_size and args.extract_sha256:
        ex_sha, ex_size = args.extract_sha256, args.extract_size
    else:
        print("checksum (extracted, takes a minute)...")
        ex_sha, ex_size = sha256_and_size(image, decompress=True)

    entry = {
        "name": args.name,
        "description": "Raspberry Pi OS Lite (64-bit) + Flashduck motion software. "
                       "Console: http://<hostname>.local:8080" + (f" ({args.version})" if args.version else ""),
        "icon": ICON,
        "url": args.url or image.as_uri(),
        "extract_size": ex_size,
        "extract_sha256": ex_sha,
        "image_download_size": dl_size,
        "image_download_sha256": dl_sha,
        "release_date": dt.date.today().isoformat(),
        "init_format": "cloudinit-rpi",
        "devices": DEVICE_TAGS,
        "capabilities": ["passwordless_sudo", "user_required"],
        "website": "https://github.com/KoheiYamashita/Flashduck/tree/pizero/pizero",
    }
    manifest = {"imager": {"devices": [zero2w_device()]}, "os_list": [entry]}
    out = args.out or image.with_name(image.name.removesuffix(".xz").removesuffix(".img") + ".rpi-imager-manifest")
    out.write_text(json.dumps(manifest, indent=2, ensure_ascii=False), encoding="utf-8")
    print("wrote", out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
