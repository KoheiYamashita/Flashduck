#!/bin/bash
# Build a ready-to-flash Raspberry Pi OS Lite (64-bit) image with Flashduck preinstalled.
# Run as root on an arm64 Linux host (GitHub's ubuntu-24.04-arm runner):
#   sudo bash pizero/image/build-image.sh
set -euxo pipefail

REPO="$(cd "$(dirname "$0")/../.." && pwd)"
WORK="${WORK:-$REPO/build/pizero-image}"
OUT="$WORK/out"
NAME="${IMAGE_NAME:-flashduck-pizero}"
URL="${RASPIOS_URL:-https://downloads.raspberrypi.com/raspios_lite_arm64_latest}"
GROW_MB="${GROW_MB:-768}"

rm -rf "$WORK"
mkdir -p "$WORK" "$OUT"
cd "$WORK"

# 1. Download and verify Raspberry Pi OS Lite.
FINAL_URL="$(curl -fsSIL -o /dev/null -w '%{url_effective}' "$URL")"
echo "Raspberry Pi OS: $FINAL_URL"
curl -fL --retry 3 -o raspios.img.xz "$FINAL_URL"
curl -fsSL "$FINAL_URL.sha256" | awk '{print $1"  raspios.img.xz"}' | sha256sum -c -
xz -d -T0 raspios.img.xz
IMG="$WORK/raspios.img"

# 2. Make room for the extra packages.
truncate -s +"${GROW_MB}M" "$IMG"
parted -s "$IMG" resizepart 2 100%
LOOP="$(losetup -fP --show "$IMG")"
ROOT="$WORK/root"
cleanup() {
    set +e
    for m in dev/pts dev proc sys boot/firmware; do umount -l "$ROOT/$m" 2>/dev/null; done
    umount -l "$ROOT" 2>/dev/null
    losetup -d "$LOOP" 2>/dev/null
}
trap cleanup EXIT
e2fsck -fy "${LOOP}p2" || true
resize2fs "${LOOP}p2"

# 3. Mount and chroot.
mkdir -p "$ROOT"
mount "${LOOP}p2" "$ROOT"
mount "${LOOP}p1" "$ROOT/boot/firmware"
mount --bind /dev "$ROOT/dev"
mount --bind /dev/pts "$ROOT/dev/pts"
mount -t proc proc "$ROOT/proc"
mount -t sysfs sys "$ROOT/sys"

cp -a "$ROOT/etc/resolv.conf" "$WORK/resolv.conf.orig" 2>/dev/null || true
rm -f "$ROOT/etc/resolv.conf"
cp /etc/resolv.conf "$ROOT/etc/resolv.conf"

mkdir -p "$ROOT/opt/flashduck"
cp -r "$REPO/pizero/software/flashduck_pi" "$ROOT/opt/flashduck/"
find "$ROOT/opt/flashduck" -name __pycache__ -prune -exec rm -rf {} +
cp "$REPO/pizero/software/systemd/flashduck.service" "$ROOT/tmp/flashduck.service"
cp "$REPO/pizero/image/customize.sh" "$ROOT/tmp/customize.sh"
cp -r "$REPO/pizero/image/netguard" "$ROOT/tmp/netguard"
chroot "$ROOT" /bin/bash /tmp/customize.sh
rm -rf "$ROOT/tmp/customize.sh" "$ROOT/tmp/flashduck.service" "$ROOT/tmp/netguard"

rm -f "$ROOT/etc/resolv.conf"
if [ -e "$WORK/resolv.conf.orig" ] || [ -L "$WORK/resolv.conf.orig" ]; then
    cp -a "$WORK/resolv.conf.orig" "$ROOT/etc/resolv.conf"
fi

# 4. Boot configuration: I2C for the PCA9685, I2S audio for MAX98357A + INMP441.
CFG="$ROOT/boot/firmware/config.txt"
sed -i 's/^dtparam=audio=on/#dtparam=audio=on/' "$CFG"
grep -q '^dtparam=i2c_arm=on' "$CFG" || echo 'dtparam=i2c_arm=on' >> "$CFG"
grep -q '^dtoverlay=googlevoicehat-soundcard' "$CFG" || cat >> "$CFG" <<'CONF'

[all]
# Flashduck: MAX98357A amp + INMP441 mic on I2S (GPIO18/19/20/21)
dtoverlay=googlevoicehat-soundcard
CONF

# Record what went into the image.
{
    echo "Flashduck Pi Zero image"
    echo "base: $FINAL_URL"
    echo "commit: ${GITHUB_SHA:-$(git -C "$REPO" rev-parse HEAD 2>/dev/null || echo unknown)}"
    date -u +"built: %Y-%m-%dT%H:%M:%SZ"
} > "$ROOT/boot/firmware/flashduck-build.txt"

sync
cleanup
trap - EXIT

# 5. Record the uncompressed size/checksum (for the Imager manifest), then compress.
mv "$IMG" "$OUT/$NAME.img"
EXTRACT_SIZE="$(stat -c %s "$OUT/$NAME.img")"
EXTRACT_SHA256="$(sha256sum "$OUT/$NAME.img" | cut -d' ' -f1)"
printf '{"extract_size": %s, "extract_sha256": "%s"}\n' "$EXTRACT_SIZE" "$EXTRACT_SHA256" > "$OUT/$NAME.img-info.json"
xz -T0 -6 "$OUT/$NAME.img"
(cd "$OUT" && sha256sum "$NAME.img.xz" > "$NAME.img.xz.sha256")
ls -lh "$OUT"
