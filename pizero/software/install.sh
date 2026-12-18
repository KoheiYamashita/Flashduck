#!/usr/bin/env bash
# Flashduck (Pi Zero 2W build) installer. Run on the Pi: sudo ./install.sh
set -euo pipefail
[ "$(id -u)" -eq 0 ] || { echo "sudo ./install.sh で実行してください"; exit 1; }
USER_NAME="${SUDO_USER:-pi}"
HERE="$(cd "$(dirname "$0")" && pwd)"
CONFIG=/boot/firmware/config.txt; [ -f "$CONFIG" ] || CONFIG=/boot/config.txt

echo "== I2C (PCA9685) =="
raspi-config nonint do_i2c 0

echo "== I2S audio: MAX98357A amp + INMP441 mic =="
# googlevoicehat-soundcard drives a MAX98357A-type amp and an I2S MEMS mic
# on BCLK=GPIO18, LRCLK=GPIO19, DIN=GPIO20 (mic), DOUT=GPIO21 (amp).
grep -q '^dtoverlay=googlevoicehat-soundcard' "$CONFIG" || echo 'dtoverlay=googlevoicehat-soundcard' >> "$CONFIG"
sed -i 's/^dtparam=audio=on/#dtparam=audio=on/' "$CONFIG"

echo "== packages =="
apt-get update -y
apt-get install -y python3-smbus2 python3-pil v4l-utils i2c-tools alsa-utils || apt-get install -y python3-pip python3-pil v4l-utils i2c-tools alsa-utils
python3 -c 'import smbus2' 2>/dev/null || pip3 install --break-system-packages smbus2

echo "== software =="
mkdir -p /opt/flashduck
cp -r "$HERE/flashduck_pi" /opt/flashduck/
chown -R "$USER_NAME" /opt/flashduck
sed "s/^User=.*/User=$USER_NAME/" "$HERE/systemd/flashduck.service" > /etc/systemd/system/flashduck.service
for g in i2c audio video; do getent group "$g" >/dev/null && usermod -aG "$g" "$USER_NAME"; done

echo "== Wi-Fi settings guard and web settings page =="
if [ -d "$HERE/../image/netguard" ]; then
  install -m 755 "$HERE/../image/netguard/flashduck-netguard" /usr/local/sbin/flashduck-netguard
  install -m 644 "$HERE/../image/netguard/"flashduck-netguard-*.{service,path} /etc/systemd/system/
  systemctl enable flashduck-netguard-restore.service flashduck-netguard-backup.path
  /usr/local/sbin/flashduck-netguard backup || true
fi
cat > /etc/sudoers.d/flashduck <<SUDO
$USER_NAME ALL=(root) NOPASSWD: /usr/bin/nmcli, /usr/local/sbin/flashduck-netguard, /usr/bin/systemctl poweroff, /usr/bin/systemctl reboot
SUDO
chmod 440 /etc/sudoers.d/flashduck
visudo -cf /etc/sudoers.d/flashduck
systemctl daemon-reload
systemctl enable flashduck.service

echo
echo "完了。再起動後、スマホで http://$(hostname).local:8080 を開いてください。"
echo "再起動: sudo reboot"
