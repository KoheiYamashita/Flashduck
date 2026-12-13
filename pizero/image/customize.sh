#!/bin/bash
# Runs INSIDE the Raspberry Pi OS root filesystem (chroot) while the image is built.
set -euxo pipefail
export DEBIAN_FRONTEND=noninteractive

# Do not start services while packages install inside the chroot.
printf '#!/bin/sh\nexit 101\n' > /usr/sbin/policy-rc.d
chmod +x /usr/sbin/policy-rc.d

apt-get update
apt-get install -y --no-install-recommends python3-smbus2 i2c-tools alsa-utils avahi-daemon

# Service account for the controller (no login).
id flashduck >/dev/null 2>&1 || useradd --system --create-home --home-dir /var/lib/flashduck \
    --shell /usr/sbin/nologin flashduck
for g in i2c audio video gpio; do getent group "$g" >/dev/null && usermod -aG "$g" flashduck; done

# Load the I2C device driver at boot.
echo i2c-dev > /etc/modules-load.d/flashduck-i2c.conf

# Software + autostart.
chown -R root:root /opt/flashduck
sed -e 's/^User=.*/User=flashduck/' \
    -e '/^WorkingDirectory=/a Environment=FLASHDUCK_CONFIG=/var/lib/flashduck/config.json' \
    /tmp/flashduck.service > /etc/systemd/system/flashduck.service
systemctl enable flashduck.service
systemctl enable avahi-daemon.service || true

# Wi-Fi settings guard: back up netplan files whenever they change and put
# them back at boot if a power cut left them empty.
install -m 755 /tmp/netguard/flashduck-netguard /usr/local/sbin/flashduck-netguard
install -m 644 /tmp/netguard/flashduck-netguard-restore.service \
    /tmp/netguard/flashduck-netguard-backup.service \
    /tmp/netguard/flashduck-netguard-backup.path /etc/systemd/system/
systemctl enable flashduck-netguard-restore.service flashduck-netguard-backup.path

# Default hostname so the console is at http://flashduck.local:8080
# (Raspberry Pi Imager's OS customisation can still override it).
echo flashduck > /etc/hostname
sed -i 's/^127\.0\.1\.1.*/127.0.1.1\tflashduck/' /etc/hosts

apt-get clean
rm -rf /var/lib/apt/lists/*
rm -f /usr/sbin/policy-rc.d
