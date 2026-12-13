"""Wi-Fi, settings backup and power control for the web console.

Privileged commands run through `sudo -n` and are limited by
/etc/sudoers.d/flashduck (installed with the SD card image) to nmcli,
flashduck-netguard and systemctl poweroff/reboot. With `dry=True` nothing
is run and fake data is returned, so the console can be tried on a PC.
"""

from __future__ import annotations

import json
import re
import subprocess
from dataclasses import dataclass, field

NMCLI = "/usr/bin/nmcli"
NETGUARD = "/usr/local/sbin/flashduck-netguard"
SYSTEMCTL = "/usr/bin/systemctl"
WIFI_IFACE = "wlan0"


class SystemError_(RuntimeError):
    """A command failed; the message is shown to the user."""


def split_terse(line: str) -> list[str]:
    """Split one line of `nmcli -t` output: fields are ':'-separated, '\\:' is a literal colon."""
    out, cur, i = [], [], 0
    while i < len(line):
        c = line[i]
        if c == "\\" and i + 1 < len(line):
            cur.append(line[i + 1])
            i += 2
            continue
        if c == ":":
            out.append("".join(cur))
            cur = []
        else:
            cur.append(c)
        i += 1
    out.append("".join(cur))
    return out


def valid_ssid(ssid: str) -> bool:
    return 0 < len(ssid.encode("utf-8")) <= 32 and "\n" not in ssid and "\x00" not in ssid


def valid_psk(psk: str) -> bool:
    return psk == "" or (8 <= len(psk) <= 63 and psk.isascii()) or bool(re.fullmatch(r"[0-9a-fA-F]{64}", psk))


@dataclass
class System:
    dry: bool = False
    _fake: dict = field(default_factory=lambda: {
        "saved": [{"name": "home-wifi", "uuid": "11111111-1111-1111-1111-111111111111", "active": True}],
    })

    # -- helpers -----------------------------------------------------------
    def _run(self, args: list[str], sudo: bool = False, timeout: float = 30) -> str:
        cmd = (["sudo", "-n"] if sudo else []) + args
        try:
            r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        except FileNotFoundError as e:
            raise SystemError_(f"コマンドが見つかりません: {args[0]}") from e
        except subprocess.TimeoutExpired as e:
            raise SystemError_("時間切れになりました") from e
        if r.returncode != 0:
            msg = (r.stderr or r.stdout).strip().splitlines()
            raise SystemError_(msg[-1] if msg else f"失敗しました（{r.returncode}）")
        return r.stdout

    # -- network -----------------------------------------------------------
    def network_status(self) -> dict:
        if self.dry:
            return {"ssid": "home-wifi", "ip": "192.168.0.57", "hostname": "flashduck", "signal": 72}
        ssid, signal = "", None
        for line in self._run([NMCLI, "-t", "-f", "IN-USE,SSID,SIGNAL", "device", "wifi", "list",
                               "--rescan", "no"]).splitlines():
            f = split_terse(line)
            if len(f) >= 3 and f[0] == "*":
                ssid, signal = f[1], int(f[2] or 0)
        ip = self._run(["hostname", "-I"]).split()
        host = self._run(["hostname"]).strip()
        return {"ssid": ssid, "ip": ip[0] if ip else "", "hostname": host, "signal": signal}

    def saved_networks(self) -> list[dict]:
        if self.dry:
            return list(self._fake["saved"])
        out = []
        for line in self._run([NMCLI, "-t", "-f", "NAME,UUID,TYPE,ACTIVE", "connection", "show"]).splitlines():
            f = split_terse(line)
            if len(f) >= 4 and f[2] in ("802-11-wireless", "wifi"):
                out.append({"name": f[0], "uuid": f[1], "active": f[3] == "yes"})
        return out

    def scan(self) -> list[dict]:
        if self.dry:
            return [{"ssid": "home-wifi", "signal": 72, "security": "WPA2"},
                    {"ssid": "office", "signal": 40, "security": "WPA2 WPA3"}]
        seen: dict[str, dict] = {}
        for line in self._run([NMCLI, "-t", "-f", "SSID,SIGNAL,SECURITY", "device", "wifi", "list",
                               "--rescan", "yes"], sudo=True).splitlines():
            f = split_terse(line)
            if len(f) < 3 or not f[0]:
                continue
            sig = int(f[1] or 0)
            if f[0] not in seen or seen[f[0]]["signal"] < sig:
                seen[f[0]] = {"ssid": f[0], "signal": sig, "security": f[2]}
        return sorted(seen.values(), key=lambda n: -n["signal"])

    def add_network(self, ssid: str, psk: str) -> None:
        if not valid_ssid(ssid):
            raise SystemError_("SSID が正しくありません")
        if not valid_psk(psk):
            raise SystemError_("パスワードは 8〜63 文字です（パスワードなしの場合は空欄）")
        if self.dry:
            self._fake["saved"].append({"name": ssid, "uuid": f"fake-{len(self._fake['saved'])}", "active": False})
            return
        args = [NMCLI, "connection", "add", "type", "wifi", "ifname", WIFI_IFACE,
                "con-name", ssid, "ssid", ssid, "connection.autoconnect", "yes"]
        if psk:
            args += ["wifi-sec.key-mgmt", "wpa-psk", "wifi-sec.psk", psk]
        self._run(args, sudo=True)

    def delete_network(self, uuid: str) -> None:
        if not re.fullmatch(r"[0-9a-fA-F-]{8,64}|fake-\d+", uuid):
            raise SystemError_("不正な指定です")
        if self.dry:
            self._fake["saved"] = [n for n in self._fake["saved"] if n["uuid"] != uuid]
            return
        self._run([NMCLI, "connection", "delete", "uuid", uuid], sudo=True)

    def connect_network(self, uuid: str) -> None:
        if not re.fullmatch(r"[0-9a-fA-F-]{8,64}|fake-\d+", uuid):
            raise SystemError_("不正な指定です")
        if self.dry:
            for n in self._fake["saved"]:
                n["active"] = n["uuid"] == uuid
            return
        # Runs in the background: switching networks drops this very connection.
        subprocess.Popen(["sudo", "-n", NMCLI, "connection", "up", "uuid", uuid],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)

    # -- settings backup (flashduck-netguard) ------------------------------
    def guard_status(self) -> dict:
        if self.dry:
            return {"files": [{"name": "90-NM-home.yaml", "size": 280, "good": True, "backup": True,
                               "backup_time": 1765600000}], "available": True}
        try:
            return json.loads(self._run([NETGUARD, "status"], sudo=True))
        except SystemError_:
            return {"files": [], "available": False}

    def guard_backup(self) -> None:
        if not self.dry:
            self._run([NETGUARD, "backup"], sudo=True)

    # -- power -------------------------------------------------------------
    def power(self, what: str) -> None:
        if what not in ("poweroff", "reboot"):
            raise SystemError_("不正な指定です")
        if self.dry:
            return
        subprocess.Popen(["sudo", "-n", SYSTEMCTL, what], start_new_session=True,
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
