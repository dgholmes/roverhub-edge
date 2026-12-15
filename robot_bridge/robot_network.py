"""Saved WiFi as the bridge sees and asks for it (schema 0.0.52: SAVE_WIFI,
FORGET_WIFI, SWITCH_WIFI, and NetworkReport's saved_wifi, wifi_key,
wifi_last_change, failover_installed and console_wifi).

Two jobs, both without root, and never a secret:

* **The report**, read by network_status in its worker thread: the WiFi
  profiles NetworkManager holds (`nmcli connection show`, which needs no root
  for names and SSIDs), who added each from the console (the root helper's
  sidecar /etc/roverhub/wifi-saved.json, 0644), the robot's public WiFi key
  (/etc/roverhub/wifi-key.pub, 0644 -- the private half is root's and the
  bridge never reads it), the last switch (/etc/roverhub/wifi-last-change,
  0644) and whether the fail-over watchdog runs. `console_wifi` is whether
  sudo lets this bridge ask the helper at all, checked once at start.
* **The request**: `sudo -n /usr/local/sbin/roverhub-net request`, with the
  request as ONE JSON object on stdin -- never argv, so no SSID or sealed
  password reaches the process list or the sudo log. The helper answers one
  JSON line: {ok, code?, message, ...}. The bridge never decrypts anything:
  the sealed blob passes through untouched.

Spec: the root repo's
docs/superpowers/specs/2026-12-14-robot-network-status-wifi-and-hotspot-design.md §8.
The helper's contract: scripts/roverhub-net.
"""
from __future__ import annotations

import asyncio
import base64
import binascii
import hashlib
import json
import logging
import os
import re
import subprocess
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Optional

logger = logging.getLogger(__name__)

# The helper bounds its own slowest op (scan) at 12 s.
REQUEST_TIMEOUT_S = 20.0
SUDO_CHECK_TIMEOUT_S = 5.0
NMCLI_TIMEOUT_S = 3.0
SYSTEMCTL_TIMEOUT_S = 2.0
REASON_MAX = 300
FAILOVER_UNIT = "roverhub-net-failover"
WIFI_NM_TYPE = "802-11-wireless"
# The helper names its own profiles so (scripts/roverhub-net OWN_PROFILE).
OWN_PROFILE = re.compile(r"roverhub-wifi-[0-9]+")
CODE_RE = re.compile(r"REJECTED_[A-Z_]+")

UNAVAILABLE = "REJECTED_WIFI_UNAVAILABLE"
NOT_SET_UP = "not set up for changing networks from the console — guide 28 §2"

# Keys whose values are never printed, at any depth of a logged payload
# (matched in any case).
SECRET_KEYS = frozenset({"sealed", "password", "psk"})
# The commands handed to roverhub-net (0.0.52). SAVE_WIFI carries a sealed
# password, so their params never travel in an ack in full: command_sender
# and command_intake both cut them with params_for_ack.
WIFI_COMMAND_TYPES = frozenset({"SAVE_WIFI", "FORGET_WIFI", "SWITCH_WIFI"})


@dataclass(frozen=True)
class NetPaths:
    net_bin: Path = Path("/usr/local/sbin/roverhub-net")
    key_pub: Path = Path("/etc/roverhub/wifi-key.pub")
    saved: Path = Path("/etc/roverhub/wifi-saved.json")
    last_change: Path = Path("/etc/roverhub/wifi-last-change")


class WifiRefused(Exception):
    """The change was refused. `code` is REJECTED_*; str() is the ack's
    failure_reason, "<code>: <words>", and never carries a secret."""

    def __init__(self, code: str, message: str):
        self.code = code
        self.message = message
        super().__init__(f"{code}: {message}")


Runner = Callable[..., "subprocess.CompletedProcess[str]"]


# --- pure helpers ---------------------------------------------------------------------

def _split_terse(line: str) -> list[str]:
    """One `nmcli -t` line into fields: ':' separates, '\\:' and '\\\\' are
    escaped literals."""
    fields, cur, i = [], [], 0
    while i < len(line):
        ch = line[i]
        if ch == "\\" and i + 1 < len(line):
            cur.append(line[i + 1])
            i += 2
            continue
        if ch == ":":
            fields.append("".join(cur))
            cur = []
        else:
            cur.append(ch)
        i += 1
    fields.append("".join(cur))
    return fields


def parse_scan(text: str) -> dict[str, int]:
    """`nmcli -t -f IN-USE,SSID,SIGNAL,FREQ dev wifi list --rescan no` ->
    {ssid: strongest signal}. Hidden (unnamed) networks are left out."""
    seen: dict[str, int] = {}
    for line in (text or "").splitlines():
        f = _split_terse(line)
        if len(f) < 3 or not f[1]:
            continue
        try:
            signal = int(f[2].strip())
        except ValueError:
            continue
        if 0 <= signal <= 100 and signal > seen.get(f[1], -1):
            seen[f[1]] = signal
    return seen


def _clean(text: Any) -> str:
    return " ".join(str(text).split())[:REASON_MAX]


def _withhold(obj: Any) -> Any:
    if isinstance(obj, dict):
        return {k: ("withheld" if isinstance(k, str) and k.lower() in SECRET_KEYS else _withhold(v))
                for k, v in obj.items()}
    if isinstance(obj, list):
        return [_withhold(v) for v in obj]
    return obj


def payload_for_log(payload: bytes) -> str:
    """A command payload as it may be logged: every sealed / password value
    withheld. A payload that does not parse and names one is not printed."""
    try:
        data = json.loads(payload)
    except (TypeError, ValueError):
        data = None
    if isinstance(data, (dict, list)):
        return repr(json.dumps(_withhold(data))[:2000])
    raw = payload if isinstance(payload, (bytes, bytearray)) else str(payload).encode("utf-8", "replace")
    if any(k.encode() in bytes(raw).lower() for k in SECRET_KEYS):
        return f"<{len(raw)} bytes withheld: it may carry a secret>"
    return repr(bytes(raw[:2000]))


def params_for_ack(params: Any) -> Optional[dict]:
    """A WiFi command's params as every stage event may carry them: ssid,
    security and hidden only; a sealed password is "withheld"."""
    if not isinstance(params, dict):
        return None
    out = {k: params[k] for k in ("ssid", "security", "hidden") if k in params}
    if "sealed" in params:
        out["sealed"] = "withheld"
    return out


# --- the reader and requester ---------------------------------------------------------

@dataclass
class RobotNetwork:
    """The bridge's view of saved WiFi. Reads (saved, wifi_key, last_change,
    failover_installed) are synchronous and meant for network_status's worker
    thread; request() is a coroutine that offloads the helper. `console_wifi`
    is checked once, by check_console_wifi() at start: a re-install restarts
    the bridge anyway."""

    paths: NetPaths = field(default_factory=NetPaths)
    runner: Runner = field(default=subprocess.run)
    console_wifi: bool = False
    # uuid -> (ssid, mode): a profile's SSID is read once, not every 10 s.
    _profiles: dict = field(default_factory=dict, repr=False)

    # sudo --------------------------------------------------------------------

    def check_console_wifi(self) -> bool:
        """Whether sudo lets this process run `roverhub-net request` without
        a password: the helper is installed and the sudoers rule is in place.
        `sudo -n -l <command>` asks without running it."""
        self.console_wifi = False
        if os.name != "posix" or not self.paths.net_bin.is_file():
            return False
        try:
            r = self.runner(["sudo", "-n", "-l", self.paths.net_bin.as_posix(), "request"],
                            capture_output=True, text=True, timeout=SUDO_CHECK_TIMEOUT_S)
        except (OSError, subprocess.SubprocessError):
            return False
        self.console_wifi = r.returncode == 0
        return self.console_wifi

    # files -------------------------------------------------------------------

    def wifi_key(self) -> Optional[dict]:
        """{kid, spki_b64} from wifi-key.pub (base64 SPKI DER, or PEM). The
        kid is the first 16 hex of SHA-256 over the DER, as the helper
        derives it. None when there is no key or it does not decode."""
        try:
            text = self.paths.key_pub.read_text(encoding="ascii", errors="strict")
        except (OSError, UnicodeDecodeError):
            return None
        body = "".join(ln.strip() for ln in text.splitlines() if ln.strip() and not ln.startswith("-----"))
        try:
            der = base64.b64decode(body, validate=True)
        except (binascii.Error, ValueError):
            return None
        if len(der) < 26 or der[0] != 0x30:   # not a DER SEQUENCE
            return None
        return {"kid": hashlib.sha256(der).hexdigest()[:16], "spki_b64": base64.b64encode(der).decode("ascii")}

    def last_change(self) -> Optional[dict]:
        """The helper's last switch record, as a WifiChangeRecord dict; None
        when there is none or it does not validate -- never a guess."""
        try:
            data = json.loads(self.paths.last_change.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return None
        try:
            from shared.schemas.bridge_status import WifiChangeRecord
        except ImportError:  # shared/ older than 0.0.52
            return None
        try:
            return WifiChangeRecord.model_validate(data).model_dump(mode="json")
        except Exception:  # noqa: BLE001 -- a bad record is not reported
            return None

    def _sidecar(self) -> dict:
        try:
            data = json.loads(self.paths.saved.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return {}
        nets = data.get("networks") if isinstance(data, dict) else None
        return nets if isinstance(nets, dict) else {}

    # commands ----------------------------------------------------------------

    def _run(self, argv: list[str], timeout: float) -> Optional[str]:
        try:
            r = self.runner(argv, capture_output=True, text=True, timeout=timeout, check=False)
        except (OSError, subprocess.SubprocessError) as exc:
            logger.debug("%s failed: %s", argv[0], type(exc).__name__)
            return None
        return (r.stdout or "") if r.returncode == 0 else None

    def failover_installed(self) -> Optional[bool]:
        """Whether the fail-over watchdog (guide 21 §6) is running. None:
        systemctl could not be asked."""
        try:
            r = self.runner(["systemctl", "is-active", "--quiet", FAILOVER_UNIT],
                            capture_output=True, text=True, timeout=SYSTEMCTL_TIMEOUT_S, check=False)
        except (OSError, subprocess.SubprocessError):
            return None
        return r.returncode == 0

    def _profile(self, uuid: str) -> Optional[tuple[str, str]]:
        cached = self._profiles.get(uuid)
        if cached is not None:
            return cached
        text = self._run(["nmcli", "-t", "-f", "802-11-wireless.ssid,802-11-wireless.mode",
                          "connection", "show", "uuid", uuid], NMCLI_TIMEOUT_S)
        if text is None:
            return None
        values = {}
        for line in text.splitlines():
            name, sep, rest = line.partition(":")
            if sep:
                values[name] = ":".join(_split_terse(rest))
        ssid = values.get("802-11-wireless.ssid", "")
        if not ssid:
            return None
        self._profiles[uuid] = (ssid, values.get("802-11-wireless.mode", ""))
        return self._profiles[uuid]

    def saved(self, scan: Optional[dict[str, int]]) -> Optional[list[dict]]:
        """The device's saved WiFi, one entry per SSID, as SavedWifi dicts.
        `scan` is network_status's own `--rescan no` list ({ssid: signal});
        None when it is unknown, and then nothing reads as in range. None
        when NetworkManager did not answer.

        `own_ap`: a profile tried last (autoconnect-priority below 0) -- spec
        §8.4's rover_WIFI, the robot's own WiFi with no internet. A profile
        in AP mode is this device's own setup hotspot (Phase 3), not a
        network it joins, and is left out."""
        text = self._run(["nmcli", "-t", "-f", "NAME,UUID,TYPE,ACTIVE,AUTOCONNECT-PRIORITY", "connection", "show"],
                         NMCLI_TIMEOUT_S)
        if text is None:
            return None
        sidecar = self._sidecar()
        merged: dict[str, dict] = {}
        live = set()
        for line in text.splitlines():
            f = _split_terse(line)
            if len(f) != 5 or f[2] != WIFI_NM_TYPE:
                continue
            name, uuid, _type, active, priority = f
            live.add(uuid)
            prof = self._profile(uuid)
            if prof is None:
                continue
            ssid, mode = prof
            if mode == "ap":
                continue
            try:
                tried_last = int(priority.strip()) < 0
            except ValueError:
                tried_last = False
            entry = merged.setdefault(ssid, {
                "ssid": ssid, "in_use": False, "in_range": False, "signal_pct": None, "own_ap": False,
                "added_by": None, "added_at": None, "by_hand": True})
            entry["in_use"] = entry["in_use"] or active == "yes"
            entry["own_ap"] = entry["own_ap"] or tried_last
            side = sidecar.get(name)
            if OWN_PROFILE.fullmatch(name) and isinstance(side, dict) and side.get("ssid") == ssid:
                entry["by_hand"] = False
                by, at = side.get("added_by"), side.get("added_at")
                entry["added_by"] = by if isinstance(by, str) else None
                entry["added_at"] = at if isinstance(at, str) else None
        for uuid in set(self._profiles) - live:
            del self._profiles[uuid]
        for ssid, entry in merged.items():
            signal = (scan or {}).get(ssid)
            if signal is not None:
                entry["in_range"], entry["signal_pct"] = True, signal
        return sorted(merged.values(), key=lambda e: (not e["in_use"], not e["in_range"],
                                                      -(e["signal_pct"] or 0), e["ssid"]))

    # the helper --------------------------------------------------------------

    async def request(self, op: dict) -> dict:
        """Ask the helper for `op`, as JSON on stdin. Returns its reply when
        ok; raises WifiRefused otherwise: the helper's own code passes
        through, and anything else (sudo, a timeout, a reply that is not its
        JSON) is REJECTED_WIFI_UNAVAILABLE with fixed words. Nothing of the
        request is ever logged or put in the exception."""
        argv = ["sudo", "-n", self.paths.net_bin.as_posix(), "request"]
        stdin = json.dumps(op)
        try:
            r = await asyncio.to_thread(self.runner, argv, input=stdin, capture_output=True, text=True,
                                        timeout=REQUEST_TIMEOUT_S, check=False)
        except subprocess.TimeoutExpired:
            raise WifiRefused(UNAVAILABLE, f"the network helper did not answer within {REQUEST_TIMEOUT_S:g} s"
                              ) from None
        except (OSError, subprocess.SubprocessError):
            raise WifiRefused(UNAVAILABLE, "the network helper could not be run") from None
        reply = None
        lines = [ln for ln in (r.stdout or "").splitlines() if ln.strip()]
        if lines:
            try:
                reply = json.loads(lines[-1])
            except ValueError:
                reply = None
        if isinstance(reply, dict) and reply.get("ok") is True and r.returncode == 0:
            return reply
        if isinstance(reply, dict) and reply.get("ok") is False:
            code = reply.get("code")
            if isinstance(code, str) and CODE_RE.fullmatch(code):
                raise WifiRefused(code, _clean(reply.get("message") or "the network helper refused"))
        if (r.stderr or "").lstrip().startswith("sudo:"):
            raise WifiRefused(UNAVAILABLE, NOT_SET_UP)
        logger.warning("roverhub-net %s: exit %s with no usable answer", op.get("op"), r.returncode)
        raise WifiRefused(UNAVAILABLE, "the network helper failed")
