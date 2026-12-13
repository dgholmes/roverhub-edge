"""The robot's connection mode (cloud / dev) as the bridge sees and asks for it
(schema 0.0.49, SET_CONNECTION_MODE).

Two jobs, both without root:

* **The report** (BridgeRegistration.connection_mode): the mode, whether the
  device is set up for each mode, whether the console's switch is installed,
  and the last switch as scripts/roverhub-mode recorded it. Everything comes
  from files the bridge's user can read: /etc/roverhub/mode (644), the mode
  files beside .env (the bridge's own, 600 -- a key is tested for being
  non-empty and never kept), the staged go2rtc drop-in, /sys/class/net/wg0,
  and /etc/roverhub/mode-last-switch (644). The tunnel's handshake age needs
  root (`wg show`), so it is not reported: the switch checks it itself and a
  stale one comes back as the reason.
* **The request**: `sudo -n /usr/local/sbin/roverhub-mode request <mode>`,
  which install_cloud_mode.sh's sudoers rule allows for exactly `cloud` and
  `dev`. It checks, schedules the switch in its own systemd unit 5 s later
  and returns: the bridge cannot run the switch as its child, because the
  switch restarts the bridge and every process it started.

Design: the root repo's
docs/superpowers/specs/2026-12-13-connection-mode-from-the-console-design.md.
"""
from __future__ import annotations

import asyncio
import logging
import os
import subprocess
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Callable, Optional

logger = logging.getLogger(__name__)

MODES = ("cloud", "dev")
OUTCOMES = ("requested", "switching", "switched", "reverted", "refused")
REASON_MAX = 300  # shared.schemas.bridge_status.MODE_SWITCH_REASON_MAX
# A request checks the tunnel and schedules a unit: seconds, never more.
REQUEST_TIMEOUT_S = 20.0
SUDO_CHECK_TIMEOUT_S = 5.0


@dataclass(frozen=True)
class ModePaths:
    bridge_dir: Path
    mode_file: Path = Path("/etc/roverhub/mode")
    last_switch: Path = Path("/etc/roverhub/mode-last-switch")
    staged_dropin: Path = Path("/etc/roverhub/go2rtc-cloud.conf")
    wg_sysfs: Path = Path("/sys/class/net/wg0")
    mode_bin: Path = Path("/usr/local/sbin/roverhub-mode")


class ModeSwitchRefused(Exception):
    """roverhub-mode refused the request; str() is its one line, for the ack."""


# --- reading files -------------------------------------------------------------

def _read_first_word(path: Path) -> str:
    try:
        with open(path, encoding="utf-8", errors="replace") as f:
            return f.readline().strip()
    except OSError:
        return ""


def current_mode(paths: ModePaths) -> Optional[str]:
    """As scripts/mode_env.sh reads it: the mode word; dev when there is none
    but mode-dev.env exists; None when the device was never moved over (or
    the word is one start_bridge.sh would refuse)."""
    word = _read_first_word(paths.mode_file)
    if not word and (paths.bridge_dir / "mode-dev.env").is_file():
        return "dev"
    return word if word in MODES else None


def _dotenv_value(raw: str) -> str:
    # As roverhub-mode's dotenv_unquote: quotes removed, else an inline
    # comment after a blank dropped, trimmed.
    v = raw.rstrip("\r").lstrip()
    if v[:1] in ("'", '"'):
        q = v[0]
        end = v.find(q, 1)
        return v[1:end] if end > 0 else v[1:]
    for i, ch in enumerate(v):
        if ch == "#" and i > 0 and v[i - 1].isspace():
            v = v[:i]
            break
    return v.strip()


def key_set(path: Path) -> bool:
    """Whether a mode file's last uncommented CLOUD_API_KEY is non-empty.
    The value is tested and dropped: never returned, logged or kept."""
    try:
        lines = path.read_text(encoding="utf-8", errors="replace").splitlines()
    except OSError:
        return False
    found = None
    for line in lines:
        s = line.strip()
        if s.startswith("export "):
            s = s[len("export "):].lstrip()
        name, sep, raw = s.partition("=")
        if sep and name.strip() == "CLOUD_API_KEY" and not s.startswith("#"):
            found = raw
    return found is not None and _dotenv_value(found) != ""


def read_last_switch(path: Path) -> Optional[dict]:
    """The record roverhub-mode leaves (record_switch), as a ModeSwitchRecord
    dict; None when there is none or it does not parse -- never a guess."""
    try:
        text = path.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return None
    fields = {}
    for line in text.splitlines():
        key, sep, value = line.partition("=")
        if sep:
            fields[key.strip()] = value.strip()
    frm, to, outcome = fields.get("from"), fields.get("to"), fields.get("outcome")
    if frm not in MODES or to not in MODES or outcome not in OUTCOMES:
        return None
    try:
        at = datetime.fromtimestamp(int(fields.get("at", "")), tz=timezone.utc)
    except (ValueError, OverflowError, OSError):
        return None
    reason = " ".join(fields.get("reason", "").split())[:REASON_MAX] or None
    return {"from_mode": frm, "to_mode": to, "at": at.isoformat(), "outcome": outcome, "reason": reason}


# --- sudo ------------------------------------------------------------------------

Runner = Callable[..., "subprocess.CompletedProcess[str]"]


def sudo_allows_switch(mode_bin: Path, runner: Runner = subprocess.run) -> bool:
    """Whether sudo lets this process run `roverhub-mode request cloud`
    without a password: the sudoers rule is installed, the script is there,
    and nothing (NoNewPrivileges=) stops sudo. `sudo -n -l <command>` asks
    without running it."""
    if os.name != "posix" or not mode_bin.is_file():
        return False
    try:
        r = runner(["sudo", "-n", "-l", str(mode_bin), "request", "cloud"],
                   capture_output=True, text=True, timeout=SUDO_CHECK_TIMEOUT_S)
    except (OSError, subprocess.SubprocessError):
        return False
    return r.returncode == 0


def _refusal_line(stderr: str, stdout: str) -> str:
    lines = [ln.strip() for ln in (stderr or "").splitlines() if ln.strip()]
    if not lines:
        lines = [ln.strip() for ln in (stdout or "").splitlines() if ln.strip()]
    line = lines[-1] if lines else "roverhub-mode refused the switch and said nothing"
    if line.startswith("roverhub-mode: "):
        line = line[len("roverhub-mode: "):]
    if line.startswith("sudo:"):
        line = (f"{line} -- the console's switch is not installed for this robot "
                f"(re-run scripts/install_cloud_mode.sh on the device)")
    return " ".join(line.split())[:REASON_MAX]


# --- the reader --------------------------------------------------------------------

@dataclass
class ConnectionMode:
    """The bridge's view of its connection mode: report() for every
    registration, request() for SET_CONNECTION_MODE. `console_switch` is
    checked once, by check_console_switch() at start: a re-install restarts
    nothing, and the bridge is restarted by every switch anyway."""

    paths: ModePaths
    runner: Runner = field(default=subprocess.run)
    console_switch: bool = False

    def check_console_switch(self) -> bool:
        self.console_switch = sudo_allows_switch(self.paths.mode_bin, self.runner)
        return self.console_switch

    def mode(self) -> Optional[str]:
        return current_mode(self.paths)

    def report(self) -> dict:
        """BridgeRegistration.connection_mode, as a dict (the registration
        stays a dict, so a device whose shared/ lags still imports)."""
        p = self.paths
        try:
            return {
                "mode": current_mode(p),
                "tunnel_up": p.wg_sysfs.exists(),
                "cloud_installed": p.staged_dropin.is_file() and (p.bridge_dir / "mode-cloud.env").is_file(),
                "cloud_key_set": key_set(p.bridge_dir / "mode-cloud.env"),
                "dev_key_set": key_set(p.bridge_dir / "mode-dev.env"),
                "console_switch": self.console_switch,
                "last_switch": read_last_switch(p.last_switch),
            }
        except Exception:  # noqa: BLE001 -- a registration without it beats none
            logger.exception("connection mode report failed")
            return {"mode": None, "tunnel_up": False, "cloud_installed": False, "cloud_key_set": False,
                    "dev_key_set": False, "console_switch": False, "last_switch": None}

    async def request(self, mode: str) -> str:
        """Ask roverhub-mode for a switch to `mode`. Returns its one line on
        success (the switch is scheduled, not done); raises
        ModeSwitchRefused with its reason otherwise."""
        if mode not in MODES:
            raise ModeSwitchRefused(f"unknown mode {mode!r}")
        argv = ["sudo", "-n", str(self.paths.mode_bin), "request", mode]
        try:
            r = await asyncio.to_thread(self.runner, argv, capture_output=True, text=True,
                                        timeout=REQUEST_TIMEOUT_S)
        except subprocess.TimeoutExpired:
            raise ModeSwitchRefused(f"roverhub-mode did not answer within {REQUEST_TIMEOUT_S:g} s") from None
        except (OSError, subprocess.SubprocessError) as exc:
            raise ModeSwitchRefused(f"could not run roverhub-mode: {exc}") from None
        if r.returncode != 0:
            raise ModeSwitchRefused(_refusal_line(r.stderr, r.stdout))
        out = [ln.strip() for ln in (r.stdout or "").splitlines() if ln.strip()]
        line = out[-1] if out else f"switching to {mode}"
        logger.warning("connection mode: %s (roverhub-mode request %s)", line, mode)
        return line
