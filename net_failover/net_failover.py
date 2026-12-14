#!/usr/bin/env python3
"""WiFi first, LTE as a hot standby: switch the device's internet route fast.

Installed on an edge device as /usr/local/sbin/roverhub-net-failover and run by
roverhub-net-failover.service (scripts/install_net_failover.sh; guide 21).

WHY. The bridge's cloud-loss policy (robot_bridge/cloud_loss.py) ends a running
mission 10 s after it notices the broker link is gone. In a stairwell or an
elevator the WiFi stays *associated* while passing almost nothing, so
NetworkManager never fails over, and the bridge itself only notices a silent
link after up to ~2x MQTT_KEEPALIVE_S. Something has to notice within seconds
and move the traffic to LTE, then move it back once the WiFi is good again.

HOW. Every PROBE_INTERVAL_S it pings, at the same time:
  * through the WiFi interface (`ping -I`): WIFI_PROBE_TARGETS, where the word
    `gateway` means the WiFi's own default gateway;
  * through the LTE interface: LTE_PROBE_TARGETS (public addresses).
It owns ONE route, `default ... metric PREFERRED_METRIC` (10), above every
route NetworkManager / networkd installs (600 WiFi, 100 USB tethering, 700
modem), and points it at whichever link should carry traffic now:

  on WiFi -> LTE  when WiFi has failed FAIL_AFTER probes in a row and LTE is
                  answering (no point moving onto a link that is also dead)
  on LTE -> WiFi  when WiFi has answered RECOVER_AFTER probes in a row, or
                  sooner if WiFi answers while LTE has failed FAIL_AFTER in a row

Probing both always costs ~15 MB a day of LTE data; it is what lets it refuse a
dead standby and come back early from one.

CLOUD MODE (WIFI_REQUIRE_WG_HANDSHAKE=wg0, off by default). A ping to the
server proves ICMP gets through, not WireGuard's UDP: a customer WiFi that
blocks UDP but passes ping would keep the device on a WiFi with no broker and
no video. So while on WiFi it also needs the tunnel's newest handshake to be
younger than WG_HANDSHAKE_MAX_AGE_S (180; WireGuard re-handshakes every 2 min
while traffic flows, and PersistentKeepalive 25 keeps it flowing). A handshake
older than that counts as a failed WiFi probe. It is judged only after the
device has been on WiFi that long itself, so a fresh start, or a handshake
made over LTE just before coming back, is given time. WireGuard's traffic
follows the default route, so on LTE nothing says whether the WiFi passes UDP:
after a failover the handshake caused, WiFi is not taken back for
WG_UDP_BLOCKED_HOLD_S (600) rather than flapping every few minutes. When `wg`
cannot be read (no such interface) the check is skipped, not failed: a missing
tunnel is not the WiFi's fault, and LTE would not fix it.

The robot's own links (ROBOT_SUBNETS: the robot at 192.168.5.x, the Jetson's
lidar at 192.168.1.x) are never touched: they have no default route, and an
interface with an address there is never taken for LTE.

THE WIFI CHECK (WIFI_CHECK, default `ping`). With `reach` -- which
scripts/install_robot_network.sh turns on, and saved WiFi from the console
needs -- WiFi is good when a TCP handshake through the WiFi interface reaches
a console (reach.py, the one check: the broker itself on the LAN, or the
server's public 443 when the broker is inside the tunnel). The gateway ping
still runs and is logged, but does not decide. The TCP check runs alongside
the pings; its 2 s bound (spec 8.4) makes a round on a WiFi that drops
everything about 2 s, so failing over takes about 6 s with FAIL_AFTER=3
instead of 3 s -- still inside the bridge's 10 s cloud-loss grace. A check
still running after that counts as failed. When no console address
can be read (no CLOUD_MQTT_URL, or a tunnel broker with no Endpoint), the ping
decides that round. Cloud mode's handshake check applies on top of either.
As root, reach.py is loaded from /usr/local/lib/roverhub/reach.py only, so a
missing copy leaves the ping deciding, with an error in the journal.

It never touches NetworkManager or netplan, so it works the same on the Jetson
(NetworkManager) and the Pi (networkd). Stopping the service removes its route,
which hands routing straight back to the system's own defaults.

  roverhub-net-failover            run (as root, from the unit)
  roverhub-net-failover --check    detect, probe once, print what it would do;
                                   changes nothing, needs no root except ping
  roverhub-net-failover --status   print the running service's last state

Settings come from the environment (the unit's EnvironmentFile,
/etc/roverhub-net-failover.conf); see deploy/net-failover.conf.example. When
/etc/roverhub/mode reads `cloud`, /etc/roverhub-net-failover.cloud.conf (the
server checks, written by scripts/install_cloud_mode.sh) is laid over them;
`roverhub-mode` restarts this service on every switch.
"""
from __future__ import annotations

import argparse
import importlib.util
import ipaddress
import json
import logging
import os
import signal
import subprocess
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Dict, List, Optional, Sequence

logger = logging.getLogger("roverhub-net-failover")

WIFI = "wifi"
LTE = "lte"

# Interfaces that are never the LTE link, whatever routes they carry.
_NEVER_LTE_PREFIXES = ("lo", "tailscale", "wg", "docker", "br-", "veth", "virbr", "zt", "can", "dummy")


# --------------------------------------------------------------------------- config

@dataclass
class Settings:
    wifi_iface: str = ""            # "" = detect
    lte_iface: str = ""             # "" = detect
    wifi_probe_targets: List[str] = field(default_factory=lambda: ["gateway"])
    lte_probe_targets: List[str] = field(default_factory=lambda: ["1.1.1.1", "8.8.8.8"])
    probe_interval_s: float = 1.0
    probe_timeout_s: int = 1
    fail_after: int = 3
    recover_after: int = 10
    preferred_metric: int = 10
    robot_subnets: List[str] = field(default_factory=lambda: ["192.168.5.0/24", "192.168.1.0/24"])
    state_file: str = "/run/roverhub-net-failover.json"
    wifi_require_wg_handshake: str = ""   # "" = off; else the WireGuard interface (wg0)
    wg_handshake_max_age_s: int = 180
    wg_udp_blocked_hold_s: int = 600
    wifi_check: str = "ping"              # "ping" (a target answers) | "reach" (reach.py: TCP to a console)

    @classmethod
    def from_env(cls, env: Optional[Dict[str, str]] = None) -> "Settings":
        env = dict(os.environ if env is None else env)
        s = cls()

        def words(name: str, default: List[str]) -> List[str]:
            raw = env.get(name)
            return default if raw is None or not raw.strip() else raw.split()

        def number(name: str, default, kind, low, high):
            raw = env.get(name, "").strip()
            if not raw:
                return default
            try:
                value = kind(raw)
            except ValueError:
                raise ValueError(f"{name} must be a number, got {raw!r}") from None
            if not low <= value <= high:
                raise ValueError(f"{name} must be in {low}..{high}, got {value}")
            return value

        s.wifi_iface = env.get("WIFI_IFACE", "").strip()
        s.lte_iface = env.get("LTE_IFACE", "").strip()
        s.wifi_probe_targets = words("WIFI_PROBE_TARGETS", s.wifi_probe_targets)
        s.lte_probe_targets = words("LTE_PROBE_TARGETS", s.lte_probe_targets)
        s.probe_interval_s = number("PROBE_INTERVAL_S", s.probe_interval_s, float, 0.2, 10)
        s.probe_timeout_s = number("PROBE_TIMEOUT_S", s.probe_timeout_s, int, 1, 5)
        s.fail_after = number("FAIL_AFTER", s.fail_after, int, 1, 30)
        s.recover_after = number("RECOVER_AFTER", s.recover_after, int, 1, 300)
        s.preferred_metric = number("PREFERRED_METRIC", s.preferred_metric, int, 1, 99)
        s.robot_subnets = words("ROBOT_SUBNETS", s.robot_subnets)
        for net in s.robot_subnets:
            try:
                ipaddress.ip_network(net, strict=False)
            except ValueError:
                raise ValueError(f"ROBOT_SUBNETS: {net!r} is not a network") from None
        s.state_file = env.get("STATE_FILE", s.state_file).strip() or s.state_file
        s.wifi_require_wg_handshake = env.get("WIFI_REQUIRE_WG_HANDSHAKE", "").strip()
        if s.wifi_require_wg_handshake and not s.wifi_require_wg_handshake.replace("-", "").replace("_", "").isalnum():
            raise ValueError(f"WIFI_REQUIRE_WG_HANDSHAKE must be an interface name, got {s.wifi_require_wg_handshake!r}")
        s.wg_handshake_max_age_s = number("WG_HANDSHAKE_MAX_AGE_S", s.wg_handshake_max_age_s, int, 60, 900)
        s.wg_udp_blocked_hold_s = number("WG_UDP_BLOCKED_HOLD_S", s.wg_udp_blocked_hold_s, int, 0, 3600)
        s.wifi_check = env.get("WIFI_CHECK", "").strip() or s.wifi_check
        if s.wifi_check not in ("ping", "reach"):
            raise ValueError(f"WIFI_CHECK must be ping or reach, got {s.wifi_check!r}")
        return s


# --------------------------------------------------------------------------- routes

@dataclass(frozen=True)
class Route:
    dev: str
    via: Optional[str]
    metric: int


def parse_default_routes(text: str) -> List[Route]:
    """`ip -4 route show default` output -> routes. A missing metric is 0."""
    routes = []
    for line in text.splitlines():
        parts = line.split()
        if not parts or parts[0] != "default":
            continue
        fields = {}
        for key in ("via", "dev", "metric"):
            if key in parts:
                i = parts.index(key)
                if i + 1 < len(parts):
                    fields[key] = parts[i + 1]
        if "dev" not in fields:
            continue
        try:
            metric = int(fields.get("metric", "0"))
        except ValueError:
            continue
        routes.append(Route(dev=fields["dev"], via=fields.get("via"), metric=metric))
    return routes


def parse_iface_addrs(text: str) -> Dict[str, List[str]]:
    """`ip -4 -o addr show` output -> {iface: ["10.0.12.4", ...]}."""
    addrs: Dict[str, List[str]] = {}
    for line in text.splitlines():
        parts = line.split()
        if len(parts) >= 4 and parts[2] == "inet":
            addrs.setdefault(parts[1], []).append(parts[3].split("/")[0])
    return addrs


def system_routes(routes: Sequence[Route], ours: int) -> List[Route]:
    """The routes the system put there, i.e. everything except our own metric."""
    return [r for r in routes if r.metric != ours]


def route_for(routes: Sequence[Route], dev: str) -> Optional[Route]:
    """The system's best default route through `dev`, if it has one."""
    mine = sorted((r for r in routes if r.dev == dev), key=lambda r: r.metric)
    return mine[0] if mine else None


def in_subnets(addr: str, subnets: Sequence[str]) -> bool:
    try:
        ip = ipaddress.ip_address(addr)
    except ValueError:
        return False
    return any(ip in ipaddress.ip_network(n, strict=False) for n in subnets)


def detect_lte(routes: Sequence[Route], addrs: Dict[str, List[str]], wifi: str,
               robot_subnets: Sequence[str]) -> Optional[str]:
    """The interface that is the LTE link: one with a default route that is not
    the WiFi, not a tunnel/bridge, and not on a robot subnet. Modem-looking
    names win (wwan*, usb*, enx*, ww*), then the lowest metric."""
    candidates = []
    for r in routes:
        if r.dev == wifi or r.dev.startswith(_NEVER_LTE_PREFIXES):
            continue
        if any(in_subnets(a, robot_subnets) for a in addrs.get(r.dev, [])):
            continue
        modem_like = r.dev.startswith(("wwan", "ww", "usb", "enx", "rmnet", "mbim", "qmi"))
        candidates.append((0 if modem_like else 1, r.metric, r.dev))
    return sorted(candidates)[0][2] if candidates else None


def detect_wifi(sys_class_net: Path = Path("/sys/class/net")) -> Optional[str]:
    try:
        names = sorted(p.name for p in sys_class_net.iterdir())
    except OSError:
        return None
    for name in names:
        if (sys_class_net / name / "wireless").exists() or (sys_class_net / name / "phy80211").exists():
            return name
    return None


# --------------------------------------------------------------------------- decision

class Decider:
    """The hysteresis, and nothing else: fed one (wifi_ok, lte_ok) per probe
    round, answers which link should carry traffic. Starts on WiFi."""

    def __init__(self, fail_after: int, recover_after: int) -> None:
        self.fail_after = fail_after
        self.recover_after = recover_after
        self.mode = WIFI
        self.wifi_fails = 0
        self.wifi_goods = 0
        self.lte_fails = 0
        self.reason = "start"

    def update(self, wifi_ok: bool, lte_ok: bool) -> str:
        if wifi_ok:
            self.wifi_goods += 1
            self.wifi_fails = 0
        else:
            self.wifi_fails += 1
            self.wifi_goods = 0
        self.lte_fails = 0 if lte_ok else self.lte_fails + 1

        if self.mode == WIFI:
            if self.wifi_fails >= self.fail_after and lte_ok:
                self.mode = LTE
                self.reason = f"WiFi failed {self.wifi_fails} probes in a row, LTE answering"
        else:
            if self.wifi_goods >= self.recover_after:
                self.mode = WIFI
                self.reason = f"WiFi answered {self.wifi_goods} probes in a row"
            elif wifi_ok and self.lte_fails >= self.fail_after:
                self.mode = WIFI
                self.reason = f"LTE failed {self.lte_fails} probes in a row, WiFi answering"
        return self.mode


def parse_latest_handshakes(text: str) -> int:
    """`wg show <iface> latest-handshakes` output ("<peer key>\t<unix time>" per
    peer) -> the newest handshake's unix time, 0 if no peer has ever had one."""
    newest = 0
    for line in text.splitlines():
        parts = line.split()
        if len(parts) >= 2:
            try:
                newest = max(newest, int(parts[-1]))
            except ValueError:
                continue
    return newest


class HandshakeGate:
    """Cloud mode's second WiFi test (WIFI_REQUIRE_WG_HANDSHAKE): turns the
    WiFi's ping result into "ok" only if the WireGuard tunnel is shaking hands
    too. Pure: fed the current mode, the ping result, the newest handshake
    (unix time; 0 = never; None = `wg` could not be read) and the time."""

    def __init__(self, max_age_s: float, hold_s: float) -> None:
        self.max_age_s = max_age_s
        self.hold_s = hold_s
        self.wifi_since: Optional[float] = None
        self.blocked_until = 0.0
        self.stale = False

    def wifi_ok(self, mode: str, ping_ok: bool, latest: Optional[int], now: float) -> bool:
        if mode == WIFI:
            if self.wifi_since is None:
                self.wifi_since = now
            self.stale = False
            if not ping_ok or latest is None:
                return ping_ok
            if now - self.wifi_since < self.max_age_s:
                return True     # not on WiFi long enough to judge the tunnel
            if latest > 0 and now - latest <= self.max_age_s:
                return True
            self.stale = True   # ping passes, the tunnel's UDP does not
            return False
        self.wifi_since = None
        if now < self.blocked_until:
            return False        # it passed ping before, and still blocked UDP
        return ping_ok

    def switched(self, old: Optional[str], new: str, now: float) -> None:
        if old == WIFI and new == LTE and self.stale:
            self.blocked_until = now + self.hold_s

    def describe(self, latest: Optional[int], now: float) -> str:
        if latest is None:
            return "unreadable (check skipped)"
        if latest == 0:
            return "never"
        return f"{now - latest:.0f} s ago"


def read_latest_handshake(iface: str) -> Optional[int]:
    """The newest handshake on `iface` (needs root), or None if `wg` failed."""
    try:
        result = run(["wg", "show", iface, "latest-handshakes"])
    except (OSError, subprocess.TimeoutExpired):
        return None
    if result.returncode != 0:
        return None
    return parse_latest_handshakes(result.stdout)


@dataclass(frozen=True)
class Want:
    """The route we want to own: through `dev` (via `via`), or none at all."""
    dev: Optional[str]
    via: Optional[str] = None


def want_route(mode: str, wifi_route: Optional[Route], lte_route: Optional[Route]) -> Want:
    """Our route for this mode. A link with no system route of its own cannot
    carry traffic, so fall to the other; with neither, own nothing."""
    first, second = (lte_route, wifi_route) if mode == LTE else (wifi_route, lte_route)
    for r in (first, second):
        if r is not None:
            return Want(r.dev, r.via)
    return Want(None)


def current_ours(routes: Sequence[Route], metric: int) -> Want:
    for r in routes:
        if r.metric == metric:
            return Want(r.dev, r.via)
    return Want(None)


def route_commands(want: Want, have: Want, metric: int) -> List[List[str]]:
    """The `ip` commands that make our route `want`, given it is `have`.
    Nothing when they already match, so a steady state makes no route churn
    (every route change wakes Tailscale's link monitor)."""
    if want == have:
        return []
    if want.dev is None:
        return [["ip", "-4", "route", "del", "default", "metric", str(metric)]]
    cmd = ["ip", "-4", "route", "replace", "default"]
    if want.via:
        cmd += ["via", want.via]
    cmd += ["dev", want.dev, "metric", str(metric)]
    return [cmd]


# --------------------------------------------------------------------------- the system

def run(cmd: Sequence[str], timeout: float = 5) -> subprocess.CompletedProcess:
    return subprocess.run(list(cmd), capture_output=True, text=True, timeout=timeout)


def read_routes() -> List[Route]:
    return parse_default_routes(run(["ip", "-4", "route", "show", "default"]).stdout)


def read_addrs() -> Dict[str, List[str]]:
    return parse_iface_addrs(run(["ip", "-4", "-o", "addr", "show"]).stdout)


def probe_many(jobs: Dict[str, List[List[str]]], timeout_s: int) -> Dict[str, bool]:
    """Run every ping at once; a group is ok if any of its pings answered.
    All at once so a round costs one timeout, not one per target."""
    procs = []
    for group, cmds in jobs.items():
        for cmd in cmds:
            try:
                procs.append((group, subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)))
            except OSError:
                pass
    ok = {group: False for group in jobs}
    deadline = time.monotonic() + timeout_s + 1
    for group, proc in procs:
        try:
            if proc.wait(timeout=max(0.1, deadline - time.monotonic())) == 0:
                ok[group] = True
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
    return ok


def ping_cmd(iface: str, target: str, timeout_s: int) -> List[str]:
    return ["ping", "-n", "-q", "-c", "1", "-W", str(timeout_s), "-I", iface, target]


def targets_for(targets: Sequence[str], gateway: Optional[str]) -> List[str]:
    out = []
    for t in targets:
        if t == "gateway":
            if gateway:
                out.append(gateway)
        else:
            out.append(t)
    return out


@dataclass
class Snapshot:
    wifi: Optional[str]
    lte: Optional[str]
    wifi_route: Optional[Route]
    lte_route: Optional[Route]
    routes: List[Route]


def look(settings: Settings) -> Snapshot:
    routes = read_routes()
    sys_routes = system_routes(routes, settings.preferred_metric)
    wifi = settings.wifi_iface or detect_wifi()
    lte = settings.lte_iface or detect_lte(sys_routes, read_addrs(), wifi or "", settings.robot_subnets)
    return Snapshot(
        wifi=wifi,
        lte=lte,
        wifi_route=route_for(sys_routes, wifi) if wifi else None,
        lte_route=route_for(sys_routes, lte) if lte else None,
        routes=routes,
    )


# --------------------------------------------------------------------------- "WiFi reaches a console"

REACH_INSTALLED = Path("/usr/local/lib/roverhub/reach.py")
REACH_TIMEOUT_S = 2.0   # reach.py's own connect bound; a round waits this + 1 at most
REACH_CACHE_S = 10.0    # a successful check is reused this long (one connect per 10 s)

Reacher = Callable[[str], Optional[bool]]


def _is_root() -> bool:
    geteuid = getattr(os, "geteuid", None)  # Windows has none: not root (tests)
    return geteuid is not None and geteuid() == 0


def load_reach():
    """reach.py, loaded by path. As root, only the installed copy
    (scripts/install_robot_network.sh), and only if it is root-owned and not
    group/world-writable: this runs as root. Not as root (--check, tests), the
    copy beside this file after it. None if neither loads."""
    candidates = [REACH_INSTALLED]
    if not _is_root():
        candidates.append(Path(os.path.realpath(__file__)).parent / "reach.py")
    for path in candidates:
        try:
            st = path.stat()
        except OSError:
            continue
        if _is_root() and (st.st_uid != 0 or st.st_mode & 0o022):
            logger.error("%s is not root-owned and closed to others: not loaded", path)
            continue
        try:
            spec = importlib.util.spec_from_file_location("roverhub_reach", str(path))
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
            return module
        except Exception:
            logger.exception("could not load %s", path)
    return None


def reacher_from(module, monotonic: Callable[[], float] = time.monotonic,
                 cache_s: float = REACH_CACHE_S) -> Reacher:
    """reach.py as one call per round: True/False from the TCP connect, None
    when no console address can be read (the check cannot run). A success is
    reused for cache_s seconds (monotonic clock), so a healthy WiFi costs one
    TCP connect every 10 s rather than one a second; a failure is never
    cached, so it is checked again the next round."""
    ok_at: Dict[str, float] = {}

    def reacher(iface: str) -> Optional[bool]:
        last = ok_at.get(iface)
        if last is not None and 0 <= monotonic() - last < cache_s:
            return True
        ok_at.pop(iface, None)
        try:
            target = module.console_target_from_device()
        except Exception:
            logger.debug("console target unreadable", exc_info=True)
            return None
        if target is None:
            return None
        ok = bool(module.tcp_through(iface, target[0], target[1]))
        if ok:
            ok_at[iface] = monotonic()
        return ok
    return reacher


def probe(settings: Settings, snap: Snapshot,
          ping_runner: Optional[Callable[[Dict[str, List[List[str]]], int], Dict[str, bool]]] = None,
          reacher: Optional[Reacher] = None) -> Dict[str, Optional[bool]]:
    """One round. `wifi` and `lte` decide; `wifi_ping` and `wifi_reach` (None:
    not run, or no console address) are what the WiFi's two checks said. With
    WIFI_CHECK=reach the TCP check runs in a thread alongside the pings and
    decides the WiFi whenever it has an answer."""
    jobs: Dict[str, List[List[str]]] = {WIFI: [], LTE: []}
    if snap.wifi and snap.wifi_route:
        for t in targets_for(settings.wifi_probe_targets, snap.wifi_route.via):
            jobs[WIFI].append(ping_cmd(snap.wifi, t, settings.probe_timeout_s))
    if snap.lte and snap.lte_route:
        for t in targets_for(settings.lte_probe_targets, snap.lte_route.via):
            jobs[LTE].append(ping_cmd(snap.lte, t, settings.probe_timeout_s))
    reach_box: Dict[str, Optional[bool]] = {}
    thread = None
    if settings.wifi_check == "reach" and reacher is not None and snap.wifi and snap.wifi_route:
        wifi = snap.wifi

        def run_reach() -> None:
            try:
                reach_box["ok"] = reacher(wifi)
            except Exception:
                logger.debug("reach check failed", exc_info=True)
        thread = threading.Thread(target=run_reach, name="reach", daemon=True)
        thread.start()
    ok = (ping_runner or probe_many)(jobs, settings.probe_timeout_s)
    if thread is not None:
        thread.join(REACH_TIMEOUT_S + 1)
        if thread.is_alive():
            # Stuck (a name that does not resolve): failed, never "no target",
            # or the gateway ping would pass an uplinkless WiFi.
            reach_box["ok"] = False
    reach_ok = reach_box.get("ok")
    wifi_ok = ok[WIFI]
    if settings.wifi_check == "reach" and reach_ok is not None:
        wifi_ok = bool(reach_ok)
    return {WIFI: wifi_ok, LTE: ok[LTE], "wifi_ping": ok[WIFI], "wifi_reach": reach_ok}


def rp_filter(iface: str, proc: Path = Path("/proc/sys/net/ipv4/conf")) -> Optional[int]:
    """The effective reverse-path filter for `iface`: the higher of `all` and
    the interface's own. 1 (strict) drops the standby link's probe replies,
    because the best route back to the target goes out the OTHER link."""
    values = []
    for name in ("all", iface):
        try:
            values.append(int((proc / name / "rp_filter").read_text().strip()))
        except (OSError, ValueError):
            pass
    return max(values) if values else None


def strict_rp_ifaces(snap: "Snapshot") -> List[str]:
    return [i for i in (snap.wifi, snap.lte) if i and rp_filter(i) == 1]


def write_state(path: str, state: dict) -> None:
    try:
        tmp = path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(state, f)
        os.replace(tmp, path)
    except OSError:
        logger.debug("could not write %s", path, exc_info=True)


def describe(want: Want) -> str:
    if want.dev is None:
        return "none (system default routes)"
    return f"{want.dev}" + (f" via {want.via}" if want.via else "")


# --------------------------------------------------------------------------- modes

def check(settings: Settings) -> int:
    snap = look(settings)
    print(f"WiFi interface : {snap.wifi or 'NOT FOUND'}"
          f"{'' if settings.wifi_iface else ' (detected)'}")
    print(f"  default route: {snap.wifi_route or 'none'}")
    print(f"LTE interface  : {snap.lte or 'NOT FOUND (no modem / tethered phone with a default route)'}"
          f"{'' if settings.lte_iface or not snap.lte else ' (detected)'}")
    print(f"  default route: {snap.lte_route or 'none'}")
    module = load_reach() if settings.wifi_check == "reach" else None
    ok = probe(settings, snap, reacher=reacher_from(module) if module is not None else None)
    print(f"WiFi ping      : {'answering' if ok['wifi_ping'] else 'NOT answering'} "
          f"({' '.join(targets_for(settings.wifi_probe_targets, snap.wifi_route.via if snap.wifi_route else None)) or 'no targets'})")
    if settings.wifi_check == "reach":
        if module is None:
            print(f"WiFi reach     : reach.py NOT installed ({REACH_INSTALLED}): the ping decides")
        else:
            target = module.console_target_from_device()
            where = f"TCP {target[0]}:{target[1]}" if target else "no console address known: the ping decides"
            said = {True: "reaches a console", False: "does NOT reach a console", None: "not run"}[ok["wifi_reach"]]
            print(f"WiFi reach     : {said} ({where}{'' if _is_root() else '; needs root to bind the WiFi'})")
    print(f"WiFi decides   : {'good' if ok[WIFI] else 'failed'} (WIFI_CHECK={settings.wifi_check})")
    print(f"LTE probe      : {'answering' if ok[LTE] else 'NOT answering'} "
          f"({' '.join(settings.lte_probe_targets)})")
    if settings.wifi_require_wg_handshake:
        iface = settings.wifi_require_wg_handshake
        latest = read_latest_handshake(iface)
        gate = HandshakeGate(settings.wg_handshake_max_age_s, settings.wg_udp_blocked_hold_s)
        print(f"WireGuard      : {iface} last handshake {gate.describe(latest, time.time())} "
              f"(needed within {settings.wg_handshake_max_age_s} s while on WiFi"
              f"{'; run as root to read it' if latest is None and os.geteuid() != 0 else ''})")
    have = current_ours(snap.routes, settings.preferred_metric)
    mode = WIFI if ok[WIFI] or not ok[LTE] else LTE
    want = want_route(mode, snap.wifi_route, snap.lte_route)
    print(f"Our route now  : {describe(have)}")
    print(f"Would use      : {describe(want)}")
    print("All default routes:")
    for r in snap.routes:
        print(f"  {r.dev:<12} via {r.via or '-':<15} metric {r.metric}")
    strict = strict_rp_ifaces(snap)
    if strict:
        print(f"WARNING: strict rp_filter on {', '.join(strict)}: the standby link's probes will look dead. "
              "Set net.ipv4.conf.all.rp_filter=2 and net.ipv4.conf.<iface>.rp_filter=2 (guide 21).")
    return 0 if snap.wifi and snap.lte and not strict else 1


def status(settings: Settings) -> int:
    try:
        state = json.loads(Path(settings.state_file).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        print(f"no state at {settings.state_file}: is roverhub-net-failover running?")
        return 1
    age = time.time() - state.get("time", 0)
    print(json.dumps(state, indent=2))
    print(f"(written {age:.0f} s ago)")
    return 0 if age < 30 else 1


class Service:
    def __init__(self, settings: Settings) -> None:
        self.s = settings
        self.decider = Decider(settings.fail_after, settings.recover_after)
        self.stopping = False
        self.last_mode: Optional[str] = None
        self.last_ifaces: Optional[tuple] = None
        self.gate: Optional[HandshakeGate] = (
            HandshakeGate(settings.wg_handshake_max_age_s, settings.wg_udp_blocked_hold_s)
            if settings.wifi_require_wg_handshake else None)
        self.reacher: Optional[Reacher] = None
        if settings.wifi_check == "reach":
            module = load_reach()
            if module is None:
                logger.error("WIFI_CHECK=reach but %s is not installed (scripts/install_robot_network.sh): "
                             "the ping decides", REACH_INSTALLED)
            else:
                self.reacher = reacher_from(module)
        self.last_checks: Optional[tuple] = None

    def tick(self) -> None:
        snap = look(self.s)
        if (snap.wifi, snap.lte) != self.last_ifaces:
            logger.info("interfaces: WiFi %s, LTE %s", snap.wifi or "none", snap.lte or "none")
            self.last_ifaces = (snap.wifi, snap.lte)
            strict = strict_rp_ifaces(snap)
            if strict:
                logger.warning("strict rp_filter on %s: the standby link's probes will look dead (guide 21)",
                               ", ".join(strict))
        ok = probe(self.s, snap, reacher=self.reacher)
        wifi_ok = ok[WIFI]
        if self.reacher is not None and (ok["wifi_ping"], ok["wifi_reach"]) != self.last_checks:
            self.last_checks = (ok["wifi_ping"], ok["wifi_reach"])
            said = {True: "reaches a console", False: "does NOT reach a console",
                    None: "not run or no console address known (the ping decides)"}[ok["wifi_reach"]]
            logger.info("WiFi check: TCP %s; gateway ping %s", said,
                        "answers" if ok["wifi_ping"] else "does not answer")
        handshake = None
        if self.gate is not None:
            now = time.time()
            before = self.decider.mode
            if before == WIFI:
                handshake = read_latest_handshake(self.s.wifi_require_wg_handshake)
            wifi_ok = self.gate.wifi_ok(before, ok[WIFI], handshake, now)
            if self.gate.stale and self.decider.wifi_fails == 0:
                logger.warning("WiFi %s but WireGuard (%s) last shook hands %s: counting it failed",
                               "reaches a console over TCP" if self.s.wifi_check == "reach" else "answers ping",
                               self.s.wifi_require_wg_handshake, self.gate.describe(handshake, now))
        mode = self.decider.update(wifi_ok, ok[LTE])
        if self.gate is not None:
            self.gate.switched(before, mode, now)
        want = want_route(mode, snap.wifi_route, snap.lte_route)
        have = current_ours(snap.routes, self.s.preferred_metric)
        if mode != self.last_mode:
            if self.last_mode is not None:
                logger.warning("switching to %s: %s", mode.upper(), self.decider.reason)
            self.last_mode = mode
        for cmd in route_commands(want, have, self.s.preferred_metric):
            result = run(cmd)
            if result.returncode == 0:
                logger.info("route: %s -> %s", describe(have), describe(want))
            else:
                logger.error("route change failed (%s): %s", " ".join(cmd), result.stderr.strip())
        write_state(self.s.state_file, {
            "time": time.time(), "mode": mode, "reason": self.decider.reason,
            "wifi": snap.wifi, "lte": snap.lte, "wifi_ok": wifi_ok, "wifi_ping_ok": ok["wifi_ping"],
            "wifi_check": self.s.wifi_check, "wifi_reach_ok": ok["wifi_reach"],
            "lte_ok": ok[LTE], "route": describe(want),
            **({"wg_handshake": handshake, "wg_stale": self.gate.stale,
                "wg_udp_blocked_until": self.gate.blocked_until} if self.gate is not None else {}),
        })

    def cleanup(self) -> None:
        have = current_ours(read_routes(), self.s.preferred_metric)
        for cmd in route_commands(Want(None), have, self.s.preferred_metric):
            run(cmd)
        logger.info("stopped: our route removed, the system's own defaults apply")

    def run_forever(self) -> int:
        def stop(*_):
            self.stopping = True
        signal.signal(signal.SIGTERM, stop)
        signal.signal(signal.SIGINT, stop)
        logger.info("started: fail over after %d failed WiFi probes, back after %d good ones, every %.1f s",
                    self.s.fail_after, self.s.recover_after, self.s.probe_interval_s)
        try:
            while not self.stopping:
                started = time.monotonic()
                try:
                    self.tick()
                except Exception:
                    logger.exception("probe round failed")
                time.sleep(max(0.0, self.s.probe_interval_s - (time.monotonic() - started)))
        finally:
            self.cleanup()
        return 0


# --------------------------------------------------------------------------- mode

# The robot's connection mode (roverhub-mode; spec 2026-12-13 section 5.2). In
# cloud mode the server checks are on: WIFI_PROBE_TARGETS=<server> and
# WIFI_REQUIRE_WG_HANDSHAKE=wg0, from this overlay, which
# scripts/install_cloud_mode.sh writes. In dev mode they stay off, so an office
# or booth WiFi that cannot reach the server is not failed over to LTE.
MODE_FILE = Path("/etc/roverhub/mode")
CLOUD_CONF = Path("/etc/roverhub-net-failover.cloud.conf")


def parse_env_file(text: str) -> Dict[str, str]:
    """KEY=VALUE lines as systemd's EnvironmentFile reads the base conf: blank
    lines and lines starting with # or ; are skipped, one pair of surrounding
    quotes is removed."""
    out: Dict[str, str] = {}
    for line in text.splitlines():
        line = line.strip()
        if not line or line.startswith(("#", ";")) or "=" not in line:
            continue
        key, _, value = line.partition("=")
        key = key.strip()
        if key.startswith("export "):
            key = key[len("export "):].strip()
        value = value.strip()
        if len(value) >= 2 and value[0] == value[-1] and value[0] in "\"'":
            value = value[1:-1]
        if key:
            out[key] = value
    return out


def read_mode(mode_file: Path = MODE_FILE) -> str:
    """The mode word, or "" when there is none (a device with no mode is dev)."""
    try:
        lines = mode_file.read_text(encoding="utf-8").splitlines()
    except OSError:
        return ""
    return "".join(lines[0].split()) if lines else ""


def with_mode_overlay(env: Dict[str, str], mode_file: Path = MODE_FILE,
                      cloud_conf: Path = CLOUD_CONF) -> Dict[str, str]:
    """env (the base conf, already loaded by the unit's EnvironmentFile) with the
    cloud overlay on top when the mode is cloud and the overlay exists."""
    if read_mode(mode_file) != "cloud":
        return dict(env)
    try:
        text = cloud_conf.read_text(encoding="utf-8")
    except OSError:
        return dict(env)
    merged = dict(env)
    merged.update(parse_env_file(text))
    return merged


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="WiFi-first, LTE-standby route switcher for an edge device.")
    parser.add_argument("--check", action="store_true", help="probe once and print what it would do; change nothing")
    parser.add_argument("--status", action="store_true", help="print the running service's last state")
    args = parser.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s", stream=sys.stdout)
    try:
        settings = Settings.from_env(with_mode_overlay(dict(os.environ)))
    except ValueError as e:
        print(f"roverhub-net-failover: {e}", file=sys.stderr)
        return 2
    if args.status:
        return status(settings)
    if args.check:
        return check(settings)
    if os.geteuid() != 0:
        print("roverhub-net-failover: must run as root (it changes routes); try --check", file=sys.stderr)
        return 2
    return Service(settings).run_forever()


if __name__ == "__main__":
    sys.exit(main())
