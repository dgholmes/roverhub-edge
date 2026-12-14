"""The one "WiFi reaches a console" check: a TCP connect made through the WiFi
interface alone.

Used by the failover watchdog (net_failover.py, WIFI_CHECK=reach), by
roverhub-net's WiFi switch, and (Phase 3) by the setup hotspot. Installed on a
device as /usr/local/lib/roverhub/reach.py, root 0644, by
scripts/install_robot_network.sh; the root programs load it from there only.
Design: the root repo's docs/superpowers/specs/
2026-12-14-robot-network-status-wifi-and-hotspot-design.md, section 8.4.

WHY NOT PING. In dev mode through the tunnel the broker is a 10.66.0.x address,
which never answers on the WiFi interface, and the office dev PC is Windows,
which drops inbound ping. So:

  * broker outside the tunnel net (a dev PC on the LAN, the booth laptop)
      -> connect to <broker host>:<broker port>
  * broker inside 10.66.0.0/24 (cloud, or dev through the tunnel)
      -> connect to the server's public address on 443, read from the
         tunnel's `Endpoint =` (mode-cloud.env, /etc/wireguard/wg0.conf or
         NetworkManager's wg0 profile)
  * a tunnel broker with no server address known -> no target, not reachable

The connect is bound to the interface with SO_BINDTODEVICE (needs root), so it
says whether THIS link reaches a console, whatever the default route is now.

Standalone and stdlib-only: it runs under the device's system python3 (3.10)
with -I, and is loaded by path (no package, no sys.modules entry), so it uses
no dataclasses and no `from __future__ import annotations`.
"""
import ipaddress
import re
import socket
import time
from pathlib import Path
from typing import Callable, List, Optional, Tuple
from urllib.parse import urlsplit

# The checkout's robot_bridge directory. install_robot_network.sh writes the
# device's path here in the installed copy; empty means "this file's own
# checkout" (the repo, tests).
BRIDGE_DIR = ""

TUNNEL_NET = ipaddress.ip_network("10.66.0.0/24")
SERVER_PORT = 443
TIMEOUT_S = 2.0
HOSTS = Path("/etc/hosts")
MODE_FILE = Path("/etc/roverhub/mode")
WG_FILES = (Path("/etc/wireguard/wg0.conf"),
            Path("/etc/NetworkManager/system-connections/wg0.nmconnection"))
# Linux's value; the socket module lacks the name on some builds (and Windows).
SO_BINDTODEVICE = getattr(socket, "SO_BINDTODEVICE", 25)
_IFACE_RE = re.compile(r"[A-Za-z0-9_.:-]{1,15}")
_HOST_RE = re.compile(r"[A-Za-z0-9.-]{1,253}")
_ENDPOINT_RE = re.compile(r"\s*(?:export\s+)?endpoint\s*=\s*['\"]?([^'\"\s]+)", re.IGNORECASE)
_SCHEME_PORTS = {"mqtt": 1883, "tcp": 1883, "mqtts": 8883, "ssl": 8883, "tls": 8883,
                 "ws": 80, "wss": 443}


def _bridge_dir() -> Path:
    if BRIDGE_DIR:
        return Path(BRIDGE_DIR)
    return Path(__file__).resolve().parent.parent / "robot_bridge"


class ReachPaths:
    """Where the check reads its settings. The defaults are the device's."""

    def __init__(self, hosts: Optional[Path] = None, bridge_env: Optional[Path] = None,
                 mode_file: Optional[Path] = None, wg_files: Optional[List[Path]] = None):
        self.hosts = Path(hosts) if hosts is not None else HOSTS
        self.bridge_env = Path(bridge_env) if bridge_env is not None else _bridge_dir() / ".env"
        self.mode_file = Path(mode_file) if mode_file is not None else MODE_FILE
        self.wg_files = [Path(p) for p in wg_files] if wg_files is not None else list(WG_FILES)

    @property
    def mode_cloud_env(self) -> Path:
        return self.bridge_env.parent / "mode-cloud.env"


# --- reading the device's settings ---------------------------------------------------

def _read(path: Path) -> Optional[str]:
    try:
        return Path(path).read_text(encoding="utf-8", errors="replace")
    except OSError:
        return None


def env_value(text: str, name: str) -> Optional[str]:
    """NAME's value in an env file as python-dotenv and the mode files' shell
    reading agree on it: the last assignment wins, `export ` is allowed, one
    pair of surrounding quotes is removed, and an unquoted value ends at ' #'."""
    found = None
    for line in text.splitlines():
        line = line.strip()
        if line.startswith("export "):
            line = line[len("export "):].lstrip()
        key, sep, value = line.partition("=")
        if not sep or key.strip() != name:
            continue
        value = value.strip()
        if value[:1] in ("'", '"'):
            end = value.find(value[0], 1)
            value = value[1:end] if end > 0 else value[1:]
        else:
            value = re.split(r"\s#", value, maxsplit=1)[0].strip()
        found = value
    return found


def _mode_word(mode_file: Path) -> str:
    text = _read(mode_file)
    if not text:
        return ""
    return "".join(text.splitlines()[0].split()) if text.splitlines() else ""


def _mqtt_url(bridge_env: Path, mode_file: Path) -> Optional[str]:
    """CLOUD_MQTT_URL as the bridge gets it: the live mode's file
    (mode-dev.env / mode-cloud.env beside .env, scripts/mode_env.sh) wins over
    .env; a device with no mode word but a mode-dev.env is in dev."""
    bridge_dir = Path(bridge_env).parent
    mode = _mode_word(mode_file)
    if not mode and (bridge_dir / "mode-dev.env").is_file():
        mode = "dev"
    candidates = []
    if mode in ("dev", "cloud"):
        candidates.append(bridge_dir / f"mode-{mode}.env")
    candidates.append(Path(bridge_env))
    for path in candidates:
        text = _read(path)
        if text is None:
            continue
        value = env_value(text, "CLOUD_MQTT_URL")
        if value:
            return value
    return None


def hosts_lookup(text: str, name: str) -> Optional[str]:
    """`name`'s address in an /etc/hosts text: the last line that lists it
    wins (as roverhub-mode's hosts_entry reads it); comments are ignored."""
    found = None
    for line in text.splitlines():
        fields = line.split("#", 1)[0].split()
        if len(fields) >= 2 and name in fields[1:]:
            found = fields[0]
    return found


def _is_ip(host: str) -> bool:
    try:
        ipaddress.ip_address(host)
    except ValueError:
        return False
    return True


def broker_from_device(hosts: Path, bridge_env: Path, mode_file: Optional[Path] = None) -> Tuple[str, int]:
    """The bridge's broker as (host, port). Host and port come from the live
    mode's CLOUD_MQTT_URL; a name there (dev mode's `roverhub-cloud`, which
    roverhub-pick-broker points at a dev PC) is resolved from /etc/hosts. An
    IP in the URL is used as is, so a leftover roverhub-cloud line never moves
    cloud mode's 10.66.0.1. LookupError when there is no URL."""
    url = _mqtt_url(Path(bridge_env), Path(mode_file) if mode_file is not None else MODE_FILE)
    if not url:
        raise LookupError("no CLOUD_MQTT_URL")
    parts = urlsplit(url if "://" in url else "mqtt://" + url)
    host = parts.hostname
    try:
        port = parts.port or _SCHEME_PORTS.get(parts.scheme.lower(), 1883)
    except ValueError:
        raise LookupError("CLOUD_MQTT_URL has a bad port") from None
    if not host:
        raise LookupError("CLOUD_MQTT_URL has no host")
    if not _is_ip(host):
        text = _read(hosts)
        address = hosts_lookup(text, host) if text else None
        if address and _is_ip(address):
            host = address
    return host, int(port)


def parse_endpoint(text: str) -> Optional[str]:
    """The host of the first `Endpoint = host:port` (wg-quick, an env file, or
    NetworkManager's `endpoint=`): an IP or a DNS name, never resolved here."""
    for line in (text or "").splitlines():
        m = _ENDPOINT_RE.match(line)
        if not m:
            continue
        value = m.group(1)
        if value.startswith("["):
            host = value[1:value.index("]")] if "]" in value else ""
        elif value.count(":") == 1:
            host = value.rsplit(":", 1)[0]
        else:
            host = value
        if host and (_is_ip(host) or _HOST_RE.fullmatch(host)):
            return host
    return None


def server_public_from_device(paths: Optional[ReachPaths] = None) -> Optional[str]:
    """The cloud server's public address: the tunnel's `Endpoint =` host, from
    mode-cloud.env, else the wg0 profile (wg-quick's wg0.conf, root's; or
    NetworkManager's wg0 keyfile). None when no file names one."""
    paths = paths or ReachPaths()
    for path in [paths.mode_cloud_env, *paths.wg_files]:
        host = parse_endpoint(_read(path) or "")
        if host:
            return host
    return None


# --- the check -------------------------------------------------------------------------

def console_target(broker_host: str, broker_port: int,
                   server_public: Optional[str]) -> Optional[Tuple[str, int]]:
    """Where "WiFi reaches a console" connects: the broker itself unless it is
    inside the tunnel net, then the server's public address on 443; None for a
    tunnel broker with no server address."""
    try:
        in_tunnel = ipaddress.ip_address(broker_host) in TUNNEL_NET
    except ValueError:
        in_tunnel = False
    if not in_tunnel:
        return broker_host, int(broker_port)
    if not server_public:
        return None
    return server_public, SERVER_PORT


def console_target_from_device(paths: Optional[ReachPaths] = None) -> Optional[Tuple[str, int]]:
    """console_target() from the device's own files; None when the broker or
    (for a tunnel broker) the server address cannot be read."""
    paths = paths or ReachPaths()
    try:
        host, port = broker_from_device(paths.hosts, paths.bridge_env, paths.mode_file)
    except LookupError:
        return None
    server = server_public_from_device(paths) if _in_tunnel(host) else None
    return console_target(host, port, server)


def _in_tunnel(host: str) -> bool:
    try:
        return ipaddress.ip_address(host) in TUNNEL_NET
    except ValueError:
        return False


def _connect_bound(iface: str, host: str, port: int, timeout_s: float) -> bool:
    deadline = time.monotonic() + timeout_s
    try:
        infos = socket.getaddrinfo(host, port, type=socket.SOCK_STREAM)
    except (OSError, UnicodeError):
        return False
    for family, kind, proto, _canon, addr in infos:
        left = deadline - time.monotonic()
        if left <= 0:
            return False
        try:
            sock = socket.socket(family, kind, proto)
        except OSError:
            continue
        try:
            sock.setsockopt(socket.SOL_SOCKET, SO_BINDTODEVICE, iface.encode("ascii") + b"\0")
            sock.settimeout(left)
            sock.connect(addr)
            return True
        except OSError:
            continue
        finally:
            sock.close()
    return False


def tcp_through(iface: str, host: str, port: int, timeout_s: float = TIMEOUT_S,
                connect: Optional[Callable[[str, str, int, float], bool]] = None) -> bool:
    """True when a TCP handshake with host:port completes through `iface` alone
    (SO_BINDTODEVICE; root) within timeout_s. `connect(iface, host, port,
    timeout_s)` replaces the real socket in tests."""
    if not iface or not _IFACE_RE.fullmatch(iface) or not host:
        return False
    try:
        port = int(port)
    except (TypeError, ValueError):
        return False
    if not 0 < port < 65536:
        return False
    try:
        return bool((connect or _connect_bound)(iface, host, port, timeout_s))
    except Exception:
        return False


def wifi_reaches_console(iface: str, paths: Optional[ReachPaths] = None,
                         connect: Optional[Callable[[str, str, int, float], bool]] = None) -> bool:
    """The one check: does `iface` (the WiFi) reach a console? False when no
    target can be worked out from the device's files."""
    target = console_target_from_device(paths)
    if target is None:
        return False
    return tcp_through(iface, target[0], target[1], connect=connect)
