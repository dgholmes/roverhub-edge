"""How the device reaches its console, read without root (schema 0.0.51,
BridgeRegistration.network).

Three readings, all from tools and files the bridge's user may use:

* **The link in use**: the local address of the bridge's own broker socket
  (the same getsockname() that video_base_url discovery uses, passed in as
  ``broker_local_addr``) -> its interface (``ip -o addr``) -> its kind
  (``nmcli -t -f DEVICE,TYPE dev``; ``iw dev`` for AP mode). When that
  interface is the WireGuard tunnel, the link under it is the route to the
  tunnel's endpoint. wg-quick keeps the endpoint in /etc/wireguard/wg0.conf,
  which is root's alone, so the endpoint is read from whichever of
  ``wg_endpoint_files`` is readable; when none is, the route to 1.1.1.1 stands
  in for it -- an estimate, which ``via_tunnel=True`` already flags.
* **WiFi**: the connected row of ``nmcli dev wifi list --rescan no``. Never a
  rescan: it needs auth and briefly hurts the link.
* **LTE**, at most every 30 s, from a pluggable reader: ``zte`` (the ZTE
  dongle's web API, which answers without a login; since 0.0.61 the same
  request also carries the modem's monthly data counters), ``modemmanager``
  (``mmcli -m any -J``), ``none``, or ``auto`` (``zte`` when a usb*/wwan*
  default route goes to the LTE_STATUS_URL host, else none).

* **Saved WiFi** (0.0.52), when a ``robot_network.RobotNetwork`` is given:
  the saved profiles (in range by the same WiFi list, never a second scan),
  the robot's public WiFi key, the last switch, whether the fail-over
  watchdog runs, and whether the console may change networks. Each is read
  on its own: one that fails is None, and the rest of the report stands.

Never on the motion or command path: refresh() runs every probe in a worker
thread, each with its own short timeout, and a probe that fails leaves its
field None ("unknown") rather than raising. Signal is never guessed.

Spec: the root repo's
docs/superpowers/specs/2026-12-14-robot-network-status-wifi-and-hotspot-design.md §7.1.
"""
from __future__ import annotations

import asyncio
import glob
import ipaddress
import json
import logging
import re
import subprocess
import time
import urllib.parse
import urllib.request
from datetime import datetime
from pathlib import Path
from typing import Any, Callable, Collection, Iterable, Optional, Sequence

import clock
from shared.schemas.bridge_status import LteLink, NetworkReport, UplinkKind, WifiLink

try:  # 0.0.52 (saved WiFi); a device whose shared/ lags reports these as None
    from shared.schemas.bridge_status import RobotWifiKey, SavedWifi, WifiChangeRecord
except ImportError:  # pragma: no cover -- shared/ older than 0.0.52
    RobotWifiKey = SavedWifi = WifiChangeRecord = None

try:  # 0.0.61 (LTE data use); a device whose shared/ lags reports none
    from shared.schemas.bridge_status import LteDataUse
except ImportError:  # pragma: no cover -- shared/ older than 0.0.61
    LteDataUse = None

from robot_network import parse_scan

logger = logging.getLogger(__name__)

PROBE_TIMEOUT_S = 2.0      # ip, iw, mmcli
NMCLI_TIMEOUT_S = 3.0      # nmcli waits on NetworkManager over D-Bus
LTE_HTTP_TIMEOUT_S = 2
LTE_POLL_INTERVAL_S = 30.0
ROUTE_ESTIMATE_TARGET = "1.1.1.1"
LTE_SOURCES = ("zte", "modemmanager", "none", "auto")

# Read-only, and only these fields: never the SIM's IMSI/ICCID, the modem's
# IMEI or the phone number, which the same endpoint would also hand out.
# The data counters (0.0.61) ride on the same request rather than a second
# one: monthly_tx/rx_bytes are this month's upload/download as the modem
# counts them, data_volume_limit_* the allowance set in the modem's own
# settings (switch "1" and unit "data" when set), and traffic_clear_date the
# day of the month it starts counting again.
ZTE_QUERY = ("/goform/goform_get_cmd_process?isTest=false&multi_data=1"
             "&cmd=network_type,signalbar,lte_rsrp,lte_rssi,lte_snr,network_provider,ppp_status"
             ",monthly_tx_bytes,monthly_rx_bytes,data_volume_limit_switch,data_volume_limit_size"
             ",data_volume_limit_unit,traffic_clear_date")

# Interface name prefixes an LTE modem's network device gets (a cdc_ether /
# RNDIS dongle is usb*, a ModemManager modem's data port wwan*). The lidar's
# enx* USB NIC is deliberately not one.
LTE_IFACE_PREFIXES = ("usb", "wwan")
LTE_NM_TYPES = ("gsm", "cdma", "modem", "wwan")
# NetworkManager shows a wg-quick tunnel (not its own profile) as "tun", as on
# rover-jetson; "wireguard" is what it shows for a tunnel it manages itself.
TUNNEL_NM_TYPES = ("tun", "wireguard")


def _default_wg_endpoint_files() -> list[Path]:
    return [Path("/etc/wireguard/wg0.conf"),
            *(Path(p) for p in sorted(glob.glob("/etc/roverhub/*.conf")))]


# --- Parsers (pure) -----------------------------------------------------------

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


def _int_or_none(value: Any, lo: Optional[int] = None, hi: Optional[int] = None) -> Optional[int]:
    try:
        n = int(str(value).strip())
    except (TypeError, ValueError):
        return None
    if (lo is not None and n < lo) or (hi is not None and n > hi):
        return None
    return n


def _float_or_none(value: Any) -> Optional[float]:
    try:
        return float(str(value).strip())
    except (TypeError, ValueError):
        return None


def _str_or_none(value: Any) -> Optional[str]:
    if not isinstance(value, str):
        return None
    value = value.strip()
    return value if value and value != "--" else None


def _band_ghz(freq: str) -> Optional[float]:
    m = re.match(r"\s*(\d+)", freq or "")
    if not m:
        return None
    mhz = int(m.group(1))
    if 2400 <= mhz < 2500:
        return 2.4
    if 4900 <= mhz < 5925:
        return 5.0
    if 5925 <= mhz <= 7125:
        return 6.0
    return None


def parse_wifi_list(text: str) -> Optional[WifiLink]:
    """The connected network from `nmcli -t -f IN-USE,SSID,SIGNAL,FREQ dev
    wifi list --rescan no`: the row marked '*'. None when none is."""
    for line in (text or "").splitlines():
        fields = _split_terse(line)
        if len(fields) < 4 or fields[0].strip() != "*":
            continue
        return WifiLink(
            ssid=fields[1] or None,
            signal_pct=_int_or_none(fields[2], 0, 100),
            band_ghz=_band_ghz(fields[3]),
        )
    return None


# data_volume_limit_size is "<amount>_<MB per unit>" in the ZTE web UI's own
# script (1 = MB, 1024 = GB, 1048576 = TB). Not yet seen on hardware --
# rover-jetson's stick has no limit set -- so anything else is unknown.
_ZTE_LIMIT_SIZE = re.compile(r"^\s*(\d+(?:\.\d+)?)_(1|1024|1048576)\s*$")


def _zte_limit_bytes(data: dict) -> Optional[int]:
    if _str_or_none(data.get("data_volume_limit_switch")) != "1":
        return None
    if _str_or_none(data.get("data_volume_limit_unit")) != "data":
        return None  # a time limit, or unread
    m = _ZTE_LIMIT_SIZE.match(str(data.get("data_volume_limit_size") or ""))
    if not m:
        return None
    limit = int(float(m.group(1)) * int(m.group(2)) * 1024 * 1024)
    return limit if limit > 0 else None


def parse_zte_data_use(data: dict) -> Optional["LteDataUse"]:
    """This month's data use from the goform reply. None when the reply
    carries none of it (an older firmware, or a shared/ older than 0.0.61);
    a blank or unreadable field is None, never zero."""
    if LteDataUse is None:
        return None
    use = LteDataUse(
        sent_bytes=_int_or_none(data.get("monthly_tx_bytes"), 0),
        received_bytes=_int_or_none(data.get("monthly_rx_bytes"), 0),
        limit_bytes=_zte_limit_bytes(data),
        reset_day=_int_or_none(data.get("traffic_clear_date"), 1, 31),
    )
    if use.sent_bytes is None and use.received_bytes is None:
        return None
    return use


_ZTE_CONNECTED = {"ppp_connected": True, "ipv6_connected": True, "ipv4_ipv6_connected": True}


def parse_zte(body: str) -> Optional[LteLink]:
    """The ZTE dongle's goform reply. None when it is not a JSON object (its
    login page, an empty body); a blank field is None, never zero."""
    try:
        data = json.loads(body)
    except (TypeError, ValueError):
        return None
    if not isinstance(data, dict):
        return None
    ppp = _str_or_none(data.get("ppp_status"))
    connected = None if ppp is None else _ZTE_CONNECTED.get(ppp, False)
    extra = {}
    use = parse_zte_data_use(data)
    if use is not None:
        extra["data_use"] = use
    return LteLink(
        connected=connected,
        operator=_str_or_none(data.get("network_provider")),
        network_type=_str_or_none(data.get("network_type")),
        bars=_int_or_none(data.get("signalbar"), 0, 5),
        rsrp_dbm=_float_or_none(data.get("lte_rsrp")),
        snr_db=_float_or_none(data.get("lte_snr")),
        source="zte",
        **extra,
    )


def parse_mmcli(json_text: str) -> Optional[LteLink]:
    """`mmcli -m any -J`. ModemManager has no bars; RSRP/SNR need signal
    polling set up (root), so they are read only if a later caller merges
    `--signal-get` output into the same object."""
    try:
        data = json.loads(json_text)
    except (TypeError, ValueError):
        return None
    modem = data.get("modem") if isinstance(data, dict) else None
    if not isinstance(modem, dict):
        return None
    generic = modem.get("generic") if isinstance(modem.get("generic"), dict) else {}
    threegpp = modem.get("3gpp") if isinstance(modem.get("3gpp"), dict) else {}
    state = _str_or_none(generic.get("state"))
    connected = None if state is None else state == "connected"
    techs = generic.get("access-technologies")
    network_type = None
    if isinstance(techs, list) and techs:
        network_type = _str_or_none(techs[0])
        network_type = network_type.upper() if network_type else None
    lte_signal = ((modem.get("signal") or {}).get("lte") or {}) if isinstance(modem.get("signal"), dict) else {}
    return LteLink(
        connected=connected,
        operator=_str_or_none(threegpp.get("operator-name")),
        network_type=network_type,
        bars=None,
        rsrp_dbm=_float_or_none(lte_signal.get("rsrp")) if isinstance(lte_signal, dict) else None,
        snr_db=_float_or_none(lte_signal.get("snr")) if isinstance(lte_signal, dict) else None,
        source="modemmanager",
    )


def kind_of_interface(iface: str, devices: dict[str, str], lte_iface: Optional[str],
                      ap_mode: Collection[str] = ()) -> UplinkKind:
    """What an interface is, from NetworkManager's device type. `devices`
    maps device -> NM type; `ap_mode` lists WiFi interfaces in AP mode. The
    tunnel is never a kind by itself -- the caller looks under it."""
    if lte_iface is not None and iface == lte_iface:
        return "lte"
    nm_type = devices.get(iface)
    if nm_type == "wifi":
        return "hotspot" if iface in ap_mode else "wifi"
    if nm_type in LTE_NM_TYPES:
        return "lte"
    if nm_type == "ethernet":
        return "wired"
    return "unknown"


def parse_nmcli_devices(text: str) -> dict[str, str]:
    devices = {}
    for line in (text or "").splitlines():
        fields = _split_terse(line)
        if len(fields) >= 2 and fields[0]:
            devices[fields[0]] = fields[1]
    return devices


def parse_ip_addr(text: str) -> dict[str, str]:
    """`ip -o addr` -> {address: interface}."""
    out = {}
    for line in (text or "").splitlines():
        parts = line.split()
        if len(parts) >= 4 and parts[2] in ("inet", "inet6"):
            out[parts[3].split("/")[0]] = parts[1]
    return out


def parse_route_dev(text: str) -> Optional[str]:
    """The `dev` of the first route in `ip route get` / `ip route show`."""
    parts = (text or "").split()
    for i, tok in enumerate(parts[:-1]):
        if tok == "dev":
            return parts[i + 1]
    return None


def parse_default_routes(text: str) -> list[tuple[Optional[str], Optional[str]]]:
    """`ip route show default` -> [(gateway, dev)]."""
    routes = []
    for line in (text or "").splitlines():
        parts = line.split()
        if not parts or parts[0] != "default":
            continue
        gw = parts[parts.index("via") + 1] if "via" in parts[:-1] else None
        routes.append((gw, parse_route_dev(line)))
    return routes


def parse_ap_interfaces(text: str) -> set[str]:
    """`iw dev` -> the interfaces whose type is AP."""
    aps, current = set(), None
    for line in (text or "").splitlines():
        s = line.strip()
        if s.startswith("Interface "):
            current = s.split(None, 1)[1]
        elif s == "type AP" and current:
            aps.add(current)
    return aps


def parse_wg_endpoint(text: str) -> Optional[str]:
    """The first `Endpoint = host:port` whose host is an IP literal; a DNS
    name is not resolved here (that is a network call of its own)."""
    for line in (text or "").splitlines():
        m = re.match(r"\s*Endpoint\s*=\s*(\S+)", line, re.IGNORECASE)
        if not m:
            continue
        value = m.group(1)
        host = value[1:value.index("]")] if value.startswith("[") and "]" in value \
            else value.rsplit(":", 1)[0]
        try:
            return str(ipaddress.ip_address(host))
        except ValueError:
            continue
    return None


# --- The reader ---------------------------------------------------------------

def _urllib_get(url: str, headers: dict[str, str], timeout: float) -> str:
    req = urllib.request.Request(url, headers=headers)
    with urllib.request.urlopen(req, timeout=timeout) as resp:  # noqa: S310 -- fixed LAN URL
        return resp.read(65536).decode("utf-8", errors="replace")


class NetworkStatus:
    """Reads the network on refresh() and keeps the last NetworkReport.

    `broker_local_addr` returns the local host of the bridge's broker socket
    (None or raising: not connected). `lte_source` is one of LTE_SOURCES;
    `lte_url` the ZTE dongle's base URL. `runner` and `http_get(url, headers,
    timeout) -> str` are injected so tests never run a command."""

    def __init__(self, broker_local_addr: Callable[[], Optional[str]], lte_source: str,
                 lte_url: str, runner: Callable[..., Any] = subprocess.run,
                 http_get: Optional[Callable[[str, dict, float], str]] = None, *,
                 lte_iface: Optional[str] = None,
                 wg_endpoint_files: Optional[Sequence[Path]] = None,
                 mono: Callable[[], float] = time.monotonic,
                 now: Callable[[], datetime] = clock.utc_now,
                 robot_network: Any = None) -> None:
        self._broker_local_addr = broker_local_addr
        self._lte_source = lte_source if lte_source in LTE_SOURCES else "none"
        if lte_source not in LTE_SOURCES:
            logger.warning("unknown LTE_STATUS_SOURCE %r, not reading LTE", lte_source)
        self._lte_url = lte_url.rstrip("/")
        self._runner = runner
        self._http_get = http_get or _urllib_get
        self._lte_iface_setting = lte_iface
        self._wg_endpoint_files = wg_endpoint_files
        self._mono = mono
        self._now = now
        self._report: Optional[dict] = None
        self._wifi_last: Optional[WifiLink] = None
        # {ssid: strongest signal} from the same `--rescan no` list; None
        # before any read. A failed probe keeps the last, as _wifi_last.
        self._scan_last: Optional[dict[str, int]] = None
        self._robot_network = robot_network
        self._refreshing = False
        self._lte: Optional[LteLink] = None
        self._lte_read_at: Optional[float] = None

    def report(self) -> Optional[dict]:
        return self._report

    async def refresh(self) -> Optional[dict]:
        """Read everything once and return the report. A call while a read
        is still in flight starts no second one (probes can take longer than
        the cadence): it returns the current report."""
        if self._refreshing:
            return self._report
        self._refreshing = True
        try:
            self._report = await asyncio.to_thread(self._read)
        except Exception:  # noqa: BLE001 -- a status reading never takes the bridge down
            logger.exception("network status read failed")
        finally:
            self._refreshing = False
        return self._report

    # Probes ---------------------------------------------------------------

    def _run(self, *argv: str) -> Optional[str]:
        try:
            timeout = NMCLI_TIMEOUT_S if argv[0] == "nmcli" else PROBE_TIMEOUT_S
            proc = self._runner(list(argv), capture_output=True, text=True,
                                timeout=timeout, check=False)
        except (subprocess.SubprocessError, OSError) as exc:
            logger.debug("probe %s failed: %s", argv[0], exc)
            return None
        if proc.returncode != 0:
            return None
        return proc.stdout or ""

    def _read(self) -> dict:
        devices_text = self._run("nmcli", "-t", "-f", "DEVICE,TYPE", "dev")
        devices = parse_nmcli_devices(devices_text or "")
        routes_text = self._run("ip", "route", "show", "default")
        default_routes = parse_default_routes(routes_text or "")
        lte_iface = self._lte_iface_setting or self._auto_lte_iface(default_routes)
        in_use, via_tunnel = self._in_use(devices, lte_iface)
        report = NetworkReport(
            in_use=in_use,
            via_tunnel=via_tunnel,
            wifi=self._wifi(devices if devices_text is not None else None),
            lte=self._lte_reading(default_routes if routes_text is not None else None),
            measured_at=self._now(),
            **self._saved_wifi_fields(),
        )
        return report.model_dump(mode="json")

    def _saved_wifi_fields(self) -> dict:
        """NetworkReport's 0.0.52 fields, each read and validated on its own:
        one that raises or does not validate is None ("not reported")."""
        net = self._robot_network
        if net is None or SavedWifi is None:
            return {}
        fields: dict[str, Any] = {}

        def one(name: str, read: Callable[[], Any]) -> None:
            try:
                fields[name] = read()
            except Exception:  # noqa: BLE001 -- a bad field never takes the report down
                logger.exception("network status: reading %s failed", name)
                fields[name] = None

        def saved():
            entries = net.saved(self._scan_last)
            return None if entries is None else [SavedWifi.model_validate(e) for e in entries]

        def key():
            k = net.wifi_key()
            return None if k is None else RobotWifiKey.model_validate(k)

        def last():
            rec = net.last_change()
            return None if rec is None else WifiChangeRecord.model_validate(rec)

        one("saved_wifi", saved)
        one("wifi_key", key)
        one("wifi_last_change", last)
        one("failover_installed", net.failover_installed)
        one("console_wifi", lambda: bool(net.console_wifi))
        return fields

    @staticmethod
    def _auto_lte_iface(default_routes: Iterable[tuple[Optional[str], Optional[str]]]) -> Optional[str]:
        for _gw, dev in default_routes:
            if dev and dev.startswith(LTE_IFACE_PREFIXES):
                return dev
        return None

    def _in_use(self, devices: dict[str, str], lte_iface: Optional[str]) -> tuple[UplinkKind, Optional[bool]]:
        try:
            addr = self._broker_local_addr()
        except Exception:  # noqa: BLE001
            addr = None
        if not addr:
            return "unknown", None
        iface = parse_ip_addr(self._run("ip", "-o", "addr") or "").get(addr)
        if iface is None:
            return "unknown", None
        ap_mode = parse_ap_interfaces(self._run("iw", "dev") or "")
        if iface.startswith("wg") or devices.get(iface) in TUNNEL_NM_TYPES:
            under = self._tunnel_underlay()
            if under is None or under == iface:
                return "unknown", True
            return kind_of_interface(under, devices, lte_iface, ap_mode), True
        return kind_of_interface(iface, devices, lte_iface, ap_mode), False

    def _tunnel_underlay(self) -> Optional[str]:
        endpoint = None
        files = self._wg_endpoint_files
        if files is None:
            files = _default_wg_endpoint_files()
        for path in files:
            try:
                endpoint = parse_wg_endpoint(Path(path).read_text(encoding="utf-8", errors="replace"))
            except OSError:  # missing, or root's alone
                continue
            if endpoint:
                break
        target = endpoint or ROUTE_ESTIMATE_TARGET
        return parse_route_dev(self._run("ip", "route", "get", target) or "")

    def _wifi(self, devices: Optional[dict[str, str]]) -> Optional[WifiLink]:
        """`devices` None: the device probe failed. A failed probe is not a
        state: the last reading stands (None only before any read)."""
        if devices is None:
            return self._wifi_last
        if "wifi" not in devices.values():
            self._wifi_last = None
            self._scan_last = {}
            return None
        text = self._run("nmcli", "-t", "-f", "IN-USE,SSID,SIGNAL,FREQ", "dev", "wifi", "list",
                         "--rescan", "no")
        if text is None:
            return self._wifi_last
        self._scan_last = parse_scan(text)
        self._wifi_last = parse_wifi_list(text) or WifiLink()
        return self._wifi_last

    def _lte_reading(self, default_routes: Optional[list[tuple[Optional[str], Optional[str]]]]
                     ) -> Optional[LteLink]:
        now = self._mono()
        if self._lte_read_at is not None and now - self._lte_read_at < LTE_POLL_INTERVAL_S:
            return self._lte
        self._lte_read_at = now
        source = self._lte_source
        if source == "auto":
            if default_routes is None:  # the route probe failed: no new answer
                self._lte_read_at = None
                return self._lte
            modem_host = urllib.parse.urlsplit(self._lte_url).hostname
            source = "zte" if any(
                gw == modem_host and dev and dev.startswith(LTE_IFACE_PREFIXES)
                for gw, dev in default_routes) else "none"
        if source == "zte":
            self._lte = self._read_zte()
        elif source == "modemmanager":
            text = self._run("mmcli", "-m", "any", "-J")
            self._lte = (parse_mmcli(text) if text else None) or LteLink(source="modemmanager")
        else:
            self._lte = None
        return self._lte

    def _read_zte(self) -> LteLink:
        try:
            body = self._http_get(self._lte_url + ZTE_QUERY,
                                  {"Referer": self._lte_url + "/index.html"},
                                  LTE_HTTP_TIMEOUT_S)
        except Exception as exc:  # noqa: BLE001 -- the dongle is unplugged, asleep or busy
            logger.debug("ZTE status read failed: %s", exc)
            body = ""
        return parse_zte(body) or LteLink(source="zte")
