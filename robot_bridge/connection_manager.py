from __future__ import annotations

import ipaddress
import json
import logging
import threading
import time
from typing import Callable, Optional, Tuple

from clock import utc_now
from config import BridgeConfig
from shared.schemas.bridge_status import HeartbeatPayload, StateUpdate
from shared.schemas.commands import Command
from shared.schemas.low_level_telemetry import LowerStateFrame
from shared.schemas.runs import RunEvent
from shared.schemas.scan import ScanFrame
from shared.schemas.telemetry import TelemetryFrame
from shared.schemas.version import SCHEMA_VERSION

logger = logging.getLogger("robot_bridge.connection_manager")

MqttClientFactory = Callable[[], object]


def _socket_errors_are_connection_lost(client_class):
    """paho 1.6's Client with every socket error treated as a lost connection.

    paho's _packet_read/_packet_write catch only ConnectionError (resets,
    broken pipes). Any other OSError from recv/send -- EHOSTUNREACH "No route
    to host", ENETUNREACH, ETIMEDOUT -- escapes the network loop and ends its
    thread: no on_disconnect, no reconnect, ever, while the rest of the bridge
    (video, telemetry, the systemd watchdog) carries on. That is how
    rover-jetson lost its commands for good on 2026-11-29 12:36 after a Wi-Fi
    blip. Re-raised as ConnectionError, these take paho's own lost-connection
    path instead: socket closed, on_disconnect, reconnect with backoff.
    BlockingIOError (and the SSL want-read/write errors paho turns into it)
    pass through untouched: they mean "try again", not "lost".
    """

    class _Client(client_class):
        def _sock_recv(self, bufsize):
            try:
                return super()._sock_recv(bufsize)
            except (BlockingIOError, ConnectionError):
                raise
            except OSError as err:
                raise ConnectionError(err.errno, err.strerror or str(err)) from err

        def _sock_send(self, buf):
            try:
                return super()._sock_send(buf)
            except (BlockingIOError, ConnectionError):
                raise
            except OSError as err:
                raise ConnectionError(err.errno, err.strerror or str(err)) from err

    return _Client


def real_mqtt_client_factory():
    import paho.mqtt.client as mqtt

    client = _socket_errors_are_connection_lost(mqtt.Client)()
    # paho re-raises an exception from a callback out of its network loop by
    # default, which ends the loop thread -- and with it every reconnect, for
    # good, while the process stays up. Our callbacks catch their own; this is
    # the second line, and enable_logger is where paho then says so.
    client.suppress_exceptions = True
    client.enable_logger(logging.getLogger("robot_bridge.paho"))
    return client


ConnectListener = Callable[[], None]

# The extra key that tells a heartbeat the bridge sent ("online") from the one
# the broker sends on its behalf when the connection dies ("offline", the last
# will). Not a HeartbeatPayload field -- adding one would be a schema bump for
# every device -- and HeartbeatPayload ignores unknown keys, so every existing
# reader still validates both. See ConnectionManager's LAST WILL section.
HEARTBEAT_STATUS_KEY = "status"


def offline_heartbeat(bridge_id: str, robot_id: str, site_id: str, armed_at: str) -> dict:
    """The last will: a HeartbeatPayload-shaped dict that says the bridge is
    gone. Nothing in it is a reading -- by the time the broker sends it nobody
    knows the robot's link, battery or mission -- so every link is False, the
    battery unknown (None, never 0), and `timestamp` is when the will was
    armed (the last CONNACK), not when it fires: the broker publishes it with
    no clock of ours."""
    return {
        "bridge_id": bridge_id, "robot_id": robot_id, "site_id": site_id,
        "timestamp": armed_at,
        "sdk_connected": False, "dds_connected": False, "cloud_connected": False,
        "battery_pct": None, "mission_active": False,
        "available_motions": [], "host_metrics": None,
        HEARTBEAT_STATUS_KEY: "offline",
    }


def video_base_url_from_sockname(sockname: tuple, port: int) -> Optional[str]:
    """The base URL the video relay is reachable on, from the local address of
    the socket the bridge reaches the broker with (getsockname()): that is the
    interface the cloud side can route back to, never the robot-link subnet,
    and it needs no interface name. Element 0 is the host -- IPv4 is
    (host, port), IPv6 (host, port, flowinfo, scope_id) and is bracketed.
    Always http: the relay serves plain HTTP. None when there is no host, or
    one the console could never use: a zone id (fe80::1%wlan0 is not a valid
    URL host), a link-local address (fe80::/10, 169.254/16 after a failed
    DHCP -- scoped to the edge's own link), loopback or the unspecified
    address (the console could never reach the device there), or a host that
    isn't an IP."""
    if not sockname:
        return None
    host = sockname[0]
    if not isinstance(host, str) or not host or "%" in host:
        return None
    try:
        ip = ipaddress.ip_address(host)
        if ip.is_link_local or ip.is_loopback or ip.is_unspecified:
            return None
    except ValueError:
        return None
    if ":" in host:
        host = f"[{host}]"
    return f"http://{host}:{port}"


class ConnectionManager:
    """Wraps the outbound MQTT connection from the bridge to the cloud
    broker. The bridge always connects outbound -- the cloud never dials
    in (see docs/02-system-architecture.md).

    RECONNECTING (tracker 2-02)
    ---------------------------
    paho's loop_start() thread reconnects on its own after a drop: it waits
    reconnect_delay_set's delay (RECONNECT_BACKOFF_MIN_S, doubling up to
    RECONNECT_BACKOFF_MAX_S, reset by a successful CONNACK) and dials again,
    forever. What it does not restore is everything else:

      * Subscriptions. The client is clean_session=True (paho's default), so
        the broker forgets them with the session; only on_connect re-issues
        them. This class keeps the list and re-subscribes on every connect.
      * Retained registration and state. They stay on the broker across OUR
        drop, but not across a broker restart (mosquitto.conf has persistence
        false), and a state change during the outage never reached anyone.
        Connect listeners (main) send both again on every connect.
      * Publishes made while down. QoS 1 ones (state, acks, run events,
        registration) wait in paho's queue and go out after the reconnect, in
        order; QoS 0 ones (telemetry, heartbeat, lower_state, scan) are
        dropped. Nothing here replays a command: a command that arrives is
        executed once, when it arrives.

    A drop is noticed when the socket errors or, for a path that silently
    stops carrying anything, when a keepalive ping (MQTT_KEEPALIVE_S) goes
    unanswered -- within about twice the keepalive. `cloud_connected` is the
    honest answer in between: True only from a CONNACK to the next drop.

    LAST WILL (tracker 2-01)
    ------------------------
    Topic: the heartbeat topic, roverhub/{site}/{robot}/heartbeat -- the
    liveness topic docs/02-system-architecture.md already defines, which the
    backend and the browser both subscribe to. No new topic path. The
    registration topic was the other candidate and is the wrong one: it is the
    robot's identity (the registry creates a record from it), and a will is
    fixed at CONNECT, when the robot type may not even be known yet.

    The will is retained, QoS 1, a HeartbeatPayload with `status: "offline"`
    (offline_heartbeat). The broker publishes it when the connection ends
    without a DISCONNECT: the process killed, the edge device's power or
    network gone, a keepalive missed. Every heartbeat the bridge publishes is
    retained too, with `status: "online"`, and one is published at once on
    every CONNACK -- so the retained slot always holds the latest word: the
    last heartbeat while connected, the will once the broker gave up on us.
    Retaining every heartbeat, not only the one at connect, is what makes this
    survive a will that lands late: after a half-open connection the broker
    may publish the OLD connection's will when the new one takes the client
    id over, after our "online", and the next heartbeat (heartbeat_interval_s)
    puts it right. A clean disconnect() sends no will, so it publishes the
    offline heartbeat itself first.
    """

    def __init__(self, config: BridgeConfig, mqtt_client_factory: MqttClientFactory):
        self._config = config
        # The device's map hash (map_integrity), set by main once at start;
        # None without nav or when the files could not be hashed.
        self.nav_map_hash: Optional[str] = None
        # The map nav runs on: NAV_MAP_ID (or the console's choice,
        # nav_map_choice.py) at start, and whatever "Use this map" switched
        # to since (USE_NAV_MAP, 0.0.29) -- main sets it then.
        self.nav_map_id: Optional[str] = config.nav_map_id or None
        # Whether nav is localised on that map now (0.0.29): main sets False
        # at start and after a switch, True after a placement the lidar
        # vouched for. Sent as None without nav.
        self.nav_localised: Optional[bool] = None
        # Multi-floor maps (0.0.45), set by main: the floor nav runs on, every
        # held floor's content hash and the building record's hash. Sent as
        # None / {} without nav.
        self.nav_floor_index: Optional[int] = None
        self.nav_floor_hashes: dict = {}
        self.building_hash: Optional[str] = None
        # Survey recordings on this device and its free disk (0.0.29), set by
        # main's RecordingsWatcher (recordings.py): KeptRecording dicts, newest
        # first, and GB. [] and None until the first scan ("not reported").
        self.recordings: list = []
        # The connection mode report (0.0.49, connection_mode.ConnectionMode.
        # report): re-read on every publish -- start, reconnect, heartbeat
        # tick -- so a switch's outcome recorded after the bridge came up
        # (switched, refused) reaches the console within a tick. None: not
        # reported (an older backend ignores the field anyway).
        self.connection_mode_source: Optional[Callable[[], Optional[dict]]] = None
        # The network report (0.0.51, network_status.NetworkStatus.report):
        # how this device reaches its console. Cached, so reading it per
        # publish is cheap; main refreshes it every 10 s.
        self.network_source: Optional[Callable[[], Optional[dict]]] = None
        self.disk_free_gb: Optional[float] = None
        # What fills the disk (0.0.62): DeviceStorage as a dict, set by main's
        # RecordingsWatcher with device_storage.StorageReporter; None until the
        # first scan, or on a bridge with no survey controller.
        self.storage: Optional[dict] = None
        # Whether the survey queue processes waiting recordings by itself
        # (0.0.60), set by main from survey_queue.QueueSetting. None: no
        # queue on this bridge (no survey controller), "say nothing".
        self.survey_queue_auto: Optional[bool] = None
        # Why the queue is waiting now (0.0.60, survey_queue.QueueRunner
        # .blocked_reason: paused, surveying, mission, walking, battery, disk,
        # uploading). None: nothing blocks it, or no queue -- left out.
        self.survey_queue_blocked: Optional[str] = None
        # Whether the current run of unreadable-socket registrations has been
        # warned about: main republishes the registration every heartbeat, so
        # warn once per failure, and again only after a success in between.
        self._video_url_warned = False
        # The last URL a read produced. The registration is retained, so a
        # republish during a reconnect gap reuses it rather than overwriting
        # a good address with None. Only a fallback: every publish re-reads.
        self._last_video_base_url: Optional[str] = None
        self._client = mqtt_client_factory()
        # Set and cleared on paho's thread, read anywhere: a bool is enough.
        self._connected = False
        self._lock = threading.Lock()
        # topic -> qos, re-subscribed on every connect.
        self._subscriptions: dict[str, int] = {}
        self._connect_listeners: list[ConnectListener] = []
        self._connects = 0
        self._dropped_at: Optional[float] = None
        # Set by disconnect(): its stopped network thread is not one to revive.
        self._stopping = False
        # The last heartbeat published, as a dict: what the "online" message on
        # a reconnect repeats until the bridge's next real one. Written on the
        # loop thread, read on paho's: one reference swap.
        self._last_heartbeat: Optional[dict] = None
        # topic -> handler for every subscription but the command topic, which
        # is the fallback (see _on_message).
        self._handlers: dict[str, Callable[[bytes], None]] = {}
        self._command_handler: Optional[Callable[[bytes], None]] = None
        # Installed before connect(), so the first CONNACK goes through the
        # same path as every later one.
        self._client.on_connect = self._on_connect
        self._client.on_disconnect = self._on_disconnect

    @property
    def cloud_connected(self) -> bool:
        """True between a successful CONNACK and the next drop -- never
        assumed. What the heartbeat reports as cloud_connected."""
        return self._connected

    def disconnected_for(self) -> Optional[float]:
        """Seconds since the broker connection dropped, or None while it is up.

        None too before the first CONNACK: a bridge that never connected has
        not lost anything, and connect() fails the start outright when the
        broker refuses the TCP connection. What cloud_loss.py times its grace
        and its safe stop from. A refused reconnect (rc != 0) leaves the drop
        time as it was: the link is still down."""
        with self._lock:
            if self._connected or self._dropped_at is None:
                return None
            return max(0.0, time.monotonic() - self._dropped_at)

    @property
    def heartbeat_topic(self) -> str:
        return f"roverhub/{self._config.site_id}/{self._config.robot_id}/heartbeat"

    def _arm_will(self) -> None:
        """Set the last will the NEXT CONNECT carries (paho sends what is set
        when it dials, reconnects included)."""
        payload = offline_heartbeat(self._config.bridge_id, self._config.robot_id,
                                    self._config.site_id, utc_now().isoformat())
        self._client.will_set(self.heartbeat_topic, json.dumps(payload), qos=1, retain=True)

    def add_connect_listener(self, listener: ConnectListener) -> None:
        """Called after every successful connect, the first included, once the
        subscriptions have been re-issued. Runs on paho's network thread: it
        must not block, and should hand real work to the event loop."""
        self._connect_listeners.append(listener)

    def connect(self) -> None:
        host, port = self._parse_broker_url(self._config.cloud_mqtt_url)
        key = getattr(self._config, "cloud_api_key", "")
        if key:
            # The cloud broker's sign-in (cloud_auth.py): username robot_id,
            # password this robot's device key.
            self._client.username_pw_set(self._config.robot_id, key)
        self._client.reconnect_delay_set(
            min_delay=self._config.reconnect_backoff_min_s,
            max_delay=self._config.reconnect_backoff_max_s,
        )
        # Before the first CONNECT: a will set later only reaches the broker
        # with the connect after it.
        self._arm_will()
        # Synchronous on purpose: a broker that refuses at startup still ends
        # the start (systemd retries it). From here on paho's own thread
        # reconnects.
        self._client.connect(host, port, keepalive=self._config.mqtt_keepalive_s)
        self._client.loop_start()

    def revive_network_loop(self) -> bool:
        """Restart paho's network thread if it has died; True if it had.

        The backstop behind _socket_errors_are_connection_lost: any other
        exception that escapes paho's loop ends its thread silently, and with
        it every reconnect, while the process stays up and outwardly healthy.
        main calls this on every heartbeat tick. A dead thread never ran
        on_disconnect, so the drop is recorded here (cloud_loss.py then sees
        the link down), and the new thread's loop dials again with backoff.
        Never after disconnect(), which stops the thread on purpose.
        """
        thread = getattr(self._client, "_thread", None)
        if self._stopping or thread is None or thread.is_alive():
            return False
        logger.error("MQTT network thread died (see the traceback above); "
                     "commands were not arriving -- restarting it")
        with self._lock:
            self._connected = False
            if self._dropped_at is None:
                self._dropped_at = time.monotonic()
        try:
            # loop_start refuses while a thread object is set, dead or not.
            self._client._thread = None
            self._client.loop_start()
        except Exception:
            logger.exception("MQTT network thread could not be restarted")
        return True

    def disconnect(self) -> None:
        """A clean DISCONNECT, which the broker answers by NOT sending the
        will -- so the offline heartbeat goes out first, by hand. Then the
        DISCONNECT, then the loop: paho's thread writes both packets before it
        stops."""
        if self._connected:
            payload = offline_heartbeat(self._config.bridge_id, self._config.robot_id,
                                        self._config.site_id, utc_now().isoformat())
            self._client.publish(self.heartbeat_topic, json.dumps(payload), qos=1, retain=True)
        self._stopping = True
        self._client.disconnect()
        self._client.loop_stop()

    def _on_connect(self, client, userdata, flags, rc, *args) -> None:
        """paho's thread, on every CONNACK. Never raises (see
        real_mqtt_client_factory)."""
        try:
            if rc != 0:
                # Refused (5: not authorised -- a wrong CLOUD_API_KEY). paho
                # keeps retrying with backoff; nothing is subscribed meanwhile.
                self._connected = False
                logger.error("MQTT connect refused (rc=%s); commands will not arrive, retrying", rc)
                return
            with self._lock:
                self._connected = True
                self._connects += 1
                first = self._connects == 1
                down_for = None if self._dropped_at is None else time.monotonic() - self._dropped_at
                self._dropped_at = None
                subscriptions = list(self._subscriptions.items())
            for topic, qos in subscriptions:
                client.subscribe(topic, qos=qos)
                logger.info("subscribed to %s", topic)
            # Overwrite the retained will (ours from the last connection, or a
            # previous process's) at once, rather than at the next heartbeat
            # tick; then re-arm the will so its stamp is this connection's.
            self._publish_online()
            self._arm_will()
            if first:
                logger.info("MQTT connected")
            else:
                logger.warning("MQTT reconnected%s; resubscribed and republishing registration and state",
                               "" if down_for is None else f" after {down_for:.0f}s")
        except Exception:
            logger.exception("MQTT on_connect failed")
            return
        for listener in list(self._connect_listeners):
            try:
                listener()
            except Exception:
                logger.exception("MQTT connect listener failed")

    def _on_disconnect(self, client, userdata, rc, *args) -> None:
        try:
            with self._lock:
                self._connected = False
                if self._dropped_at is None:
                    self._dropped_at = time.monotonic()
            # rc != 0 is an unexpected drop. Logged because the bridge stays
            # outwardly healthy through one, so there is otherwise no trace.
            if rc != 0:
                logger.warning("MQTT connection lost (rc=%s); reconnecting with backoff", rc)
        except Exception:
            logger.exception("MQTT on_disconnect failed")

    def publish_registration(self, robot_type: str, host: Optional[dict] = None) -> None:
        # Retained so a backend that starts (or restarts) after this
        # bridge already sent its registration still receives it -- the
        # in-memory RobotRegistry only ever *creates* a record from this
        # message (mark_seen()/update_state() only update an existing
        # one), so a non-retained, one-shot registration was silently
        # invisible to any late subscriber even while telemetry/heartbeat
        # kept flowing normally. main.py also re-publishes this on every
        # heartbeat tick as a second, retain-independent self-heal in case
        # the broker itself doesn't persist retained messages across a
        # restart (this project's mosquitto.conf sets persistence false).
        #
        # schema_version is the wire-contract handshake. shared/schemas/ is
        # its own repo (github.com/dgholmes/roverhub-shared) since 2026-08-11, but
        # it is still provisioned per-device: cloned on some, scp'd on older ones
        # with no git at all. So an edge device can silently end up on a different
        # schema revision than the cloud -- which surfaces as missing/None fields
        # rather than an error. Announcing it here lets the backend detect that on
        # connect and say so, instead of quietly producing bad data. See
        # shared/schemas/version.py.
        #
        # The payload is shared.schemas.bridge_status.BridgeRegistration, but
        # built as a dict on purpose: importing that class (new at 0.0.9) would
        # make this module fail at import on a device whose shared/ lags. `host`
        # is EdgeHostInfo as a dict (host_info.py), or None when not collected.
        topic = f"roverhub/admin/{self._config.bridge_id}/register"
        payload = {
            "bridge_id": self._config.bridge_id,
            "site_id": self._config.site_id,
            "robot_id": self._config.robot_id,
            "robot_type": robot_type,
            "schema_version": SCHEMA_VERSION,
            "host": host,
            # The map nav is localised on (0.0.16): lets the backend refuse a
            # route on another map before START_MISSION. None without nav.
            "nav_map_id": self.nav_map_id if self._config.nav_enabled else None,
            # Its content hash (0.0.20): the backend refuses a route planned on
            # another version of the map before START_MISSION.
            "nav_map_hash": self.nav_map_hash if self._config.nav_enabled else None,
            # Survey recordings kept on the device and its free disk (0.0.29):
            # Data > Surveys' Keep and Delete recording. An older backend
            # ignores both.
            "recordings": list(self.recordings),
            "disk_free_gb": self.disk_free_gb,
            # Whether waiting survey recordings are processed by themselves
            # (0.0.60). Sent only when this bridge has a queue, so an older
            # backend whose registration model forbids extras never sees it.
            **({"survey_queue_auto": self.survey_queue_auto} if self.survey_queue_auto is not None else {}),
            **({"survey_queue_blocked": self.survey_queue_blocked} if self.survey_queue_blocked is not None else {}),
            # What fills the disk (0.0.62). Sent only once measured.
            **({"storage": self.storage} if self.storage is not None else {}),
            # Whether nav is localised on its map now (0.0.29): the console's
            # "robot placed" row. An older backend ignores it.
            "nav_localised": self.nav_localised if self._config.nav_enabled else None,
            # Multi-floor maps (0.0.45): the active floor, every floor held and
            # its hash, the building record's hash -- so the console knows
            # which floors a SET_FLOOR can reach. An older backend ignores them.
            "nav_floor_index": self.nav_floor_index if self._config.nav_enabled else None,
            "nav_floor_hashes": dict(self.nav_floor_hashes) if self._config.nav_enabled else {},
            "building_hash": self.building_hash if self._config.nav_enabled else None,
            # Cameras the bridge sends to a stabilised go2rtc stream (0.0.30),
            # so the console can say the picture is steadied on the device.
            # Only real on the rtsp path, where go2rtc runs. An older backend
            # ignores it.
            "stabilised_cameras": (sorted(self._config.video_stabilise)
                                   if self._config.video_source == "rtsp" else []),
            # Where the console reaches this device's video (0.0.37), so no
            # hand-kept VITE_EDGE_VIDEO_BASE_URLS goes stale on a new DHCP
            # lease. Re-derived on every publish, so a reconnect on a new
            # address corrects it; when the read fails, the last good address
            # is reused (None if there never was one). An older backend
            # ignores it.
            "video_base_url": self._video_base_url(),
            # The robot's connection mode, whether the console can switch it,
            # and the last switch (0.0.49). An older backend ignores it.
            "connection_mode": self._connection_mode_report(),
            # How the device reaches its console: link kind, WiFi and LTE
            # signal (0.0.51). An older backend ignores it.
            "network": self._network_report(),
        }
        self._client.publish(topic, json.dumps(payload), qos=1, retain=True)

    def _connection_mode_report(self) -> Optional[dict]:
        # Never raises: a registration without it beats no registration.
        source = self.connection_mode_source
        if source is None:
            return None
        try:
            return source()
        except Exception:  # noqa: BLE001
            logger.exception("connection mode report failed")
            return None

    def _network_report(self) -> Optional[dict]:
        # Never raises: a registration without it beats no registration.
        source = self.network_source
        if source is None:
            return None
        try:
            return source()
        except Exception as exc:  # noqa: BLE001
            logger.warning("network report failed, registering without it: %r", exc)
            return None

    def broker_local_addr(self) -> Optional[str]:
        """The local address of the broker connection (getsockname()[0], the
        same read video_base_url uses), or None when not connected."""
        try:
            sock = self._client.socket()
            if sock is None:
                return None
            host = sock.getsockname()[0]
        except Exception:  # noqa: BLE001
            return None
        return host if isinstance(host, str) and host else None

    def _video_base_url(self) -> Optional[str]:
        # Never raises: a registration without the URL beats no registration.
        # paho's socket() is None before the first connect.
        try:
            sock = self._client.socket()
            if sock is None:
                raise OSError("no broker socket yet")
            url = video_base_url_from_sockname(sock.getsockname(), self._config.video_stream_port)
            if url is None:
                raise ValueError("broker socket has no usable local address")
        except Exception as exc:
            last = self._last_video_base_url
            if not self._video_url_warned:
                self._video_url_warned = True
                if last is None:
                    logger.warning("video base URL unknown, registering without it: %s", exc)
                else:
                    logger.warning("video base URL unknown, reusing the previous address %s: %s",
                                   last, exc)
            return last
        self._video_url_warned = False
        self._last_video_base_url = url
        return url

    def publish_telemetry(self, frame: TelemetryFrame) -> None:
        topic = f"roverhub/{self._config.site_id}/{self._config.robot_id}/telemetry"
        self._client.publish(topic, frame.model_dump_json(), qos=0)

    def publish_state(self, update: StateUpdate) -> None:
        # Retained for the same reason as publish_registration above:
        # this is only published on change (telemetry_reader.py's
        # compute_abstract_state comparison), so a frontend that connects
        # or reloads while the robot's state hasn't changed recently would
        # otherwise never learn the real current state and would sit on
        # its own hardcoded 'STAND' default indefinitely -- live-reported
        # as "UI shows Standing even though the robot is at stand_down/
        # passive."
        topic = f"roverhub/{self._config.site_id}/{self._config.robot_id}/state"
        self._client.publish(topic, update.model_dump_json(), qos=1, retain=True)

    def publish_heartbeat(self, payload: HeartbeatPayload) -> None:
        # Retained, and marked online: it replaces the last will in the
        # retained slot (see LAST WILL in the class docstring). QoS 0 still --
        # a lost one is replaced by the next -- and paho drops it while down.
        data = payload.model_dump(mode="json")
        self._last_heartbeat = data
        self._client.publish(self.heartbeat_topic, json.dumps({**data, HEARTBEAT_STATUS_KEY: "online"}),
                             qos=0, retain=True)

    def _publish_online(self) -> None:
        """On every CONNACK (paho's thread): the last heartbeat again, stamped
        now and connected, so the retained will is replaced the moment the
        link is back. Its other readings are from before the drop; main sends
        a fresh heartbeat straight after (on_cloud_connected). Before the
        first heartbeat there are no readings, and nothing claims any: links
        False, battery unknown. QoS 1: this one must land."""
        last = self._last_heartbeat
        if last is None:
            last = offline_heartbeat(self._config.bridge_id, self._config.robot_id, self._config.site_id, "")
        data = {**last, "timestamp": utc_now().isoformat(), "cloud_connected": True,
                HEARTBEAT_STATUS_KEY: "online"}
        self._client.publish(self.heartbeat_topic, json.dumps(data), qos=1, retain=True)

    def publish_lower_state(self, frame: LowerStateFrame) -> None:
        # Only ever published when low_level_enabled is on (DDS wired up on
        # a Jetson/Raspberry Pi) -- see low_level_reader.py. qos=0 like
        # telemetry: this is decimated but still relatively high-frequency
        # (IMU/motor state), not worth guaranteed delivery.
        topic = f"roverhub/{self._config.site_id}/{self._config.robot_id}/lower_state"
        self._client.publish(topic, frame.model_dump_json(), qos=0)

    def subscribe_commands(self, on_command: Callable[[bytes], None]) -> None:
        """Subscribe to the command topic, and re-subscribe on every reconnect.

        paho is created with clean_session=True (the default), so the broker
        discards this subscription whenever the connection drops. paho's
        automatic reconnect restores the *connection* but not the
        subscriptions -- they only come back if re-issued from on_connect.

        Without that, a single broker blip left the bridge in a state where it
        still published telemetry, heartbeat and registration perfectly (so it
        reported itself online) but silently received no commands ever again.
        That is indistinguishable, from the operator's side, from the event-loop
        starvation bug in dobot_adapter._call: every command just sits at
        "Sending..." forever.
        """
        topic = f"roverhub/{self._config.site_id}/{self._config.robot_id}/commands"
        self._command_handler = on_command
        self._client.on_message = self._on_message
        with self._lock:
            self._subscriptions[topic] = 1
        # Now as well as on every connect: the first CONNACK may already have
        # come and gone. A second SUBSCRIBE to the same topic is harmless.
        self._client.subscribe(topic, qos=1)

    def _on_message(self, client, userdata, message) -> None:
        """paho's thread, for every message on any subscription. A topic with
        its own handler (subscribe_log_requests) goes there; everything else
        is a command, as it was when commands were the only subscription.
        Never raises: an exception here would end paho's loop thread."""
        topic = getattr(message, "topic", None)
        handler = self._handlers.get(topic) if topic is not None else None
        if handler is None:
            handler = self._command_handler
        if handler is None:
            return
        try:
            handler(message.payload)
        except Exception:
            logger.exception("message handler failed for a message on %s", topic)

    def subscribe_log_requests(self, on_request: Callable[[bytes], None]) -> None:
        """roverhub/{site}/{robot}/logs/request (log_feed.py): the backend
        asking for the robot's journal since a time. QoS 1, re-subscribed on
        every reconnect like the command topic. `on_request` runs on paho's
        thread and must hand real work to the event loop."""
        topic = f"roverhub/{self._config.site_id}/{self._config.robot_id}/logs/request"
        self._handlers[topic] = on_request
        self._client.on_message = self._on_message
        with self._lock:
            self._subscriptions[topic] = 1
        self._client.subscribe(topic, qos=1)

    def publish_ack(self, command: Command) -> None:
        topic = f"roverhub/{self._config.site_id}/{self._config.robot_id}/ack"
        self._client.publish(topic, command.model_dump_json(), qos=1)

    def publish_run_event(self, event: RunEvent) -> None:
        # Not retained: a run event is a moment, and the cloud's HTTP upload is
        # the durable copy. qos 1 so a live viewer does not miss a step.
        topic = f"roverhub/{self._config.site_id}/{self._config.robot_id}/run"
        self._client.publish(topic, event.model_dump_json(), qos=1, retain=False)

    def publish_scan(self, frame: ScanFrame) -> None:
        # The lidar in the map frame (scan_feed.py), about twice a second.
        # qos 0 like telemetry, and never retained: a frame is out of date
        # half a second later, and a viewer arriving late wants the next one.
        topic = f"roverhub/{self._config.site_id}/{self._config.robot_id}/scan"
        self._client.publish(topic, frame.model_dump_json(), qos=0, retain=False)

    def publish_logs(self, batch) -> None:
        # A shared.schemas.logs.LogBatch (log_feed.py): the live stream and the
        # answers to log requests. Typed loosely so this module imports nothing
        # newer than it needs (logs.py is 0.0.22). qos 0 and never retained:
        # a late viewer asks for history instead. Nothing logged here at info
        # or above -- the feed reads this process's own journal.
        topic = f"roverhub/{self._config.site_id}/{self._config.robot_id}/logs"
        self._client.publish(topic, batch.model_dump_json(), qos=0, retain=False)

    # The three 0.0.23 topics (docs/02-system-architecture.md). Typed loosely,
    # like publish_logs: survey.py and sensors.py are imported lazily, so this
    # module still imports on a device whose shared/ is older.

    def publish_survey_status(self, status) -> None:
        # A shared.schemas.survey.SurveyStatus (survey_controller.py). Retained,
        # QoS 1: a console that opens mid-survey -- or after one -- reads where
        # it stands without waiting for the next tick.
        topic = f"roverhub/{self._config.site_id}/{self._config.robot_id}/survey/status"
        self._client.publish(topic, status.model_dump_json(), qos=1, retain=True)

    def publish_survey_map(self, frame) -> None:
        # A shared.schemas.survey.SurveyMapFrame, about every 2 s while a survey
        # records. QoS 0 and never retained, like the scan: the next one
        # replaces it, and a late viewer waits two seconds for it.
        topic = f"roverhub/{self._config.site_id}/{self._config.robot_id}/survey/map"
        self._client.publish(topic, frame.model_dump_json(), qos=0, retain=False)

    def publish_lidar_mount(self, status) -> None:
        # A shared.schemas.sensors.LidarMountStatus (lidar_calibration.py).
        # Retained, QoS 1: it changes rarely, and the Sensors panel and the
        # bell read it whenever they open.
        topic = f"roverhub/{self._config.site_id}/{self._config.robot_id}/sensors/lidar_mount"
        self._client.publish(topic, status.model_dump_json(), qos=1, retain=True)

    def publish_nav_path(self, frame) -> None:
        # A shared.schemas.nav_path.NavPathFrame (nav_path_feed.py): the route
        # Nav2 is planning, at most twice a second while a goal walks, and one
        # empty frame when it ends. Typed loosely like the 0.0.23 topics, so
        # this module imports on a device whose shared/ predates 0.0.24. QoS 0
        # and never retained, like the scan: Nav2 replans about once a second,
        # and a late viewer wants the next plan, not one the broker kept.
        topic = f"roverhub/{self._config.site_id}/{self._config.robot_id}/nav/path"
        self._client.publish(topic, frame.model_dump_json(), qos=0, retain=False)

    @staticmethod
    def _parse_broker_url(url: str) -> Tuple[str, int]:
        without_scheme = url.split("://", 1)[-1]
        host, _, port = without_scheme.partition(":")
        return host, int(port) if port else 1883
