"""systemd's notify protocol, for deploy/roverhub-bridge.service's Type=notify
and WatchdogSec (tracker 2-07).

WHY
---
Restart=always restarts a bridge that died. It cannot see one that is still
running but no longer doing anything -- an event loop blocked on a call that
never returns, or spinning. That bridge keeps its MQTT session (paho has its
own thread), so the console can even show it online, while no command, no
heartbeat and no E-Stop is processed. With WatchdogSec the bridge must say
WATCHDOG=1 at least that often, and it says it from a task on the event loop
itself: a loop that is blocked stops saying it, and systemd kills the process
(SIGABRT; faulthandler, enabled in main, writes every thread's stack to the
journal first) and Restart=always starts a fresh one.

READY=1 goes out once the broker is connected and the command intake is wired,
just before the bridge's loops start. Until then systemd shows the unit
`activating`, so `systemctl is-active` means "connected to the cloud". The
robot link is not part of it: the bridge starts with the robot unreachable and
reconnects in-process (robot_link.py); STATUS says which.

The protocol is one datagram per message to the socket in $NOTIFY_SOCKET (a
leading "@" is Linux's abstract namespace). The `systemd` package is not a
dependency, and these few lines are all of it that is needed. Without
$NOTIFY_SOCKET -- a dev machine, the tests, a manual start -- every call is a
no-op, and without $WATCHDOG_USEC (or with $WATCHDOG_PID naming another
process) the watchdog loop does nothing. Never raises: a notify that cannot be
sent costs a log line, never the bridge.
"""
from __future__ import annotations

import asyncio
import logging
import os
import socket
from typing import Callable, Mapping, Optional

logger = logging.getLogger("robot_bridge.sd_notify")

# Ping this many times per watchdog period. systemd suggests every half period;
# a third leaves room for a loop that is busy but healthy.
PINGS_PER_PERIOD = 3


def _default_send(address: str, message: bytes) -> None:
    family = getattr(socket, "AF_UNIX", None)
    if family is None:
        raise OSError("this platform has no AF_UNIX sockets")
    if address.startswith("@"):
        address = "\0" + address[1:]
    sock = socket.socket(family, socket.SOCK_DGRAM)
    try:
        # Non-blocking: a full queue on systemd's side drops this one message
        # rather than stalling the event loop it is sent from.
        sock.setblocking(False)
        sock.connect(address)
        sock.send(message)
    finally:
        sock.close()


class SystemdNotifier:
    def __init__(
        self,
        environ: Optional[Mapping[str, str]] = None,
        send: Callable[[str, bytes], None] = _default_send,
        pid: Callable[[], int] = os.getpid,
    ) -> None:
        env = os.environ if environ is None else environ
        self._address = env.get("NOTIFY_SOCKET") or None
        self._send = send
        self._failures = 0
        self.watchdog_interval_s: Optional[float] = None
        usec = env.get("WATCHDOG_USEC")
        watchdog_pid = env.get("WATCHDOG_PID")
        if self._address and usec:
            try:
                period_s = int(usec) / 1_000_000
            except ValueError:
                logger.warning("ignoring WATCHDOG_USEC=%r: not a number", usec)
                period_s = 0
            for_us = not watchdog_pid or watchdog_pid == str(pid())
            if period_s > 0 and for_us:
                self.watchdog_interval_s = period_s / PINGS_PER_PERIOD

    @property
    def enabled(self) -> bool:
        return self._address is not None

    def notify(self, message: str) -> bool:
        """Send one notification; False if it was not sent (or not enabled)."""
        if self._address is None:
            return False
        try:
            self._send(self._address, message.encode())
        except Exception as exc:  # noqa: BLE001 -- never the bridge's problem
            self._failures += 1
            if self._failures == 1:
                logger.warning("systemd notify failed (%s): %r", message.split("=", 1)[0], exc)
            return False
        return True

    def ready(self, status: Optional[str] = None) -> bool:
        message = "READY=1" if status is None else f"READY=1\nSTATUS={status}"
        return self.notify(message)

    def status(self, text: str) -> bool:
        return self.notify(f"STATUS={text}")

    def stopping(self) -> bool:
        return self.notify("STOPPING=1")

    def watchdog(self) -> bool:
        return self.notify("WATCHDOG=1")

    async def run_watchdog(self, stop_event: asyncio.Event) -> None:
        """Say WATCHDOG=1 every interval from this event loop until
        `stop_event`. Returns at once when the unit has no watchdog."""
        interval = self.watchdog_interval_s
        if interval is None:
            return
        logger.info("systemd watchdog on: pinging every %.1fs", interval)
        while not stop_event.is_set():
            self.watchdog()
            try:
                await asyncio.wait_for(stop_event.wait(), timeout=interval)
            except asyncio.TimeoutError:
                pass
