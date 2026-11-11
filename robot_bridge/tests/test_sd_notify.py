"""sd_notify: systemd's READY/WATCHDOG protocol, a no-op off systemd."""
import asyncio
import logging
import os
import socket
import tempfile

import pytest

from sd_notify import PINGS_PER_PERIOD, SystemdNotifier


class Sent:
    def __init__(self, fail=False):
        self.messages = []
        self.fail = fail

    def __call__(self, address, message):
        if self.fail:
            raise OSError("no listener")
        self.messages.append((address, message.decode()))


def test_without_notify_socket_everything_is_a_no_op():
    sent = Sent()
    notifier = SystemdNotifier(environ={}, send=sent)
    assert notifier.enabled is False and notifier.watchdog_interval_s is None
    assert notifier.ready() is False and notifier.watchdog() is False and notifier.stopping() is False
    assert sent.messages == []


async def test_without_a_watchdog_the_loop_returns_at_once():
    notifier = SystemdNotifier(environ={"NOTIFY_SOCKET": "/run/x"}, send=Sent())
    await asyncio.wait_for(notifier.run_watchdog(asyncio.Event()), 0.5)


def test_ready_status_and_stopping_go_to_the_socket():
    sent = Sent()
    notifier = SystemdNotifier(environ={"NOTIFY_SOCKET": "/run/systemd/notify"}, send=sent)
    notifier.ready("running: E-Stop LATCHED, control: nobody")
    notifier.status("hello")
    notifier.stopping()
    assert sent.messages == [
        ("/run/systemd/notify", "READY=1\nSTATUS=running: E-Stop LATCHED, control: nobody"),
        ("/run/systemd/notify", "STATUS=hello"),
        ("/run/systemd/notify", "STOPPING=1"),
    ]


def test_the_watchdog_interval_is_a_fraction_of_watchdog_usec():
    notifier = SystemdNotifier(environ={"NOTIFY_SOCKET": "@x", "WATCHDOG_USEC": "30000000"}, send=Sent())
    assert notifier.watchdog_interval_s == pytest.approx(30.0 / PINGS_PER_PERIOD)


@pytest.mark.parametrize("env", [
    {"NOTIFY_SOCKET": "@x", "WATCHDOG_USEC": "30000000", "WATCHDOG_PID": "1"},  # someone else's
    {"NOTIFY_SOCKET": "@x", "WATCHDOG_USEC": "nonsense"},
    {"NOTIFY_SOCKET": "@x", "WATCHDOG_USEC": "0"},
    {"WATCHDOG_USEC": "30000000"},  # no socket to say it on
])
def test_no_watchdog_when_it_is_not_ours(env):
    assert SystemdNotifier(environ=env, send=Sent(), pid=lambda: 4242).watchdog_interval_s is None


def test_a_watchdog_pid_naming_us_is_ours():
    env = {"NOTIFY_SOCKET": "@x", "WATCHDOG_USEC": "3000000", "WATCHDOG_PID": "4242"}
    assert SystemdNotifier(environ=env, send=Sent(), pid=lambda: 4242).watchdog_interval_s == 1.0


async def test_the_watchdog_pings_from_the_loop_until_stopped():
    sent = Sent()
    notifier = SystemdNotifier(environ={"NOTIFY_SOCKET": "@x", "WATCHDOG_USEC": "30000"}, send=sent)
    stop = asyncio.Event()
    task = asyncio.create_task(notifier.run_watchdog(stop))
    await asyncio.sleep(0.06)
    stop.set()
    await asyncio.wait_for(task, 0.5)
    pings = [m for _, m in sent.messages if m == "WATCHDOG=1"]
    assert len(pings) >= 3


async def test_a_blocked_loop_stops_the_pings():
    """The point of pinging from the loop: while it is blocked, nothing is said."""
    import time

    sent = Sent()
    notifier = SystemdNotifier(environ={"NOTIFY_SOCKET": "@x", "WATCHDOG_USEC": "30000"}, send=sent)
    stop = asyncio.Event()
    task = asyncio.create_task(notifier.run_watchdog(stop))
    await asyncio.sleep(0.02)
    before = len(sent.messages)
    time.sleep(0.1)  # the loop is blocked: ten intervals pass
    assert len(sent.messages) == before
    stop.set()
    await asyncio.wait_for(task, 0.5)


def test_a_failing_send_never_raises_and_logs_once(caplog):
    notifier = SystemdNotifier(environ={"NOTIFY_SOCKET": "@x"}, send=Sent(fail=True))
    with caplog.at_level(logging.WARNING, logger="robot_bridge.sd_notify"):
        assert notifier.ready() is False
        assert notifier.watchdog() is False
    assert len([r for r in caplog.records if "systemd notify failed" in r.getMessage()]) == 1


@pytest.mark.skipif(not hasattr(socket, "AF_UNIX") or os.name != "posix", reason="needs AF_UNIX datagrams")
def test_the_real_sender_delivers_a_datagram():
    with tempfile.TemporaryDirectory() as tmp:
        path = os.path.join(tmp, "notify")
        server = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        server.bind(path)
        try:
            assert SystemdNotifier(environ={"NOTIFY_SOCKET": path}).ready() is True
            assert server.recv(64) == b"READY=1"
        finally:
            server.close()
