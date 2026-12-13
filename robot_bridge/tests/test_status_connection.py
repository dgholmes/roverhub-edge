"""systemd STATUS's broker and busy parts (main.describe_connection), which
scripts/roverhub-mode parses: it waits for `broker=connected:<host>` after a
mode switch and refuses a switch while `busy=` is anything but `no`."""
import asyncio
import re

from main import describe_connection, refresh_status

# What roverhub-mode's sed expressions take out of StatusText.
BROKER = re.compile(r"; broker=([^;]*)")
BUSY = re.compile(r"; busy=([^;]*)")


def _parts(text):
    return BROKER.search(text).group(1), BUSY.search(text).group(1)


def test_connected_idle():
    text = describe_connection(True, "roverhub-cloud", None, None)
    assert text == "; broker=connected:roverhub-cloud; busy=no"


def test_disconnected_names_no_host():
    assert describe_connection(False, "10.66.0.1", None, None) == "; broker=disconnected; busy=no"


def test_a_run_comes_before_its_mission_control_owner():
    text = describe_connection(True, "10.66.0.1", "run-42", "mission:run-42")
    assert _parts(text) == ("connected:10.66.0.1", "run:run-42")


def test_a_paused_run_is_busy_whoever_holds_control():
    assert _parts(describe_connection(True, "h", "run-1", "alice"))[1] == "run:run-1"


def test_control_without_a_run():
    assert _parts(describe_connection(True, "h", None, "operator-dev"))[1] == "control:operator-dev"


def test_values_never_break_the_fields():
    text = describe_connection(True, "a b;c", "r 1;x=y", None)
    assert _parts(text) == ("connected:a_b_c", "run:r_1_x_y")
    assert text.count(";") == 2


def test_appends_to_the_existing_status_text():
    full = "running: robot link up (quad), E-Stop clear, control: nobody" + describe_connection(
        True, "roverhub-cloud", None, None)
    assert full.startswith("running: robot link up")
    assert _parts(full) == ("connected:roverhub-cloud", "no")


async def test_refresh_status_calls_until_stopped():
    calls = []
    stop = asyncio.Event()

    def set_status():
        calls.append(1)
        if len(calls) == 3:
            stop.set()

    await asyncio.wait_for(refresh_status(set_status, stop, interval_s=0.01), timeout=2)
    assert len(calls) == 3


async def test_refresh_status_survives_a_failing_send():
    stop = asyncio.Event()
    calls = []

    def set_status():
        calls.append(1)
        if len(calls) == 2:
            stop.set()
        raise RuntimeError("boom")

    await asyncio.wait_for(refresh_status(set_status, stop, interval_s=0.01), timeout=2)
    assert len(calls) == 2
