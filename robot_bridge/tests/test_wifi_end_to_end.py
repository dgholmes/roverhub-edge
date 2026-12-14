"""Saved WiFi end to end, short of a device (schema 0.0.52; guide 28 §2).

Real commands go through the real `CommandSender` into the real
`RobotNetwork`, which runs the real `scripts/roverhub-net` as a child process
(`python -I scripts/roverhub-net request`, JSON on stdin), non-root, with its
test hooks pointed at stubs in tmp_path:

* `ROVERHUB_NMCLI`: a stub nmcli that keeps NetworkManager's state in a JSON
  file -- it loads the keyfiles the helper writes, and brings profiles up and
  down. The bridge's own nmcli reads (`RobotNetwork.saved`) go to the same
  stub, so the report the bridge checks is the one the helper changed;
* `ROVERHUB_SYSTEMD_RUN`: records the transient unit's argv;
* `ROVERHUB_ETC`: /etc/roverhub, with a test WiFi key and robot-id.

The injected runner stands in for sudo: it drops `sudo -n` and runs the helper
with the environment set. The switch itself (`switch-run`, the transient
unit's job) runs in-process through the helper's own `main()`, because its
"WiFi reaches a console" check and its `systemctl show` of the bridge are not
test hooks: a fake reach and the stub systemctl are handed in through `Ctx`.

The password is sealed with Python to the test key, exactly as the console's
WebCrypto does (test_roverhub_net.seal; the TS vector proves the two agree).
"""
import base64
import io
import json
import logging
import os
import subprocess
import sys
from pathlib import Path

import pytest

pytest.importorskip("cryptography")

from cryptography.hazmat.primitives import serialization  # noqa: E402
from cryptography.hazmat.primitives.asymmetric import ec  # noqa: E402

from command_sender import CommandSender  # noqa: E402
from robot_network import NetPaths, RobotNetwork  # noqa: E402
from safety_manager import SafetyManager  # noqa: E402
from shared.schemas.commands import Command  # noqa: E402
from tests.test_command_sender import _StubAdapter  # noqa: E402
from tests.test_roverhub_net import SCRIPT, _kid, _spki, _unescape_keyfile, parse_keyfile, rn, seal  # noqa: E402

ROBOT_ID = "rover-jetson"
NET_BIN = "/usr/local/sbin/roverhub-net"
# Unique, no spaces and no backslashes: the keyfile's escaping cannot hide a
# leak of either from the sweep at the end.
GOOD_PW = "e2eGoodPw-7Qx9Lm"
WRONG_PW = "e2eWrongPw-4Kp2Zr"
PHONE = "Phone Hotspot"
WRONG = "Cafe Guest"
PICT_UUID = "11111111-1111-4111-8111-111111111111"
ROVER_UUID = "22222222-2222-4222-8222-222222222222"
SCAN = {"wifi_PICT": 79, PHONE: 62, WRONG: 48}

# --- the stub programs ----------------------------------------------------------------

STUB = r'''
import json, os, sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
STATE = HERE / "nm.json"
LOG = HERE / "calls.jsonl"

def esc(s):
    return s.replace("\\", "\\\\").replace(":", "\\:")

def out(text="", rc=0, err=""):
    sys.stdout.buffer.write(text.encode("utf-8"))
    sys.stderr.buffer.write(err.encode("utf-8"))
    sys.exit(rc)

def ssid_of(value):
    if value.endswith(";"):
        return bytes(int(x) for x in value[:-1].split(";")).decode("utf-8")
    return value

prog, args = sys.argv[1], sys.argv[2:]
with open(LOG, "a", encoding="utf-8") as f:
    f.write(json.dumps([prog] + args) + "\n")
state = json.loads(STATE.read_text(encoding="utf-8"))
conns = state["connections"]
by_uuid = {c["uuid"]: c for c in conns}

def save():
    STATE.write_text(json.dumps(state), encoding="utf-8")

if prog == "systemd-run":
    out()
if prog == "systemctl":
    if args[:1] == ["is-active"]:
        out(rc=3)
    if args[:1] == ["show"]:
        out(state.get("bridge_status", "") + "\n")
    out()
assert prog == "nmcli", prog
if args == ["-t", "-f", "NAME,UUID,TYPE,ACTIVE", "connection", "show"]:
    out("".join(f"{esc(c['name'])}:{c['uuid']}:802-11-wireless:{'yes' if c['active'] else 'no'}\n"
                for c in conns))
if args == ["-t", "-f", "NAME,UUID,TYPE,ACTIVE,AUTOCONNECT-PRIORITY", "connection", "show"]:
    out("".join(f"{esc(c['name'])}:{c['uuid']}:802-11-wireless:{'yes' if c['active'] else 'no'}:"
                f"{c.get('priority', 0)}\n" for c in conns))
if args[:3] == ["-t", "-g", "802-11-wireless.ssid"]:
    out(esc(by_uuid[args[6]]["ssid"]) + "\n")
if args[:3] == ["-t", "-g", "connection.filename"]:
    out(by_uuid[args[6]].get("filename", "") + "\n")
if args[:3] == ["-t", "-f", "802-11-wireless.ssid,802-11-wireless.mode"]:
    c = by_uuid[args[6]]
    out(f"802-11-wireless.ssid:{esc(c['ssid'])}\n802-11-wireless.mode:infrastructure\n")
if args == ["-t", "-f", "DEVICE,TYPE", "device", "status"]:
    out("wlP1p1s0:wifi\nwg0:wireguard\n")
if args[:2] == ["connection", "load"]:
    sec, kf = None, {}
    for line in Path(args[2]).read_text(encoding="utf-8").splitlines():
        if line.startswith("["):
            sec = line[1:-1]
        elif "=" in line:
            k, _, v = line.partition("=")
            kf[(sec, k)] = v
    uuid = kf[("connection", "uuid")]
    entry = {"name": kf[("connection", "id")], "uuid": uuid, "active": False,
             "ssid": ssid_of(kf[("wifi", "ssid")]), "filename": args[2], "priority": 0}
    state["connections"] = [c for c in conns if c["uuid"] != uuid] + [entry]
    save()
    out()
if args[:3] == ["connection", "delete", "uuid"]:
    state["connections"] = [c for c in conns if c["uuid"] != args[3]]
    save()
    out()
if args[:2] == ["-w", "30"] and args[2:4] == ["connection", "up"]:
    uuid = args[5]
    fail = state.get("up_fail", {}).get(uuid)
    if fail:
        out(rc=4, err=fail + "\n")
    for c in conns:
        c["active"] = c["uuid"] == uuid
    save()
    out(f"Connection successfully activated (D-Bus active path: /x/{uuid})\n")
if args[:3] == ["connection", "down", "uuid"]:
    by_uuid[args[3]]["active"] = False
    save()
    out()
out(rc=10, err="stub nmcli: not faked: " + " ".join(args))
'''


def _make_stubs(stub_dir: Path) -> dict:
    stub_dir.mkdir(parents=True)
    (stub_dir / "stub.py").write_text(STUB, encoding="utf-8")
    progs = {}
    for prog in ("nmcli", "systemd-run", "systemctl"):
        if os.name == "nt":
            path = stub_dir / f"{prog}.cmd"
            path.write_text(f'@"{sys.executable}" "{stub_dir / "stub.py"}" {prog} %*\r\n', encoding="ascii")
        else:
            path = stub_dir / prog
            path.write_text(f'#!/bin/sh\nexec "{sys.executable}" "{stub_dir / "stub.py"}" {prog} "$@"\n',
                            encoding="ascii")
            path.chmod(0o755)
        progs[prog] = str(path)
    return progs


def _state(stub_dir: Path) -> dict:
    return json.loads((stub_dir / "nm.json").read_text(encoding="utf-8"))


def _set_state(stub_dir: Path, **changes) -> None:
    state = _state(stub_dir)
    state.update(changes)
    (stub_dir / "nm.json").write_text(json.dumps(state), encoding="utf-8")


def _uuid_of(stub_dir: Path, ssid: str) -> str:
    (c,) = [c for c in _state(stub_dir)["connections"] if c["ssid"] == ssid]
    return c["uuid"]


# --- the world --------------------------------------------------------------------------

class SudoDroppingRunner:
    """What sudo would do, minus root: `sudo -n <helper> request` runs the
    helper with the interpreter (the shebang's `-I`, never PYTHONPATH), and
    `nmcli` / `systemctl` go to the stubs. Every call is kept, output
    included, for the leak sweep."""

    def __init__(self, progs: dict, env: dict):
        self.progs = progs
        self.env = env
        self.calls = []

    def __call__(self, argv, input=None, timeout=None, **_ignored):
        argv = list(argv)
        if argv[:2] == ["sudo", "-n"]:
            argv = argv[2:]
            assert argv == [NET_BIN, "request"], argv  # the one line the sudoers rule allows
            argv = [sys.executable, "-I", str(SCRIPT), "request"]
        elif argv[0] in self.progs:
            argv = [self.progs[argv[0]], *argv[1:]]
        r = subprocess.run(argv, input=input, capture_output=True, encoding="utf-8", errors="replace",
                           timeout=timeout or 60, env=self.env)
        self.calls.append({"argv": argv, "input": input, "stdout": r.stdout, "stderr": r.stderr,
                           "rc": r.returncode})
        return r

    def helper_calls(self) -> list:
        return [c for c in self.calls if str(SCRIPT) in c["argv"]]


@pytest.fixture
def world(tmp_path, make_config):
    if getattr(os, "geteuid", lambda: 1)() == 0:
        pytest.skip("as root the helper ignores its test hooks and would change the real /etc and NetworkManager")
    etc = tmp_path / "etc" / "roverhub"
    (etc / "system-connections").mkdir(parents=True)
    key = ec.generate_private_key(ec.SECP256R1())
    (etc / "wifi-key.pem").write_bytes(key.private_bytes(
        serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8, serialization.NoEncryption()))
    spki = _spki(key.public_key())
    (etc / "wifi-key.pub").write_text(base64.b64encode(spki).decode() + "\n", encoding="ascii")
    (etc / "robot-id").write_text(ROBOT_ID + "\n", encoding="utf-8")

    stub_dir = tmp_path / "stubs"
    progs = _make_stubs(stub_dir)
    (stub_dir / "nm.json").write_text(json.dumps({
        "bridge_status": "Running; broker=connected:10.66.0.1; busy=no",
        "up_fail": {},
        "connections": [
            # Hand-made (not ours), in use -- as rover-jetson has today.
            {"name": "wifi_PICT", "uuid": PICT_UUID, "active": True, "ssid": "wifi_PICT", "priority": 0},
            {"name": "rover_WIFI", "uuid": ROVER_UUID, "active": False, "ssid": "rover_WIFI", "priority": -10},
        ]}), encoding="utf-8")

    # The stub directory first on PATH: the helper calls `systemctl` by name
    # (no hook), and on Linux that must not be the real one.
    env = dict(os.environ, ROVERHUB_ETC=str(etc), ROVERHUB_NMCLI=progs["nmcli"],
               ROVERHUB_SYSTEMD_RUN=progs["systemd-run"],
               PATH=str(stub_dir) + os.pathsep + os.environ.get("PATH", ""))
    # As on the device: the helper runs `python3 -I`, and nothing sets UTF-8 mode
    # for it or for the stubs. (The stub writes and reads UTF-8 bytes itself.)
    env.pop("PYTHONUTF8", None)
    runner = SudoDroppingRunner(progs, env)
    net = RobotNetwork(NetPaths(net_bin=Path(NET_BIN), key_pub=etc / "wifi-key.pub",
                                saved=etc / "wifi-saved.json", last_change=etc / "wifi-last-change"),
                       runner=runner)
    net.console_wifi = True  # `sudo -n -l` said yes (check_console_wifi needs posix + the real path)

    def report():
        saved = net.saved(SCAN)
        in_use = [s["ssid"] for s in saved or () if s["in_use"]]
        return {"in_use": "wifi", "wifi": {"ssid": in_use[0] if in_use else None, "signal_pct": 79},
                "saved_wifi": saved}

    events = []
    sender = CommandSender(
        _StubAdapter(), SafetyManager(make_config(robot_id=ROBOT_ID)), lambda c: events.append(c.model_dump_json()),
        battery_percent_provider=lambda: 80.0, cmd_timeout_s=60.0,
        robot_network=net, network_report=report, network_changed=lambda: events.append("network_changed"))
    return {"etc": etc, "stub_dir": stub_dir, "progs": progs, "runner": runner, "net": net, "sender": sender,
            "events": events, "pub": key.public_key(), "kid": _kid(spki)}


def _cmd(kind, params, n):
    return Command(command_id=f"e2e-{n}-{kind}", robot_id=ROBOT_ID, type=kind, label=kind, params=params,
                   initiated_by="engineer-eve")


async def _save(w, ssid, password, n):
    sealed = seal(w["pub"], w["kid"], ROBOT_ID, ssid, password)
    return await w["sender"].handle_command(
        _cmd("SAVE_WIFI", {"ssid": ssid, "security": "wpa-psk", "sealed": sealed, "hidden": False}, n))


def _switch_run(w, reaches):
    """The transient unit's job, as systemd would start it: the argv the
    helper handed systemd-run, through the helper's own main()."""
    log = [json.loads(line) for line in (w["stub_dir"] / "calls.jsonl").read_text(encoding="utf-8").splitlines()]
    argv = [a for a in log if a[0] == "systemd-run"][-1]
    i = argv.index("switch-run")
    assert os.path.realpath(argv[i - 1]) == os.path.realpath(SCRIPT)
    to_uuid, from_uuid = argv[i + 1], argv[i + 2]
    etc = w["etc"]
    ctx = rn.Ctx(paths=rn.Paths(etc=etc, nm_dir=etc / "system-connections"), nmcli=w["progs"]["nmcli"],
                 systemctl=w["progs"]["systemctl"], reaches=reaches, sleep=lambda s: None)
    out, err = io.StringIO(), io.StringIO()
    rc = rn.main(["switch-run", to_uuid, from_uuid], stdout=out, stderr=err, ctx=ctx)
    return rc, out.getvalue() + err.getvalue(), (to_uuid, from_uuid)


# --- the run -------------------------------------------------------------------------------

async def test_saved_wifi_end_to_end(world, caplog):
    w = world
    caplog.set_level(logging.DEBUG)
    worker_output = []

    # 1. Save -> {saved: ssid}; the keyfile holds the password, sealed only in transit.
    result = await _save(w, PHONE, GOOD_PW, 1)
    assert result.current_stage == "execution_completed", result.failure_reason
    assert result.result == {"saved": PHONE}
    (helper,) = w["runner"].helper_calls()
    assert helper["rc"] == 0 and json.loads(helper["stdout"])["profile"] == "roverhub-wifi-1"
    sent = json.loads(helper["input"])
    assert sent["op"] == "add" and sent["robot_id"] == ROBOT_ID and "sealed" in sent
    keyfile = w["etc"] / "system-connections" / "roverhub-wifi-1.nmconnection"
    kf = parse_keyfile(keyfile.read_text(encoding="utf-8"))
    assert _unescape_keyfile(kf["wifi-security"]["psk"]) == GOOD_PW
    assert kf["wifi"]["ssid"] == PHONE and kf["wifi"]["powersave"] == "2"
    saved = {s["ssid"]: s for s in w["net"].saved(SCAN)}
    assert saved[PHONE]["by_hand"] is False and saved[PHONE]["added_by"] == "engineer-eve"
    assert saved["wifi_PICT"]["by_hand"] is True and saved["rover_WIFI"]["own_ap"] is True

    # 2. Forget the network in use -> refused by the bridge; the helper is never asked.
    before = len(w["runner"].helper_calls())
    result = await w["sender"].handle_command(_cmd("FORGET_WIFI", {"ssid": "wifi_PICT"}, 2))
    assert result.current_stage == "execution_failed"
    assert result.failure_reason.startswith("REJECTED_WIFI_IN_USE"), result.failure_reason
    assert len(w["runner"].helper_calls()) == before

    # 3. Switch now -> {switching: true}; the worker finds a console -> switched.
    result = await w["sender"].handle_command(_cmd("SWITCH_WIFI", {"ssid": PHONE}, 3))
    assert result.current_stage == "execution_completed", result.failure_reason
    assert result.result == {"switching": True, "ssid": PHONE}
    assert w["net"].last_change()["outcome"] == "requested"
    rc, text, (to_uuid, from_uuid) = _switch_run(w, reaches=lambda iface: iface == "wlP1p1s0")
    worker_output.append(text)
    assert rc == 0, text
    assert (to_uuid, from_uuid) == (_uuid_of(w["stub_dir"], PHONE), PICT_UUID)
    last = w["net"].last_change()
    assert last["outcome"] == "switched", last
    assert (last["from_ssid"], last["to_ssid"], last["by"]) == ("wifi_PICT", PHONE, "engineer-eve")
    assert {s["ssid"]: s["in_use"] for s in w["net"].saved(SCAN)}[PHONE] is True

    # 4. A wrong password: NetworkManager says no-secrets, no console -> reverted, "wrong password".
    result = await _save(w, WRONG, WRONG_PW, 4)
    assert result.current_stage == "execution_completed", result.failure_reason
    _set_state(w["stub_dir"], up_fail={_uuid_of(w["stub_dir"], WRONG): (
        "Error: Connection activation failed: Secrets were required, but not provided (reason: no-secrets)")})
    result = await w["sender"].handle_command(_cmd("SWITCH_WIFI", {"ssid": WRONG}, 5))
    assert result.result == {"switching": True, "ssid": WRONG}, result.failure_reason
    rc, text, _ = _switch_run(w, reaches=lambda iface: False)
    worker_output.append(text)
    assert rc == 1
    last = w["net"].last_change()
    assert (last["outcome"], last["reason"]) == ("reverted", "wrong password"), last
    assert (last["from_ssid"], last["to_ssid"]) == (PHONE, WRONG)
    in_use = {s["ssid"]: s["in_use"] for s in w["net"].saved(SCAN)}
    assert in_use[PHONE] is True and in_use[WRONG] is False  # the previous network came back

    # 5. And back to wifi_PICT (a hand-made profile may be switched to, never replaced).
    result = await w["sender"].handle_command(_cmd("SWITCH_WIFI", {"ssid": "wifi_PICT"}, 6))
    assert result.current_stage == "execution_completed", result.failure_reason
    rc, text, _ = _switch_run(w, reaches=lambda iface: True)
    worker_output.append(text)
    assert rc == 0 and w["net"].last_change()["outcome"] == "switched"

    # 6. The sweep: the plaintext is in the keyfiles NetworkManager reads, and nowhere else.
    assert WRONG_PW in (w["etc"] / "system-connections" / "roverhub-wifi-2.nmconnection").read_text(
        encoding="utf-8")
    places = {
        "acks": "\n".join(e for e in w["events"] if e != "network_changed"),
        "log": caplog.text,
        "bridge-side argv, stdin and child output": json.dumps(w["runner"].calls),
        "stub-recorded argv": (w["stub_dir"] / "calls.jsonl").read_text(encoding="utf-8"),
        "NetworkManager stub state": (w["stub_dir"] / "nm.json").read_text(encoding="utf-8"),
        "sidecar wifi-saved.json": (w["etc"] / "wifi-saved.json").read_text(encoding="utf-8"),
        "wifi-last-change": (w["etc"] / "wifi-last-change").read_text(encoding="utf-8"),
        "switch-run output": "\n".join(worker_output),
    }
    assert places["acks"] and places["stub-recorded argv"] and places["log"]
    for where, text in places.items():
        for secret in (GOOD_PW, WRONG_PW):
            assert secret not in text, f"the password leaked into {where}"
    # Nothing but the two keyfiles (and the private key) under ETC holds it either.
    for path in w["etc"].rglob("*"):
        if path.is_file() and path.suffix != ".nmconnection":
            data = path.read_bytes()
            assert GOOD_PW.encode() not in data and WRONG_PW.encode() not in data, path
