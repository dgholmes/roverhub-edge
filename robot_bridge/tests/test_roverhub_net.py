"""scripts/roverhub-net, the one root helper for network changes (schema 0.0.52).

The script has no .py suffix, so it is loaded with an explicit SourceFileLoader.
Everything here runs in-process against a fake nmcli / systemd-run / systemctl
(the `FakeSystem` runner), a fake clock and a fake "WiFi reaches a console"
check, in temporary directories. Nothing touches a device or NetworkManager.
Spec: the root repo's docs/superpowers/specs/
2026-12-14-robot-network-status-wifi-and-hotspot-design.md, section 8.
"""
import base64
import hashlib
import importlib.machinery
import importlib.util
import io
import json
import os
import subprocess
import sys
from datetime import datetime, timedelta, timezone
from pathlib import Path

import pytest
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.hazmat.primitives.ciphers.aead import AESGCM
from cryptography.hazmat.primitives.kdf.hkdf import HKDF

SCRIPT = Path(__file__).resolve().parents[2] / "scripts" / "roverhub-net"
VECTOR = Path(__file__).resolve().parent / "fixtures" / "wifi_seal_vector.json"

_loader = importlib.machinery.SourceFileLoader("roverhub_net", str(SCRIPT))
_spec = importlib.util.spec_from_loader("roverhub_net", _loader)
rn = importlib.util.module_from_spec(_spec)
sys.modules["roverhub_net"] = rn  # dataclasses look their module up here
_loader.exec_module(rn)

ROBOT_ID = "rover-jetson"
PASSWORD = "Pl@in text pw\\;#=x"  # spaces, a backslash, ; # = : the keyfile escapes
WEIRD_SSID = '-x "a b" 한글'


# --- keys and a Python sealer (the browser does the same with WebCrypto) -------

def _spki(pub) -> bytes:
    return pub.public_bytes(serialization.Encoding.DER, serialization.PublicFormat.SubjectPublicKeyInfo)


def _kid(spki: bytes) -> str:
    return hashlib.sha256(spki).hexdigest()[:16]


@pytest.fixture(scope="module")
def robot_key():
    priv = ec.generate_private_key(ec.SECP256R1())
    pem = priv.private_bytes(serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8,
                             serialization.NoEncryption())
    return priv, pem, _kid(_spki(priv.public_key()))


def seal(pub, kid: str, robot_id: str, ssid: str, password: str, v: int = 1) -> dict:
    eph = ec.generate_private_key(ec.SECP256R1())
    epk = _spki(eph.public_key())
    info = f"roverhub-wifi-v1|{robot_id}|{ssid}".encode()
    key = HKDF(algorithm=hashes.SHA256(), length=32, salt=epk, info=info).derive(eph.exchange(ec.ECDH(), pub))
    iv = os.urandom(12)
    ct = AESGCM(key).encrypt(iv, password.encode(), info)
    b64 = lambda b: base64.b64encode(b).decode()  # noqa: E731
    return {"v": v, "kid": kid, "epk_b64": b64(epk), "iv_b64": b64(iv), "ct_b64": b64(ct)}


# --- a fake system ----------------------------------------------------------------

def _esc(s: str) -> str:
    """nmcli -t escaping of one field."""
    return s.replace("\\", "\\\\").replace(":", "\\:")


def _unescape_keyfile(v: str) -> str:
    out, i = [], 0
    table = {"s": " ", "\\": "\\", "n": "\n", "t": "\t", "r": "\r"}
    while i < len(v):
        if v[i] == "\\" and i + 1 < len(v):
            out.append(table[v[i + 1]])
            i += 2
        else:
            out.append(v[i])
            i += 1
    return "".join(out)


def parse_keyfile(text: str) -> dict:
    sections, cur = {}, None
    for line in text.splitlines():
        if line.startswith("[") and line.endswith("]"):
            cur = sections.setdefault(line[1:-1], {})
        elif "=" in line:
            k, _, v = line.partition("=")
            cur[k] = v
    return sections


def keyfile_ssid_bytes(value: str) -> bytes:
    if value.endswith(";"):
        return bytes(int(x) for x in value[:-1].split(";"))
    return value.encode()


class FakeSystem:
    """nmcli, systemd-run and systemctl, as one runner. Connections are dicts:
    name, uuid, type, active, ssid."""

    def __init__(self, connections=None):
        self.connections = list(connections or [])
        self.calls = []
        self.inputs = []
        self.up_results = {}          # uuid -> (rc, stderr)
        self.unit_active = False
        self.status_text = "Running; broker=connected:10.66.0.1; busy=no"
        self.load_fails = False
        self.scan_lines = ["*:wifi_PICT:72:WPA2", " :Cafe\\:Guest:40:", " :New Net:55:WPA3",
                           " :Mixed:50:WPA2 WPA3", " :Corp:45:WPA2 802.1X", " ::30:WPA2"]

    def __call__(self, argv, input=None, timeout=None):
        argv = [str(a) for a in argv]
        self.calls.append(argv)
        self.inputs.append(input)
        prog, args = argv[0], argv[1:]
        ok = lambda out="": subprocess.CompletedProcess(argv, 0, out, "")  # noqa: E731
        if prog == "systemd-run":
            return ok()
        if prog == "systemctl":
            if args[:1] == ["is-active"]:
                return subprocess.CompletedProcess(argv, 0 if self.unit_active else 3, "", "")
            if args[:1] == ["show"]:
                return ok(self.status_text + "\n")
            return ok()
        assert prog == "nmcli", argv
        if args == ["-t", "-f", "NAME,UUID,TYPE,ACTIVE", "connection", "show"]:
            return ok("".join(f"{_esc(c['name'])}:{c['uuid']}:{c['type']}:{'yes' if c['active'] else 'no'}\n"
                              for c in self.connections))
        if args[:5] == ["-t", "-f", "802-11-wireless.ssid,802-11-wireless.mode", "connection", "show"] \
                and args[5] == "uuid":
            c = self._by_uuid(args[6])
            return ok(f"802-11-wireless.ssid:{_esc(c['ssid'])}\n"
                      f"802-11-wireless.mode:{c.get('mode', 'infrastructure')}\n")
        if args[:5] == ["-t", "-g", "connection.filename", "connection", "show"] and args[5] == "uuid":
            return ok(self._by_uuid(args[6]).get("filename", "") + "\n")
        if args[:2] == ["connection", "load"]:
            if self.load_fails:
                return subprocess.CompletedProcess(argv, 1, "", "Error: failed to load")
            kf = parse_keyfile(Path(args[2]).read_text(encoding="utf-8"))
            ssid = keyfile_ssid_bytes(kf["wifi"]["ssid"]).decode()
            self.connections = [c for c in self.connections if c["uuid"] != kf["connection"]["uuid"]]
            self.connections.append({"name": kf["connection"]["id"], "uuid": kf["connection"]["uuid"],
                                     "type": "802-11-wireless", "active": False, "ssid": ssid,
                                     "filename": args[2]})
            return ok()
        if args[:2] == ["connection", "down"] and args[2] == "uuid":
            self._by_uuid(args[3])["active"] = False
            return ok()
        if args[:2] == ["connection", "delete"] and args[2] == "uuid":
            self.connections = [c for c in self.connections if c["uuid"] != args[3]]
            return ok()
        if args[:4] == ["-w", "30", "connection", "up"] and args[4] == "uuid":
            rc, err = self.up_results.get(args[5], (0, ""))
            if rc == 0:
                for c in self.connections:
                    if c["type"] == "802-11-wireless":
                        c["active"] = c["uuid"] == args[5]
            return subprocess.CompletedProcess(argv, rc, "", err)
        if args == ["-t", "-f", "DEVICE,TYPE", "device", "status"]:
            return ok("wlP1p1s0:wifi\nusb0:ethernet\nwg0:wireguard\n")
        if args[:4] == ["-t", "-f", "IN-USE,SSID,SIGNAL,SECURITY", "device"]:
            return ok("\n".join(self.scan_lines) + "\n")
        raise AssertionError(f"unexpected nmcli call {argv}")

    def _by_uuid(self, uuid):
        for c in self.connections:
            if c["uuid"] == uuid:
                return c
        raise AssertionError(uuid)

    def nmcli_argvs(self):
        return [c for c in self.calls if c[0] == "nmcli"]


PICT = {"name": "wifi_PICT", "uuid": "11111111-1111-1111-1111-111111111111", "type": "802-11-wireless",
        "active": True, "ssid": "wifi_PICT"}
OWN_AP = {"name": "rover_WIFI", "uuid": "22222222-2222-2222-2222-222222222222", "type": "802-11-wireless",
          "active": False, "ssid": "rover_WIFI"}
WG = {"name": "wg0", "uuid": "33333333-3333-3333-3333-333333333333", "type": "wireguard",
      "active": True, "ssid": ""}


class Clock:
    """A wall clock (which NTP may step) and a monotonic one; sleep moves both."""

    def __init__(self):
        self.t = datetime(2026, 12, 14, 9, 0, 0, tzinfo=timezone.utc)
        self.mono = 1000.0

    def now(self):
        return self.t

    def monotonic(self):
        return self.mono

    def sleep(self, s):
        self.t += timedelta(seconds=s)
        self.mono += s


@pytest.fixture
def env(tmp_path, robot_key):
    etc = tmp_path / "etc-roverhub"
    nm = tmp_path / "system-connections"
    etc.mkdir()
    nm.mkdir()
    (etc / "wifi-key.pem").write_bytes(robot_key[1])
    fake = FakeSystem([dict(PICT), dict(OWN_AP), dict(WG)])
    clock = Clock()
    ctx = rn.Ctx(paths=rn.Paths(etc=etc, nm_dir=nm), runner=fake, now=clock.now, sleep=clock.sleep,
                 monotonic=clock.monotonic, reaches=lambda iface: True)
    return ctx, fake, clock


def run_main(ctx, argv, obj=None, raw=None):
    data = raw if raw is not None else json.dumps(obj).encode()
    out, err = io.StringIO(), io.StringIO()
    code = rn.main(argv, stdin=io.BytesIO(data), stdout=out, stderr=err, ctx=ctx)
    lines = out.getvalue().splitlines()
    return code, (json.loads(lines[0]) if lines else None), out.getvalue(), err.getvalue()


def add_req(robot_key, ssid="New Net", security="wpa-psk", password=PASSWORD, by="alice"):
    priv, _pem, kid = robot_key
    return {"op": "add", "ssid": ssid, "security": security, "hidden": False, "robot_id": ROBOT_ID,
            "initiated_by": by, "sealed": seal(priv.public_key(), kid, ROBOT_ID, ssid, password)}


# --- validation ---------------------------------------------------------------------

def test_validate_rejects_plain_password_in_request_mode(robot_key):
    req = {"op": "add", "ssid": "x", "security": "wpa-psk", "password": "plaintext1"}
    with pytest.raises(rn.Refused) as e:
        rn.validate_request(req, "request")
    assert e.value.code == "REJECTED_INVALID_PARAMS"
    assert "plaintext1" not in str(e.value)
    # Phase 3's setup page may, and only it.
    assert rn.validate_request(req, "setup")["password"] == "plaintext1"
    # A sealed one is fine under request.
    assert rn.validate_request(add_req(robot_key), "request")["op"] == "add"


def test_validate_rejects_unknown_op_and_oversize(env, robot_key):
    for bad in ({"op": "format"}, {"op": "hotspot"}, {"op": "scan", "extra": 1}, {"op": "remove"},
                {"op": "remove", "ssid": "a\nb"}, {"op": "remove", "ssid": "x" * 33},
                {"op": "add", "ssid": "x", "security": "open", "sealed": add_req(robot_key)["sealed"]},
                {"op": "add", "ssid": "x", "security": "wpa-psk", "hidden": 1, "robot_id": ROBOT_ID,
                 "sealed": add_req(robot_key)["sealed"]},
                {"op": "add", "ssid": "x", "security": "wep"}, ["op", "scan"]):
        with pytest.raises(rn.Refused) as e:
            rn.validate_request(bad, "request")
        assert e.value.code == "REJECTED_INVALID_PARAMS", bad
    ctx, fake, _ = env
    code, out, _, _ = run_main(ctx, ["request"], raw=b'{"op":"scan","pad":"' + b"x" * 4100 + b'"}')
    assert code == 1 and out["ok"] is False and out["code"] == "REJECTED_INVALID_PARAMS"
    code, out, _, _ = run_main(ctx, ["request"], raw=b"not json")
    assert code == 1 and out["code"] == "REJECTED_INVALID_PARAMS"
    code, out, _, _ = run_main(ctx, ["request"], raw=b'{"op":"scan","op":"add"}')
    assert code == 1 and out["code"] == "REJECTED_INVALID_PARAMS"
    assert fake.calls == []  # nothing ran for any of them


def test_bad_usage_exits_2(env):
    ctx, _, _ = env
    for argv in ([], ["bogus"], ["request", "extra"], ["switch-run"]):
        code, _, _, _ = run_main(ctx, argv, obj={"op": "scan"})
        assert code == 2, argv


def test_script_runs_as_a_program():
    """The real file, run by the interpreter: bad usage is exit 2, and nothing
    on stdin is echoed."""
    r = subprocess.run([sys.executable, str(SCRIPT), "nope"], input=b"", capture_output=True, timeout=30)
    assert r.returncode == 2
    r = subprocess.run([sys.executable, str(SCRIPT), "request"], input=b"x" * 5000, capture_output=True,
                       timeout=30)
    assert r.returncode == 1
    assert json.loads(r.stdout)["code"] == "REJECTED_INVALID_PARAMS"
    assert b"xxxx" not in r.stdout + r.stderr


# --- sealing ------------------------------------------------------------------------

def test_open_round_trip(robot_key):
    priv, pem, kid = robot_key
    for ssid, pw in (("New Net", PASSWORD), (WEIRD_SSID, "x" * 63)):
        sealed = seal(priv.public_key(), kid, ROBOT_ID, ssid, pw)
        assert rn.open_sealed(sealed, pem, ROBOT_ID, ssid) == pw


def test_open_refuses_wrong_aad_and_kid(robot_key):
    priv, pem, kid = robot_key
    sealed = seal(priv.public_key(), kid, ROBOT_ID, "New Net", PASSWORD)
    other = ec.generate_private_key(ec.SECP256R1())
    other_kid = _kid(_spki(other.public_key()))
    cases = [
        (sealed, ROBOT_ID, "Other Net"),                           # another SSID
        (sealed, "rover-pi", "New Net"),                           # another robot
        ({**sealed, "kid": "0123456789abcdef"}, ROBOT_ID, "New Net"),  # wrong kid
        (seal(other.public_key(), other_kid, ROBOT_ID, "New Net", PASSWORD), ROBOT_ID, "New Net"),  # other key
        (seal(other.public_key(), kid, ROBOT_ID, "New Net", PASSWORD), ROBOT_ID, "New Net"),  # forged kid
        ({**sealed, "ct_b64": "!!!"}, ROBOT_ID, "New Net"),         # bad base64
        ({**sealed, "iv_b64": base64.b64encode(b"short").decode()}, ROBOT_ID, "New Net"),
        ({**sealed, "epk_b64": base64.b64encode(b"\x30\x00").decode()}, ROBOT_ID, "New Net"),
        ({**sealed, "v": 2}, ROBOT_ID, "New Net"),
    ]
    for s, rid, ssid in cases:
        with pytest.raises(rn.Refused) as e:
            rn.open_sealed(s, pem, rid, ssid)
        assert e.value.code == "REJECTED_WIFI_SEALED_FOR_ANOTHER_KEY"
        assert e.value.__cause__ is None and e.value.__suppress_context__


def test_ts_vector_opens():
    """The browser's seal (roverhub-frontend/src/lib/wifiSeal.ts, via
    scripts/make-wifi-seal-vector.ts) opens here byte for byte: a non-ASCII
    SSID with a space, a test-only key."""
    v = json.loads(VECTOR.read_text(encoding="utf-8"))
    got = rn.open_sealed(v["sealed"], v["robot_priv_pem"].encode(), v["robot_id"], v["ssid"])
    assert got == v["plaintext"]
    assert v["ssid"] != v["ssid"].encode("ascii", "ignore").decode()  # the vector exercises UTF-8
    with pytest.raises(rn.Refused):  # the AAD binds the SSID across languages too
        rn.open_sealed(v["sealed"], v["robot_priv_pem"].encode(), v["robot_id"], v["ssid"] + "x")


# --- the keyfile --------------------------------------------------------------------

def test_keyfile_has_the_pinned_keys():
    kf = parse_keyfile(rn.keyfile_text("roverhub-wifi-1", "wifi_PICT", "wpa-psk", PASSWORD, False,
                                       uuid="44444444-4444-4444-4444-444444444444"))
    assert kf["connection"] == {"id": "roverhub-wifi-1", "uuid": "44444444-4444-4444-4444-444444444444",
                                "type": "wifi", "autoconnect": "true", "autoconnect-priority": "0"}
    assert kf["wifi"] == {"mode": "infrastructure", "ssid": "wifi_PICT", "hidden": "false", "powersave": "2"}
    assert kf["wifi-security"]["key-mgmt"] == "wpa-psk"
    assert _unescape_keyfile(kf["wifi-security"]["psk"]) == PASSWORD
    assert kf["ipv4"] == {"method": "auto", "route-metric": "600"}
    assert kf["ipv6"] == {"method": "auto"}
    sae = parse_keyfile(rn.keyfile_text("roverhub-wifi-2", "x", "sae", " lead and trail ", True))
    assert sae["wifi-security"]["key-mgmt"] == "sae" and sae["wifi"]["hidden"] == "true"
    assert _unescape_keyfile(sae["wifi-security"]["psk"]) == " lead and trail "
    assert not sae["wifi-security"]["psk"].startswith(" ")
    open_ = parse_keyfile(rn.keyfile_text("roverhub-wifi-3", "Cafe", "open", None, False))
    assert "wifi-security" not in open_


def test_keyfile_ssid_byte_list_for_unsafe_names():
    for ssid in (WEIRD_SSID, "a;b", "a=b", " lead", "trail ", "back\\slash", "1234", "카페"):
        kf = parse_keyfile(rn.keyfile_text("roverhub-wifi-1", ssid, "open", None, False))
        value = kf["wifi"]["ssid"]
        assert value.endswith(";"), ssid
        assert keyfile_ssid_bytes(value) == ssid.encode(), ssid


def test_keyfile_refuses_injection_in_psk():
    for bad in ("short", "x" * 64 + "y", "line\nbreak1", "tab\there12", "한글비밀번호입니다"):
        with pytest.raises(rn.Refused) as e:
            rn.keyfile_text("roverhub-wifi-1", "x", "wpa-psk", bad, False)
        assert e.value.code == "REJECTED_INVALID_PARAMS"
        assert bad not in e.value.message
    # 64 hex digits is a raw PSK, allowed.
    rn.keyfile_text("roverhub-wifi-1", "x", "wpa-psk", "a" * 64, False)


def test_profile_name():
    assert rn.profile_name("x", []) == "roverhub-wifi-1"
    assert rn.profile_name("x", ["roverhub-wifi-1", "roverhub-wifi-3", "wifi_PICT"]) == "roverhub-wifi-2"


def test_keyfile_is_0600_and_atomic(tmp_path):
    fake = FakeSystem()
    text = rn.keyfile_text("roverhub-wifi-1", "x", "wpa-psk", PASSWORD, False, uuid="u-1")
    path = rn.write_profile(tmp_path, "roverhub-wifi-1", text, runner=fake)
    assert path == tmp_path / "roverhub-wifi-1.nmconnection"
    assert path.read_text(encoding="utf-8") == text
    if os.name == "nt":
        pass  # Windows has no POSIX mode bits; the 0600 assertion holds on the device (Linux) only.
    else:
        assert (path.stat().st_mode & 0o777) == 0o600
    assert fake.nmcli_argvs() == [["nmcli", "connection", "load", str(path)]]
    assert sorted(p.name for p in tmp_path.iterdir()) == ["roverhub-wifi-1.nmconnection"]

    # A write that fails half way leaves no file at all: no partial keyfile, no temp.
    class Boom(Exception):
        pass

    def bad_write(fd, data):
        raise Boom()

    real = rn._write_all
    rn._write_all = bad_write
    try:
        with pytest.raises(Boom):
            rn.write_profile(tmp_path, "roverhub-wifi-2", text, runner=fake)
    finally:
        rn._write_all = real
    assert sorted(p.name for p in tmp_path.iterdir()) == ["roverhub-wifi-1.nmconnection"]
    # The old one is untouched when its replacement fails.
    rn._write_all = bad_write
    try:
        with pytest.raises(Boom):
            rn.write_profile(tmp_path, "roverhub-wifi-1", "other", runner=fake)
    finally:
        rn._write_all = real
    assert path.read_text(encoding="utf-8") == text


# --- add -------------------------------------------------------------------------

def test_ssid_is_passed_as_argument_not_option(env, robot_key):
    ctx, fake, _ = env
    code, out, _, _ = run_main(ctx, ["request"], add_req(robot_key, ssid=WEIRD_SSID))
    assert code == 0 and out["ok"] is True, out
    for argv in fake.nmcli_argvs():
        assert not any(WEIRD_SSID in a or "한글" in a or a == "-x" for a in argv), argv
    kf = parse_keyfile((ctx.paths.nm_dir / "roverhub-wifi-1.nmconnection").read_text(encoding="utf-8"))
    assert kf["wifi"]["ssid"].endswith(";")
    assert keyfile_ssid_bytes(kf["wifi"]["ssid"]) == WEIRD_SSID.encode()


def test_password_never_in_argv(env, robot_key):
    ctx, fake, _ = env
    code, out, _, _ = run_main(ctx, ["request"], add_req(robot_key))
    assert code == 0 and out["ok"], out
    assert fake.calls
    for argv in fake.calls:
        assert not any(PASSWORD in a or "Pl@in" in a for a in argv), argv
    for inp in fake.inputs:
        assert inp is None or PASSWORD not in str(inp)
    psk = parse_keyfile((ctx.paths.nm_dir / "roverhub-wifi-1.nmconnection").read_text(encoding="utf-8"))
    assert _unescape_keyfile(psk["wifi-security"]["psk"]) == PASSWORD


def test_add_writes_sidecar_without_secret(env, robot_key):
    ctx, _, clock = env
    code, out, _, _ = run_main(ctx, ["request"], add_req(robot_key, by="alice@pict"))
    assert code == 0 and out == {"ok": True, "message": "saved New Net", "saved": "New Net",
                                 "profile": "roverhub-wifi-1"}
    raw = (ctx.paths.etc / "wifi-saved.json").read_text(encoding="utf-8")
    assert PASSWORD not in raw and "psk" not in raw and "sealed" not in raw and "ct_b64" not in raw
    side = json.loads(raw)
    assert side == {"version": 1, "networks": {"roverhub-wifi-1": {
        "ssid": "New Net", "added_by": "alice@pict", "added_at": clock.now().isoformat()}}}


def test_add_replaces_own_profile_with_same_ssid(env, robot_key):
    ctx, fake, _ = env
    assert run_main(ctx, ["request"], add_req(robot_key))[0] == 0
    uuid1 = [c for c in fake.connections if c["name"] == "roverhub-wifi-1"][0]["uuid"]
    assert run_main(ctx, ["request"], add_req(robot_key, password="another-password"))[0] == 0
    ours = [c for c in fake.connections if c["name"].startswith("roverhub-wifi-")]
    assert [(c["name"], c["uuid"]) for c in ours] == [("roverhub-wifi-1", uuid1)]
    assert sorted(p.name for p in ctx.paths.nm_dir.iterdir()) == ["roverhub-wifi-1.nmconnection"]


def test_add_refuses_hand_made_same_ssid(env, robot_key):
    ctx, fake, _ = env
    code, out, _, _ = run_main(ctx, ["request"], add_req(robot_key, ssid="wifi_PICT"))
    assert code == 1 and out["code"] == "REJECTED_WIFI_SAVED_BY_HAND"
    assert list(ctx.paths.nm_dir.iterdir()) == []
    assert not any(a[1:3] == ["connection", "load"] for a in fake.nmcli_argvs())


def test_add_open_network_and_failed_load(env):
    ctx, fake, _ = env
    code, out, _, _ = run_main(ctx, ["request"], {"op": "add", "ssid": "Cafe", "security": "open"})
    assert code == 0 and out["ok"], out
    fake.load_fails = True
    code, out, _, _ = run_main(ctx, ["request"], {"op": "add", "ssid": "Cafe2", "security": "open"})
    assert code == 1 and out["code"] == "REJECTED_WIFI_UNAVAILABLE"
    # A profile NetworkManager would not load is not left on disk.
    assert sorted(p.name for p in ctx.paths.nm_dir.iterdir()) == ["roverhub-wifi-1.nmconnection"]


def test_nothing_secret_on_stdout_or_stderr(env, robot_key, caplog):
    ctx, fake, _ = env
    code, out, stdout, stderr = run_main(ctx, ["request"], add_req(robot_key))
    assert code == 0
    # A refused one too (another robot's seal), and one that breaks inside the helper.
    bad = add_req(robot_key)
    bad["robot_id"] = "rover-pi"
    _, _, so2, se2 = run_main(ctx, ["request"], bad)

    def boom(*a, **k):
        raise RuntimeError(f"nmcli died with {PASSWORD}")

    ctx.runner = boom
    code3, out3, so3, se3 = run_main(ctx, ["request"], add_req(robot_key, ssid="Third"))
    assert code3 == 1 and out3["code"] == "REJECTED_WIFI_UNAVAILABLE"
    blob = stdout + stderr + so2 + se2 + so3 + se3 + caplog.text
    assert PASSWORD not in blob and "Pl@in" not in blob
    assert "Traceback" not in blob


def test_robot_id_file_wins_and_must_agree(env, robot_key):
    """/etc/roverhub/robot-id (root-owned, the installer's) is the AAD's robot
    id when it exists; the request's only when it is absent; both and
    different is refused."""
    ctx, fake, _ = env
    id_file = ctx.paths.etc / "robot-id"
    # 1. No file: the request's id is used.
    assert run_main(ctx, ["request"], add_req(robot_key))[0] == 0
    # 2. File present, request without an id: the file's id is used.
    id_file.write_text(ROBOT_ID + "\n", encoding="utf-8")
    req = add_req(robot_key, ssid="Second")
    del req["robot_id"]
    code, out, _, _ = run_main(ctx, ["request"], req)
    assert code == 0 and out["ok"], out
    # ...and a seal for the request's id cannot override the file's.
    priv, _pem, kid = robot_key
    req = {**add_req(robot_key, ssid="Third"), "robot_id": "rover-pi"}
    req["sealed"] = seal(priv.public_key(), kid, "rover-pi", "Third", PASSWORD)
    code, out, _, _ = run_main(ctx, ["request"], req)
    # 3. Both present and different: refused, and nothing written.
    assert code == 1 and out["code"] == "REJECTED_INVALID_PARAMS"
    assert not (ctx.paths.nm_dir / "roverhub-wifi-3.nmconnection").exists()
    # Matching ids are fine.
    code, out, _, _ = run_main(ctx, ["request"], add_req(robot_key, ssid="Fourth"))
    assert code == 0, out
    # No file and no id in the request: refused.
    id_file.unlink()
    req = add_req(robot_key, ssid="Fifth")
    del req["robot_id"]
    code, out, _, _ = run_main(ctx, ["request"], req)
    assert code == 1 and out["code"] == "REJECTED_INVALID_PARAMS"


def test_shebang_isolates_python():
    assert SCRIPT.read_bytes().splitlines()[0] == b"#!/usr/bin/python3 -I"


# --- remove ------------------------------------------------------------------------

def test_remove_refuses_active(env):
    ctx, fake, _ = env
    code, out, _, _ = run_main(ctx, ["request"], {"op": "remove", "ssid": "wifi_PICT"})
    assert code == 1 and out["code"] == "REJECTED_WIFI_IN_USE"
    assert not any(a[1:3] == ["connection", "delete"] for a in fake.nmcli_argvs())


def test_remove_hand_made_and_own(env, robot_key):
    ctx, fake, _ = env
    assert run_main(ctx, ["request"], add_req(robot_key))[0] == 0
    code, out, _, _ = run_main(ctx, ["request"], {"op": "remove", "ssid": "New Net"})
    assert code == 0 and out["ok"] and out["forgotten"] == "New Net"
    assert json.loads((ctx.paths.etc / "wifi-saved.json").read_text(encoding="utf-8"))["networks"] == {}
    code, out, _, _ = run_main(ctx, ["request"], {"op": "remove", "ssid": "rover_WIFI"})
    assert code == 0, out
    assert ["nmcli", "connection", "delete", "uuid", OWN_AP["uuid"]] in fake.calls
    code, out, _, _ = run_main(ctx, ["request"], {"op": "remove", "ssid": "never saved"})
    assert code == 1 and out["code"] == "REJECTED_WIFI_NOT_SAVED"


# --- scan ------------------------------------------------------------------------

def test_scan(env):
    ctx, fake, _ = env
    code, out, _, _ = run_main(ctx, ["request"], {"op": "scan"})
    assert code == 0 and out["ok"]
    assert out["networks"] == [
        {"ssid": "wifi_PICT", "signal_pct": 72, "security": "wpa-psk", "in_use": True},
        {"ssid": "New Net", "signal_pct": 55, "security": "sae", "in_use": False},
        {"ssid": "Mixed", "signal_pct": 50, "security": "wpa-psk", "in_use": False},
        {"ssid": "Corp", "signal_pct": 45, "security": "other", "in_use": False},
        {"ssid": "Cafe:Guest", "signal_pct": 40, "security": "open", "in_use": False},
    ]


# --- switch ----------------------------------------------------------------------

def _last(ctx):
    return json.loads((ctx.paths.etc / "wifi-last-change").read_text(encoding="utf-8"))


def test_switch_schedules_transient_unit(env, robot_key):
    ctx, fake, clock = env
    assert run_main(ctx, ["request"], add_req(robot_key))[0] == 0
    new_uuid = [c for c in fake.connections if c["name"] == "roverhub-wifi-1"][0]["uuid"]
    code, out, _, _ = run_main(ctx, ["request"], {"op": "switch", "ssid": "New Net", "initiated_by": "bob"})
    assert code == 0 and out["ok"] and out["switching"] is True, out
    runs = [c for c in fake.calls if c[0] == "systemd-run"]
    assert len(runs) == 1
    argv = runs[0]
    i = argv.index("--unit")
    assert argv[i + 1] == "roverhub-wifi-switch"
    assert "--on-active=5" in argv
    assert "--property=RuntimeMaxSec=200" in argv
    assert argv[-3:] == ["switch-run", new_uuid, PICT["uuid"]]
    assert not any("New Net" in a for a in argv)
    rec = _last(ctx)
    assert rec == {"from_ssid": "wifi_PICT", "to_ssid": "New Net", "at": clock.now().isoformat(),
                   "outcome": "requested", "reason": None, "by": "bob"}


def test_switch_refuses_same_and_pending(env, robot_key):
    ctx, fake, clock = env
    code, out, _, _ = run_main(ctx, ["request"], {"op": "switch", "ssid": "wifi_PICT"})
    assert code == 1 and out["code"] == "REJECTED_INVALID_PARAMS"
    code, out, _, _ = run_main(ctx, ["request"], {"op": "switch", "ssid": "never saved"})
    assert code == 1 and out["code"] == "REJECTED_WIFI_NOT_SAVED"
    rn.write_last_change(ctx.paths, {"from_ssid": "wifi_PICT", "to_ssid": "rover_WIFI",
                                     "at": (clock.now() - timedelta(seconds=30)).isoformat(),
                                     "outcome": "switching", "reason": None, "by": None})
    code, out, _, _ = run_main(ctx, ["request"], {"op": "switch", "ssid": "rover_WIFI"})
    assert code == 1 and out["code"] == "REJECTED_WIFI_CHANGE_PENDING"
    # A fresh `requested` is pending too; an old `switching` (a crashed run) is not.
    rn.write_last_change(ctx.paths, {**_last(ctx), "outcome": "requested"})
    assert run_main(ctx, ["request"], {"op": "switch", "ssid": "rover_WIFI"})[1]["code"] == \
        "REJECTED_WIFI_CHANGE_PENDING"
    clock.sleep(200)
    fake.unit_active = True
    assert run_main(ctx, ["request"], {"op": "switch", "ssid": "rover_WIFI"})[1]["code"] == \
        "REJECTED_WIFI_CHANGE_PENDING"
    assert not any(c[0] == "systemd-run" for c in fake.calls)  # every refusal scheduled nothing
    fake.unit_active = False
    assert run_main(ctx, ["request"], {"op": "switch", "ssid": "rover_WIFI"})[0] == 0
    assert sum(c[0] == "systemd-run" for c in fake.calls) == 1


def _requested(ctx, fake, robot_key):
    assert run_main(ctx, ["request"], add_req(robot_key))[0] == 0
    new_uuid = [c for c in fake.connections if c["name"] == "roverhub-wifi-1"][0]["uuid"]
    assert run_main(ctx, ["request"], {"op": "switch", "ssid": "New Net", "initiated_by": "bob"})[0] == 0
    return new_uuid


def test_switch_success_through_tunnel_without_reconnect(env, robot_key):
    """Through the tunnel the bridge's socket is on wg0 and WireGuard roams: the
    bridge stays `broker=connected` the whole time and never reconnects. The
    switch succeeds once the console is reachable through the new WiFi."""
    ctx, fake, clock = env
    new_uuid = _requested(ctx, fake, robot_key)
    seen = []

    def reaches(iface):
        seen.append(iface)
        return len(seen) >= 3   # DHCP takes a moment

    ctx.reaches = reaches
    code, _, _, _ = run_main(ctx, ["switch-run", new_uuid, PICT["uuid"]], raw=b"")
    assert code == 0
    assert set(seen) == {"wlP1p1s0"}
    rec = _last(ctx)
    assert rec["outcome"] == "switched" and rec["to_ssid"] == "New Net" and rec["by"] == "bob"
    assert ["nmcli", "-w", "30", "connection", "up", "uuid", new_uuid] in fake.calls
    assert ["nmcli", "-w", "30", "connection", "up", "uuid", PICT["uuid"]] not in fake.calls


@pytest.mark.parametrize("nm_err, reaches, status, reason", [
    ("Error: Connection activation failed: Secrets were required, but not provided (no-secrets)", True,
     "broker=connected", "wrong password"),
    ("Error: Connection activation failed: 802.1X supplicant took too long", True, "broker=connected",
     "wrong password"),
    ("Error: Connection activation failed: IP configuration could not be reserved (no available address, "
     "timeout, etc.)", True, "broker=connected", "no DHCP"),
    (None, False, "broker=connected", "no internet"),
    (None, True, "broker=disconnected", "the bridge did not reconnect"),
])
def test_switch_reverts_with_reason(env, robot_key, nm_err, reaches, status, reason):
    ctx, fake, clock = env
    new_uuid = _requested(ctx, fake, robot_key)
    if nm_err:
        fake.up_results[new_uuid] = (4, nm_err)
    fake.status_text = f"Running; {status}; busy=no"
    ctx.reaches = lambda iface: reaches
    start_mono = clock.monotonic()
    code, _, _, _ = run_main(ctx, ["switch-run", new_uuid, PICT["uuid"]], raw=b"")
    assert code == 1
    rec = _last(ctx)
    assert rec["outcome"] == "reverted" and rec["reason"] == reason
    assert ["nmcli", "-w", "30", "connection", "up", "uuid", PICT["uuid"]] in fake.calls
    assert clock.monotonic() - start_mono <= 70


def test_switch_from_no_wifi_takes_the_dead_wifi_down(env, robot_key):
    """On LTE (no WiFi before), a WiFi that joins but reaches nothing is taken
    down again rather than left up."""
    ctx, fake, _ = env
    new_uuid = _requested(ctx, fake, robot_key)
    ctx.reaches = lambda iface: False
    code, _, _, _ = run_main(ctx, ["switch-run", new_uuid, "-"], raw=b"")
    assert code == 1
    assert ["nmcli", "connection", "down", "uuid", new_uuid] in fake.calls
    assert _last(ctx)["outcome"] == "reverted" and _last(ctx)["reason"] == "no internet"


def test_switch_run_without_reach_module_reverts_safely(env, robot_key, monkeypatch):
    ctx, fake, _ = env
    new_uuid = _requested(ctx, fake, robot_key)
    monkeypatch.setattr(rn, "load_reach", lambda: None)
    ctx.reaches = rn.default_reaches
    code, _, _, _ = run_main(ctx, ["switch-run", new_uuid, PICT["uuid"]], raw=b"")
    assert code == 1
    assert _last(ctx)["outcome"] == "reverted" and _last(ctx)["reason"] == "no internet"


def test_test_hooks_ignored_as_root(monkeypatch, tmp_path):
    monkeypatch.setenv("ROVERHUB_NMCLI", "/tmp/fake-nmcli")
    monkeypatch.setenv("ROVERHUB_ETC", str(tmp_path))
    monkeypatch.setenv("ROVERHUB_SYSTEMD_RUN", "/tmp/fake-run")
    monkeypatch.setattr(rn, "_is_root", lambda: True)
    ctx = rn.Ctx.from_environment()
    assert ctx.nmcli == "nmcli" and ctx.systemd_run == "systemd-run"
    assert ctx.paths.etc == Path("/etc/roverhub")
    assert ctx.paths.nm_dir == Path("/etc/NetworkManager/system-connections")
    monkeypatch.setattr(rn, "_is_root", lambda: False)
    ctx = rn.Ctx.from_environment()
    assert ctx.nmcli == "/tmp/fake-nmcli" and ctx.systemd_run == "/tmp/fake-run"
    assert ctx.paths.etc == tmp_path and ctx.paths.nm_dir == tmp_path / "system-connections"


# --- fix round 1 (security review) -------------------------------------------------

@pytest.mark.parametrize("step_s", [3600, -3600])
def test_switch_deadline_ignores_wall_clock_steps(env, robot_key, step_s):
    """NTP steps the wall clock when the device joins the new network. The
    60 s wait is measured on the monotonic clock: a forward step must not
    revert a network that reaches the console a few seconds later, and a
    backward step must not stretch the wait."""
    ctx, fake, clock = env
    new_uuid = _requested(ctx, fake, robot_key)
    calls = []

    def reaches(iface):
        calls.append(1)
        if len(calls) == 1:
            clock.t += timedelta(seconds=step_s)   # NTP's step, wall clock only
        return step_s > 0 and len(calls) >= 3

    ctx.reaches = reaches
    start = clock.monotonic()
    code, _, _, _ = run_main(ctx, ["switch-run", new_uuid, PICT["uuid"]], raw=b"")
    if step_s > 0:
        assert code == 0 and _last(ctx)["outcome"] == "switched"
    else:
        assert code == 1 and _last(ctx)["reason"] == "no internet"
        assert 60 <= clock.monotonic() - start <= 62


def test_add_refuses_a_roverhub_named_profile_we_did_not_write(env, robot_key):
    ctx, fake, _ = env
    fake.connections.append({"name": "roverhub-wifi-5", "uuid": "55555555-5555-5555-5555-555555555555",
                             "type": "802-11-wireless", "active": False, "ssid": "New Net",
                             "filename": str(ctx.paths.nm_dir / "roverhub-wifi-5.nmconnection")})
    code, out, _, _ = run_main(ctx, ["request"], add_req(robot_key))
    assert code == 1 and out["code"] == "REJECTED_WIFI_SAVED_BY_HAND"   # not in the sidecar
    # In the sidecar, but NetworkManager's file is elsewhere: still not ours.
    rn._write_json(ctx.paths.saved, {"version": 1, "networks": {"roverhub-wifi-5": {"ssid": "New Net"}}})
    fake.connections[-1]["filename"] = "/etc/NetworkManager/system-connections/elsewhere.nmconnection"
    code, out, _, _ = run_main(ctx, ["request"], add_req(robot_key))
    assert code == 1 and out["code"] == "REJECTED_WIFI_SAVED_BY_HAND"
    assert list(ctx.paths.nm_dir.iterdir()) == []


def test_revert_says_when_the_old_network_did_not_come_back(env, robot_key):
    ctx, fake, _ = env
    new_uuid = _requested(ctx, fake, robot_key)
    fake.up_results[PICT["uuid"]] = (4, "Error: Connection activation failed")
    ctx.reaches = lambda iface: False
    assert run_main(ctx, ["switch-run", new_uuid, PICT["uuid"]], raw=b"")[0] == 1
    assert _last(ctx)["reason"] == "no internet; the previous network did not come back"


def test_deeply_nested_json_is_invalid_params(env):
    ctx, fake, _ = env
    code, out, so, se = run_main(ctx, ["request"], raw=b"[" * 4000)
    assert code == 1 and out["code"] == "REJECTED_INVALID_PARAMS"
    assert "Traceback" not in so + se and fake.calls == []


def test_unknown_field_names_are_not_echoed(env):
    ctx, _, _ = env
    code, out, _, _ = run_main(ctx, ["request"], {"op": "scan", "hunter2-secret": 1})
    assert code == 1 and out["code"] == "REJECTED_INVALID_PARAMS"
    assert "hunter2" not in json.dumps(out)


def test_ids_are_fully_matched(env, robot_key):
    ctx, _, _ = env
    u = PICT["uuid"]
    assert run_main(ctx, ["switch-run", u + "\n", "-"], raw=b"")[0] == 2
    assert run_main(ctx, ["switch-run", u, u + "\n"], raw=b"")[0] == 2
    for bad in ({"robot_id": ROBOT_ID + "\n"}, {"sealed": {**add_req(robot_key)["sealed"], "kid": "0" * 16 + "\n"}}):
        with pytest.raises(rn.Refused) as e:
            rn.validate_request({**add_req(robot_key), **bad}, "request")
        assert e.value.code == "REJECTED_INVALID_PARAMS"
    with pytest.raises(rn.Refused):
        rn.keyfile_text("roverhub-wifi-1\n", "x", "open", None, False)
    assert not rn.OWN_PROFILE.fullmatch("roverhub-wifi-1\n")


def test_add_refused_for_the_target_of_a_pending_switch(env, robot_key):
    ctx, fake, _ = env
    _requested(ctx, fake, robot_key)            # a switch to "New Net" is requested
    code, out, _, _ = run_main(ctx, ["request"], add_req(robot_key, password="changed-password"))
    assert code == 1 and out["code"] == "REJECTED_WIFI_CHANGE_PENDING"
    # Another network may still be saved meanwhile.
    assert run_main(ctx, ["request"], add_req(robot_key, ssid="Other"))[0] == 0


def test_load_reach_as_root_uses_only_the_installed_copy(monkeypatch, tmp_path):
    repo_copy = Path(rn.__file__).resolve().parent.parent / "net_failover" / "reach.py"
    tried = []
    real_stat = Path.stat

    def stat(self, *a, **k):
        tried.append(self)
        return real_stat(self, *a, **k)

    monkeypatch.setattr(Path, "stat", stat)
    monkeypatch.setattr(rn, "REACH_INSTALLED", tmp_path / "absent.py")
    monkeypatch.setattr(rn, "_is_root", lambda: True)
    assert rn.load_reach() is None
    assert tried == [tmp_path / "absent.py"]
    tried.clear()
    monkeypatch.setattr(rn, "_is_root", lambda: False)
    rn.load_reach()
    assert tried == [tmp_path / "absent.py", repo_copy]


# --- final review fixes --------------------------------------------------------------

def _wifi_changes(fake):
    """nmcli calls that change something (up, down, delete, load)."""
    return [a for a in fake.nmcli_argvs() if any(w in a for w in ("up", "down", "delete", "load"))]


@pytest.mark.parametrize("busy", ["run:run-7", "control:operator-1"])
def test_switch_run_refused_when_the_robot_became_busy(env, robot_key, busy):
    """The bridge checked idle ~5 s before; the unit checks the bridge's own
    busy= again before NetworkManager is touched."""
    ctx, fake, _ = env
    new_uuid = _requested(ctx, fake, robot_key)
    before = len(fake.calls)
    fake.status_text = f"Running; broker=connected:10.66.0.1; busy={busy}"
    code, out, _, _ = run_main(ctx, ["switch-run", new_uuid, PICT["uuid"]], raw=b"")
    assert code == 1 and out["code"] == "REJECTED_ROBOT_BUSY"
    rec = _last(ctx)
    assert rec["outcome"] == "refused" and rec["reason"] == "the robot became busy"
    assert rec["to_ssid"] == "New Net" and rec["from_ssid"] == "wifi_PICT" and rec["by"] == "bob"
    # Nothing asked of NetworkManager at all: only the status read.
    assert [c for c in fake.calls[before:] if c[0] == "nmcli"] == []
    assert PICT["active"] and [c for c in fake.connections if c["uuid"] == PICT["uuid"]][0]["active"]


@pytest.mark.parametrize("status", ["Running; broker=connected:10.66.0.1; busy=no",
                                    "Running; broker=connected:10.66.0.1"])   # no busy=: older bridge
def test_switch_run_goes_ahead_when_idle_or_not_said(env, robot_key, status):
    ctx, fake, _ = env
    new_uuid = _requested(ctx, fake, robot_key)
    fake.status_text = status
    code, _, _, _ = run_main(ctx, ["switch-run", new_uuid, PICT["uuid"]], raw=b"")
    assert code == 0 and _last(ctx)["outcome"] == "switched"
    assert ["nmcli", "-w", "30", "connection", "up", "uuid", new_uuid] in fake.calls


def test_bridge_busy_parses_the_field_exactly(env):
    ctx, fake, _ = env
    for text, want in [("Running; broker=connected; busy=no", "no"),
                       ("Running; broker=connected; busy=run:r-1", "run:r-1"),
                       ("Running; broker=connected; busy=control:op; extra=1", "control:op"),
                       ("Running; notbusy=yes; broker=connected", None),
                       ("", None)]:
        fake.status_text = text
        assert rn.bridge_busy(ctx) == want, text


AP_SAME = {"name": "roverhub-setup", "uuid": "44444444-4444-4444-4444-444444444444", "type": "802-11-wireless",
           "active": False, "ssid": "New Net", "mode": "ap"}


def test_access_point_profiles_are_never_selected(env, robot_key):
    """A setup hotspot (AP mode) sharing an SSID with a client profile: remove
    and switch act on the client profile only, and the AP alone is not saved."""
    ctx, fake, _ = env
    fake.connections.append(dict(AP_SAME))
    assert [p.uuid for p in rn.list_wifi(ctx)] == [PICT["uuid"], OWN_AP["uuid"]]
    # With only the AP carrying the name, it is not a saved network.
    code, out, _, _ = run_main(ctx, ["request"], {"op": "switch", "ssid": "New Net"})
    assert code == 1 and out["code"] == "REJECTED_WIFI_NOT_SAVED"
    code, out, _, _ = run_main(ctx, ["request"], {"op": "remove", "ssid": "New Net"})
    assert code == 1 and out["code"] == "REJECTED_WIFI_NOT_SAVED"
    # Add a client profile with the same SSID (the AP is not "saved by hand").
    assert run_main(ctx, ["request"], add_req(robot_key))[0] == 0
    client = [c for c in fake.connections if c["name"] == "roverhub-wifi-1"][0]["uuid"]
    code, _, _, _ = run_main(ctx, ["request"], {"op": "switch", "ssid": "New Net"})
    assert code == 0
    run = [c for c in fake.calls if c[0] == "systemd-run"][-1]
    assert run[-2] == client
    code, _, _, _ = run_main(ctx, ["switch-run", client, PICT["uuid"]], raw=b"")
    assert code == 0
    rn.write_last_change(ctx.paths, {**_last(ctx), "outcome": "switched"})
    assert run_main(ctx, ["switch-run", PICT["uuid"], client], raw=b"")[0] == 0
    code, out, _, _ = run_main(ctx, ["request"], {"op": "remove", "ssid": "New Net"})
    assert code == 0, out
    # The AP's UUID is only ever read, never brought up, down or deleted.
    assert not any(AP_SAME["uuid"] in c for c in _wifi_changes(fake))
    assert any(AP_SAME["uuid"] in c for c in fake.nmcli_argvs())   # it was seen, and skipped
    assert any(c["uuid"] == AP_SAME["uuid"] for c in fake.connections)   # still there


def test_slow_polls_still_leave_room_to_revert(env, robot_key):
    """Each poll costs ~10 s (reach 2 s, systemctl up to 10 s): the worker stops
    waiting in time to bring the old network back and record it, inside the
    unit's RuntimeMaxSec."""
    ctx, fake, clock = env
    new_uuid = _requested(ctx, fake, robot_key)
    start = clock.monotonic()
    revert_at = []
    inner = ctx.runner

    def slow_runner(argv, input=None, timeout=None):
        argv = [str(a) for a in argv]
        if argv[0] == "nmcli" and argv[1:4] == ["-w", "30", "connection"]:
            clock.sleep(35)                         # a slow `connection up`, both ways
            if argv[-1] == PICT["uuid"]:
                revert_at.append(clock.monotonic())
        if argv[0] == "systemctl" and argv[1:2] == ["show"]:
            clock.sleep(8)
        return inner(argv, input=input, timeout=timeout)

    def slow_reach(iface):
        clock.sleep(2)
        return True

    ctx.runner = slow_runner
    ctx.reaches = slow_reach
    fake.status_text = "Running; broker=disconnected; busy=no"
    code, _, _, _ = run_main(ctx, ["switch-run", new_uuid, PICT["uuid"]], raw=b"")
    assert code == 1
    assert _last(ctx)["outcome"] == "reverted" and _last(ctx)["reason"] == "the bridge did not reconnect"
    assert revert_at, "the old network was not brought back"
    assert clock.monotonic() - start <= rn.SWITCH_RUNTIME_MAX_S
    # The wait itself never overran its 60 s by a whole poll.
    assert revert_at[0] - start <= 8 + 35 + rn.SWITCH_REACH_WAIT_S + 35


def test_the_worker_deadline_bounds_the_wait(env, robot_key, monkeypatch):
    """With a short unit ceiling, the wait ends early enough to revert."""
    ctx, fake, clock = env
    new_uuid = _requested(ctx, fake, robot_key)
    monkeypatch.setattr(rn, "SWITCH_RUNTIME_MAX_S", 90)
    ctx.reaches = lambda iface: False
    start = clock.monotonic()
    code, _, _, _ = run_main(ctx, ["switch-run", new_uuid, PICT["uuid"]], raw=b"")
    assert code == 1 and _last(ctx)["reason"] == "no internet"
    # 90 - reserve (60) = 30 s of waiting, not 60.
    assert clock.monotonic() - start <= 90 - rn.SWITCH_REVERT_RESERVE_S
