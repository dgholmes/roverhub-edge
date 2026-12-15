"""scripts/install_robot_network.sh (spec 2026-12-14 section 8.3-8.4): the
root helper, its sudoers rule, the robot's WiFi key, reach.py and the
watchdog's WIFI_CHECK=reach.

Nothing here runs the installer for real: only --dry-run, and single printed
steps run against a temp directory with stubbed root commands."""
import base64
import hashlib
import importlib.machinery
import importlib.util
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

EDGE = Path(__file__).resolve().parents[2]
SCRIPT = EDGE / "scripts" / "install_robot_network.sh"
BASH = shutil.which("bash")
OPENSSL = shutil.which("openssl")
SUDOERS_LINES = (
    "Defaults!/usr/local/sbin/roverhub-net env_reset\n"
    "rover ALL=(root) NOPASSWD: /usr/local/sbin/roverhub-net request\n"
)
needs_bash = pytest.mark.skipif(BASH is None, reason="no bash")


def _run(*args, failover_active=True, bridge_dir=None, env_extra=None):
    # SUDOERS_USER stands in for robot_bridge/.env's owner, which on a dev
    # machine is the developer.
    env = dict(os.environ, SYSTEMCTL="true" if failover_active else "false", SUDOERS_USER="rover")
    if bridge_dir is not None:
        env["BRIDGE_DIR"] = Path(bridge_dir).as_posix()
    env.update(env_extra or {})
    return subprocess.run([BASH, SCRIPT.as_posix(), *args], capture_output=True, encoding="utf-8",
                          timeout=60, env=env)


def _bridge(tmp_path, env_text):
    d = tmp_path / "robot_bridge"
    d.mkdir(exist_ok=True)
    (d / ".env").write_bytes(env_text.encode("utf-8"))
    return d


def _step(out: str, start: str, end: str) -> str:
    return out[out.index(start):out.index(end)]


# --- the two the brief names ---------------------------------------------------------

@needs_bash
def test_installer_dry_run_refuses_without_failover():
    r = _run("--dry-run", failover_active=False)
    assert r.returncode != 0
    assert "install the LTE failover first — guide 21 §6" in r.stdout + r.stderr
    assert "DRY_RUN" not in r.stdout and "visudo" not in r.stdout


@needs_bash
def test_installer_dry_run_prints_sudoers_line():
    r = _run("--dry-run")
    assert r.returncode == 0, r.stderr
    assert SUDOERS_LINES in r.stdout
    out = r.stdout
    assert 'visudo -cf "$sudoers_tmp"' in out
    assert "install -m 0440 -o root -g root \"$sudoers_tmp\" /etc/sudoers.d/roverhub-net" in out
    # The steps are an unquoted heredoc: a stray $() would run here and print to stderr.
    assert r.stderr == "", r.stderr


# --- what it installs -----------------------------------------------------------------

@needs_bash
def test_dry_run_installs_root_owned_copies_never_symlinks():
    out = _run("--dry-run").stdout
    assert "rm -f /usr/local/sbin/roverhub-net\n" in out
    assert re.search(r'install -o root -g root -m 0755 "[^"]*/scripts/roverhub-net" /usr/local/sbin/roverhub-net\n',
                     out)
    assert re.search(r'install -o root -g root -m 0644 "\$reach_tmp" /usr/local/lib/roverhub/reach.py\n', out)
    # The watchdog is a single installed file, not refreshed by update_edge.sh:
    # an old copy would ignore WIFI_CHECK silently.
    assert re.search(r'install -o root -g root -m 0755 "[^"]*/net_failover/net_failover.py" '
                     r'/usr/local/sbin/roverhub-net-failover\n', out)
    assert "ln -s" not in out


@needs_bash
def test_dry_run_points_the_installed_reach_at_this_checkout(tmp_path):
    bridge = _bridge(tmp_path, "ROBOT_ID=atlas\n")
    out = _run("--dry-run", bridge_dir=bridge).stdout
    assert f"s|^BRIDGE_DIR = \"\"$|BRIDGE_DIR = \"{bridge.as_posix()}\"|" in out
    # The marker the sed relies on is really in reach.py.
    assert 'BRIDGE_DIR = ""\n' in (EDGE / "net_failover" / "reach.py").read_text(encoding="utf-8")


@needs_bash
def test_dry_run_fixes_and_reports_the_directories():
    step = _step(_run("--dry-run").stdout, "# 1. Directories", "# 2. reach.py")
    assert "for d in /etc/roverhub /usr/local/lib/roverhub; do" in step
    assert "chown -h root:root" in step and "chmod 0755" in step
    assert "fixed" in step       # prints what changed


@needs_bash
def test_directory_step_reports_a_change(tmp_path):
    step = _step(_run("--dry-run").stdout, "# 1. Directories", "# 2. reach.py")
    root = tmp_path / "root"
    step = step.replace("/etc/roverhub", f"{root.as_posix()}/etc/roverhub") \
               .replace("/usr/local/lib/roverhub", f"{root.as_posix()}/usr/local/lib/roverhub")
    # Stub chown/stat (no root here): stat reports rover-owned 0775 before, root 0755 after.
    # stat runs in $(...), a subshell: count its calls in a file, not a variable.
    stubs = ('chown() { :; }\nchmod() { :; }\nfind() { :; }\n'
             'stat() { local d="${@: -1}"; if [ -e "$d/.seen" ]; then echo "root:root 755"; '
             'else : > "$d/.seen"; echo "rover:rover 775"; fi; }\n')
    r = subprocess.run([BASH, "-c", "set -euo pipefail\n" + stubs + step], cwd=tmp_path,
                       capture_output=True, encoding="utf-8", timeout=30)
    assert r.returncode == 0, r.stderr
    assert "rover:rover 775 -> root:root 755" in r.stdout
    assert (root / "etc" / "roverhub").is_dir() and (root / "usr" / "local" / "lib" / "roverhub").is_dir()


# --- the robot id -----------------------------------------------------------------------

@needs_bash
@pytest.mark.parametrize("env_text,expected", [
    ("ROBOT_ID=atlas\n", "atlas"),
    ("ROBOT_ID=first\nROBOT_ID=rover-jetson\n", "rover-jetson"),       # dotenv: the last wins
    ("export ROBOT_ID='rover.pi_2' \r\n", "rover.pi_2"),
    ('ROBOT_ID="atlas-01"  # the Jetson\n', "atlas-01"),
    ("ROBOT_ID=atlas # note\n", "atlas"),
    ("# ROBOT_ID=commented\nBRIDGE_ID=b\n", "robot-dev-01"),             # the bridge's default
    ("ROBOT_ID_OLD=x\nROBOT_ID = spaced\n", "spaced"),
])
def test_robot_id_is_what_the_bridge_sends(tmp_path, env_text, expected):
    r = _run("--dry-run", bridge_dir=_bridge(tmp_path, env_text))
    assert r.returncode == 0, r.stderr
    step = _step(r.stdout, "# 5. This robot's id", "# 6. The WiFi key")
    assert f"printf '%s\\n' '{expected}' | install -o root -g root -m 0644 /dev/stdin /etc/roverhub/robot-id\n" \
        in step
    assert f"robot id: {expected}" in r.stdout


@needs_bash
@pytest.mark.parametrize("env_text", ["ROBOT_ID=\n", "ROBOT_ID=a|b\n", "ROBOT_ID='$(reboot)'\n",
                                      "ROBOT_ID=-lead\n", "ROBOT_ID=" + "a" * 65 + "\n"])
def test_robot_id_that_the_helper_would_refuse_is_refused(tmp_path, env_text):
    r = _run("--dry-run", bridge_dir=_bridge(tmp_path, env_text))
    assert r.returncode != 0
    assert "ROBOT_ID" in r.stdout + r.stderr
    assert "DRY_RUN" not in r.stdout


@needs_bash
def test_robot_id_regex_matches_the_helpers():
    src = SCRIPT.read_text(encoding="utf-8")
    helper = (EDGE / "scripts" / "roverhub-net").read_text(encoding="utf-8")
    assert "^[A-Za-z0-9][A-Za-z0-9._-]{0,63}$" in src
    assert 'ROBOT_ID_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]{0,63}$")' in helper


# --- the key ----------------------------------------------------------------------------

@needs_bash
def test_dry_run_key_step(tmp_path):
    out = _run("--dry-run").stdout
    step = _step(out, "# 6. The WiFi key", "# 7. The sudoers rule")
    assert "openssl ecparam -name prime256v1 -genkey -noout" in step
    assert "openssl pkey -in /etc/roverhub/wifi-key.pem -pubout -outform DER | base64 -w0" in step
    assert 'chmod 0600 "$key_tmp"' in step and 'chown -h root:root "$key_tmp"' in step
    # Never chown/chmod the key in place: that would follow a planted link.
    assert "chmod 0600 /etc/roverhub/wifi-key.pem" not in step
    assert not re.search(r"^\s*chown (?!-h)", out, re.M), "every chown is -h"
    assert "/etc/roverhub/wifi-key.pub" in step and "-m 0644" in step
    assert 'new_key=""' in step
    assert 'new_key="1"' in _run("--dry-run", "--new-key").stdout


# No root here: chown is a no-op, install copies, and stat reports the owner
# and mode a device would -- root 0600, unless a "<file>.owner" sidecar says
# otherwise ("uid mode", e.g. "1000 600").
KEY_STUBS = (
    "chown() { :; }\n"
    'install() { local src="${@: -2:1}" dst="${@: -1}"; cat "$src" > "$dst"; }\n'
    'stat() { local f="${@: -1}"; if [ -f "$f.owner" ]; then cat "$f.owner"; else echo "0 600"; fi; }\n'
)


def _load_helper():
    loader = importlib.machinery.SourceFileLoader("roverhub_net_installer_test", str(EDGE / "scripts" / "roverhub-net"))
    spec = importlib.util.spec_from_loader(loader.name, loader)
    module = importlib.util.module_from_spec(spec)
    sys.modules[loader.name] = module
    loader.exec_module(module)
    return module


def _seal(pub, kid, robot_id, ssid, password):
    from cryptography.hazmat.primitives import hashes, serialization
    from cryptography.hazmat.primitives.asymmetric import ec
    from cryptography.hazmat.primitives.ciphers.aead import AESGCM
    from cryptography.hazmat.primitives.kdf.hkdf import HKDF
    eph = ec.generate_private_key(ec.SECP256R1())
    epk = eph.public_key().public_bytes(serialization.Encoding.DER, serialization.PublicFormat.SubjectPublicKeyInfo)
    info = f"roverhub-wifi-v1|{robot_id}|{ssid}".encode()
    key = HKDF(algorithm=hashes.SHA256(), length=32, salt=epk, info=info).derive(eph.exchange(ec.ECDH(), pub))
    iv = os.urandom(12)
    ct = AESGCM(key).encrypt(iv, password.encode(), info)
    b64 = lambda b: base64.b64encode(b).decode()  # noqa: E731
    return {"v": 1, "kid": kid, "epk_b64": b64(epk), "iv_b64": b64(iv), "ct_b64": b64(ct)}


@needs_bash
@pytest.mark.skipif(OPENSSL is None, reason="no openssl")
def test_key_step_makes_a_key_the_helper_and_the_bridge_agree_on(tmp_path):
    """Run the printed key step for real (temp dir, root commands stubbed),
    then: the bridge's kid reader and the helper's opener agree on it."""
    pytest.importorskip("cryptography")
    from cryptography.hazmat.primitives import serialization

    step = _step(_run("--dry-run").stdout, "# 6. The WiFi key", "# 7. The sudoers rule")
    etc = tmp_path / "etc"
    etc.mkdir()
    step = step.replace("/etc/roverhub", etc.as_posix())
    stubs = KEY_STUBS
    r = subprocess.run([BASH, "-c", "set -euo pipefail\n" + stubs + step], cwd=tmp_path,
                       capture_output=True, encoding="utf-8", timeout=60)
    assert r.returncode == 0, r.stderr
    pem = (etc / "wifi-key.pem").read_bytes()
    assert b"EC PARAMETERS" not in pem          # -noout: the key alone
    pub_text = (etc / "wifi-key.pub").read_text(encoding="ascii")
    assert "\n" not in pub_text.strip()

    sys.path.insert(0, str(EDGE / "robot_bridge"))
    try:
        from robot_network import NetPaths, RobotNetwork
    finally:
        sys.path.pop(0)
    key = RobotNetwork(paths=NetPaths(key_pub=etc / "wifi-key.pub")).wifi_key()
    priv = serialization.load_pem_private_key(pem, password=None)
    spki = priv.public_key().public_bytes(serialization.Encoding.DER, serialization.PublicFormat.SubjectPublicKeyInfo)
    assert key == {"kid": hashlib.sha256(spki).hexdigest()[:16], "spki_b64": base64.b64encode(spki).decode()}

    helper = _load_helper()
    sealed = _seal(priv.public_key(), key["kid"], "atlas", "Office", "pw 1;#")
    assert helper.open_sealed(sealed, pem, "atlas", "Office") == "pw 1;#"

    # Re-running keeps the key; --new-key replaces it.
    r = subprocess.run([BASH, "-c", "set -euo pipefail\n" + stubs + step], cwd=tmp_path,
                       capture_output=True, encoding="utf-8", timeout=60)
    assert r.returncode == 0 and (etc / "wifi-key.pem").read_bytes() == pem
    step_new = _step(_run("--dry-run", "--new-key").stdout, "# 6. The WiFi key", "# 7. The sudoers rule")
    step_new = step_new.replace("/etc/roverhub", etc.as_posix())
    r = subprocess.run([BASH, "-c", "set -euo pipefail\n" + stubs + step_new], cwd=tmp_path,
                       capture_output=True, encoding="utf-8", timeout=60)
    assert r.returncode == 0, r.stderr
    assert (etc / "wifi-key.pem").read_bytes() != pem
    assert (etc / "wifi-key.pub").read_text(encoding="ascii") != pub_text


# --- the watchdog's WIFI_CHECK ------------------------------------------------------------

def _conf_step(tmp_path, conf):
    step = _step(_run("--dry-run", env_extra={"FAILOVER_CONF": conf.as_posix()}).stdout,
                 "# 8. The failover watchdog", "# end of steps")
    stubs = 'systemctl() { echo "systemctl $*" >> systemctl.log; }\n'
    return subprocess.run([BASH, "-c", "set -euo pipefail\n" + stubs + step], cwd=tmp_path,
                          capture_output=True, encoding="utf-8", timeout=30)


@needs_bash
def test_conf_step_sets_reach_keeps_a_backup_and_is_idempotent(tmp_path):
    conf = tmp_path / "roverhub-net-failover.conf"
    original = "#WIFI_CHECK=ping\nWIFI_PROBE_TARGETS=\"gateway\"\nWIFI_CHECK=ping\n"
    conf.write_text(original, encoding="utf-8", newline="\n")
    r = _conf_step(tmp_path, conf)
    assert r.returncode == 0, r.stderr
    text = conf.read_text(encoding="utf-8")
    assert [ln for ln in text.splitlines() if ln.startswith("WIFI_CHECK=")] == ["WIFI_CHECK=reach"]
    assert "#WIFI_CHECK=ping" in text and 'WIFI_PROBE_TARGETS="gateway"' in text
    backups = list(tmp_path.glob("roverhub-net-failover.conf.bak-*"))
    assert len(backups) == 1 and backups[0].read_text(encoding="utf-8") == original
    assert "systemctl restart roverhub-net-failover" in (tmp_path / "systemctl.log").read_text()

    r = _conf_step(tmp_path, conf)          # again: nothing to change, no second backup
    assert r.returncode == 0, r.stderr
    assert conf.read_text(encoding="utf-8") == text
    assert len(list(tmp_path.glob("roverhub-net-failover.conf.bak-*"))) == 1
    assert "WIFI_CHECK=reach already set" in r.stdout


@needs_bash
def test_conf_step_refuses_a_missing_conf(tmp_path):
    r = _conf_step(tmp_path, tmp_path / "absent.conf")
    assert r.returncode != 0
    assert "guide 21 §6" in r.stderr


# --- remove, arguments, the file itself ---------------------------------------------------

@needs_bash
def test_remove_takes_the_sudoers_file_and_helper_only():
    r = _run("--dry-run", "--remove", failover_active=False)   # no failover needed to remove
    assert r.returncode == 0, r.stderr
    out = r.stdout
    assert "rm -f /etc/sudoers.d/roverhub-net /usr/local/sbin/roverhub-net" in out
    for kept in ("wifi-key.pem", "system-connections", "reach.py", "robot-id", "WIFI_CHECK"):
        assert not re.search(rf"^\s*rm .*{re.escape(kept)}", out, re.M), kept
    assert "nmcli" not in out
    assert "openssl" not in out and "visudo" not in out


@needs_bash
@pytest.mark.parametrize("args", [["--remove", "--new-key"], ["--bogus"], ["extra"]])
def test_installer_refuses_bad_arguments(args):
    r = _run("--dry-run", *args)
    assert r.returncode != 0


@needs_bash
def test_installer_says_to_restart_the_bridge_with_the_robot_idle():
    assert "restart the bridge with the robot idle" in _run("--dry-run").stdout


@needs_bash
def test_dry_run_checks_cryptography_and_the_failover_conf_before_anything():
    out = _run("--dry-run").stdout
    assert "python3 -I -c 'import cryptography'" in out
    assert out.index("import cryptography") < out.index("# 1. Directories")


@needs_bash
def test_installer_parses():
    r = subprocess.run([BASH, "-n", SCRIPT.as_posix()], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr


def test_installer_is_lf_and_executable_in_git():
    assert b"\r\n" not in SCRIPT.read_bytes()
    assert SCRIPT.read_bytes().startswith(b"#!/usr/bin/env bash\n")
    r = subprocess.run(["git", "ls-files", "-s", "scripts/install_robot_network.sh"],
                       cwd=EDGE, capture_output=True, text=True)
    assert r.stdout.startswith("100755"), r.stdout


# --- the printed root script, whole ---------------------------------------------------------

def _root_script(out: str) -> str:
    return out[out.index("set -euo pipefail"):out.index("# end of steps")]


@needs_bash
@pytest.mark.parametrize("args", [["--dry-run"], ["--dry-run", "--new-key"], ["--dry-run", "--remove"]])
def test_printed_root_script_parses(args):
    out = _run(*args).stdout
    script = _root_script(out) if "--remove" not in args else out[out.index("set -euo pipefail"):]
    script = script[:script.index("\nRemoved:")] if "--remove" in args else script
    r = subprocess.run([BASH, "-n"], input=script, capture_output=True, encoding="utf-8", timeout=30)
    assert r.returncode == 0, r.stderr


INSTALL_STUB = 'install() { local src="${@: -2:1}" dst="${@: -1}"; cat "$src" > "$dst"; }\nchown() { :; }\n'


@needs_bash
def test_reach_and_robot_id_steps_install_what_the_helper_reads(tmp_path):
    bridge = _bridge(tmp_path, "export ROBOT_ID='atlas-01'\r\n")
    out = _run("--dry-run", bridge_dir=bridge).stdout
    step = _step(out, "# 2. reach.py", "# 3. The watchdog") + _step(out, "# 5. This robot's id", "# 6. The WiFi key")
    root = tmp_path / "root"
    (root / "lib").mkdir(parents=True)
    (root / "etc").mkdir()
    step = step.replace("/usr/local/lib/roverhub", (root / "lib").as_posix()) \
               .replace("/etc/roverhub", (root / "etc").as_posix())
    r = subprocess.run([BASH, "-c", "set -euo pipefail\n" + INSTALL_STUB + step], cwd=tmp_path,
                       capture_output=True, encoding="utf-8", timeout=30)
    assert r.returncode == 0, r.stderr
    assert "robot-id: none -> atlas-01" in r.stdout

    helper = _load_helper()
    assert helper.robot_id_for({"robot_id": "atlas-01"}, helper.Paths(etc=root / "etc")) == "atlas-01"

    loader = importlib.machinery.SourceFileLoader("installed_reach", str(root / "lib" / "reach.py"))
    spec = importlib.util.spec_from_loader(loader.name, loader)
    installed = importlib.util.module_from_spec(spec)
    loader.exec_module(installed)               # by path, no sys.modules entry: as the helper loads it
    assert installed.BRIDGE_DIR == bridge.as_posix()
    assert installed.ReachPaths().bridge_env == bridge / ".env"


# --- a key the bridge's user may have planted (fix round 1) ---------------------------------

def _key_step(tmp_path, etc, *args, prefix=""):
    step = _step(_run("--dry-run", *args).stdout, "# 6. The WiFi key", "# 7. The sudoers rule")
    step = step.replace("/etc/roverhub", etc.as_posix())
    return subprocess.run([BASH, "-c", "set -euo pipefail\n" + KEY_STUBS + prefix + step], cwd=tmp_path,
                          capture_output=True, encoding="utf-8", timeout=60)


def _openssl_key(path):
    subprocess.run(["openssl", "ecparam", "-name", "prime256v1", "-genkey", "-noout", "-out", str(path)],
                   check=True, capture_output=True)


needs_openssl = pytest.mark.skipif(BASH is None or OPENSSL is None, reason="no bash or openssl")


@needs_openssl
@pytest.mark.parametrize("owner,reason", [("1000 600", "not root's (uid 1000)"),
                                          ("0 640", "open to others (mode 640)"),
                                          ("0 604", "open to others (mode 604)")])
def test_a_key_not_roots_0600_is_replaced(tmp_path, owner, reason):
    etc = tmp_path / "etc"
    etc.mkdir()
    planted = etc / "wifi-key.pem"
    _openssl_key(planted)
    before = planted.read_bytes()
    (etc / "wifi-key.pem.owner").write_text(owner)
    r = _key_step(tmp_path, etc)
    assert r.returncode == 0, r.stderr
    assert f"wifi key: made a new one (it was {reason})" in r.stdout
    assert planted.read_bytes() != before


@needs_openssl
def test_a_good_key_is_replaced_when_the_directory_was_open(tmp_path):
    etc = tmp_path / "etc"
    etc.mkdir()
    _openssl_key(etc / "wifi-key.pem")
    before = (etc / "wifi-key.pem").read_bytes()
    r = _key_step(tmp_path, etc)                        # closed directory: kept
    assert r.returncode == 0 and (etc / "wifi-key.pem").read_bytes() == before, r.stderr
    assert "made a new one" not in r.stdout
    r = _key_step(tmp_path, etc, prefix="etc_changed=1\n")
    assert r.returncode == 0, r.stderr
    assert "etc was open to others before this run)" in r.stdout
    assert (etc / "wifi-key.pem").read_bytes() != before


def _symlink_or_skip(link: Path, target: Path):
    try:
        os.symlink(target, link)
    except (OSError, NotImplementedError):
        pytest.skip("cannot make symlinks here")
    r = subprocess.run([BASH, "-c", f'[ -L "{link.as_posix()}" ]'])
    if r.returncode != 0:
        link.unlink()
        pytest.skip("bash does not see this platform's symlinks")


@needs_openssl
def test_a_planted_key_symlink_is_replaced_and_its_target_untouched(tmp_path):
    etc = tmp_path / "etc"
    etc.mkdir()
    target = tmp_path / "sudo"                  # stands in for /usr/bin/sudo
    _openssl_key(target)                        # even a valid key: never trusted through a link
    before = target.read_bytes()
    _symlink_or_skip(etc / "wifi-key.pem", target)
    r = _key_step(tmp_path, etc)
    assert r.returncode == 0, r.stderr
    assert "made a new one (it was a symlink)" in r.stdout
    assert not (etc / "wifi-key.pem").is_symlink()
    assert target.read_bytes() == before


@needs_openssl
def test_planted_pub_and_robot_id_symlinks_are_removed_not_written_through(tmp_path):
    etc = tmp_path / "etc"
    etc.mkdir()
    victim_pub, victim_id = tmp_path / "passwd", tmp_path / "shadow"
    victim_pub.write_text("root:x:0:0\n")
    victim_id.write_text("secret-line\n")
    _symlink_or_skip(etc / "wifi-key.pub", victim_pub)
    _symlink_or_skip(etc / "robot-id", victim_id)
    r = _key_step(tmp_path, etc)
    assert r.returncode == 0, r.stderr
    assert victim_pub.read_text() == "root:x:0:0\n" and not (etc / "wifi-key.pub").is_symlink()

    out = _run("--dry-run", bridge_dir=_bridge(tmp_path, "ROBOT_ID=atlas\n")).stdout
    step = _step(out, "# 5. This robot's id", "# 6. The WiFi key").replace("/etc/roverhub", etc.as_posix())
    r = subprocess.run([BASH, "-c", "set -euo pipefail\n" + INSTALL_STUB + step], cwd=tmp_path,
                       capture_output=True, encoding="utf-8", timeout=30)
    assert r.returncode == 0, r.stderr
    assert victim_id.read_text() == "secret-line\n"
    assert "secret-line" not in r.stdout          # never read back through the link
    assert (etc / "robot-id").read_text() == "atlas\n" and not (etc / "robot-id").is_symlink()


@needs_bash
def test_directory_step_refuses_a_symlinked_directory_and_records_a_change():
    step = _step(_run("--dry-run").stdout, "# 1. Directories", "# 2. reach.py")
    assert '[ ! -L "$d" ]' in step
    assert 'chown -h root:root "$d"' in step
    assert "etc_changed=1" in step
