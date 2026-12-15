"""nav_service.sh and the map chosen from the console ("Use this map",
USE_NAV_MAP, schema 0.0.29): the choice file's maps replace nav.env's, nav.env
may then be missing, a broken choice is refused, and with no map anywhere the
unit waits for one instead of failing -- so a device that has never had a map
can be given one from the console (spec 2026-11-20 section 4.4, "Any robot,
any map").

Run with --dry-run, or the functions loaded with NAV_SERVICE_LIB=1, with stubs
for ros2/setsid/pgrep/tee that record being called (none may start), and a
`python3` stub that runs the interpreter running these tests (the script reads
the choice's JSON with python3). Skipped where there is no bash.
"""
import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
SERVICE = ROOT / "scripts" / "nav_service.sh"
BASH = shutil.which("bash")
needs_bash = pytest.mark.skipif(BASH is None, reason="no bash")


def _bash_path(p) -> str:
    s = Path(p).as_posix()
    if re.match(r"^[A-Za-z]:/", s) and os.name == "nt":
        return "/" + s[0].lower() + s[2:]
    return s


@pytest.fixture
def stubs(tmp_path):
    d = tmp_path / "stubs"
    d.mkdir()
    for name in ("ros2", "setsid", "pgrep", "tee"):
        p = d / name
        p.write_bytes(b'#!/usr/bin/env bash\necho "$(basename "$0") $*" >>"$STUB_LOG"; exit 1\n')
        p.chmod(0o755)
    py = d / "python3"
    py.write_bytes(f'#!/usr/bin/env bash\nexec "{Path(sys.executable).as_posix()}" "$@"\n'.encode())
    py.chmod(0o755)
    return d


def _maps(root, name):
    m = root / name
    m.mkdir()
    (m / "loc.yaml").write_text("image: loc.pgm\n")
    (m / "plan.yaml").write_text("image: plan.pgm\n")
    return m


def _choice(path, map_yaml, planning_yaml, map_id="map-new", floor=0):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps({
        "map_id": map_id, "floor_index": floor,
        "map_yaml": None if map_yaml is None else _bash_path(map_yaml),
        "planning_yaml": None if planning_yaml is None else _bash_path(planning_yaml),
        "zones_file": "/somewhere/zones.json"}))


def _run(tmp_path, stubs, env_text, *args, snippet=None):
    env_file = tmp_path / "nav.env"
    if env_text is not None:
        env_file.write_text(env_text)
    log = tmp_path / "stub.log"
    env = dict(os.environ, HOME=_bash_path(tmp_path), STUB_LOG=_bash_path(log),
               NAV_ENV_FILE=_bash_path(env_file), CHOICE_POLL_S="0.2")
    env.pop("NAV_MAP_CHOICE_FILE", None)
    if snippet is None:
        cmd = f'export PATH="{_bash_path(stubs)}:$PATH"; exec bash "{SERVICE.as_posix()}" "$@"'
    else:
        cmd = (f'export PATH="{_bash_path(stubs)}:$PATH"; NAV_SERVICE_LIB=1 source "{SERVICE.as_posix()}"\n'
               f'{snippet}')
    r = subprocess.run([BASH, "-c", cmd, "x", *args], capture_output=True, text=True, env=env, timeout=60)
    calls = log.read_text().splitlines() if log.exists() else []
    started = [c for c in calls if c.split()[0] in ("ros2", "setsid", "tee")]
    assert started == [], f"nav_service.sh reached a process start: {started}"
    return r


def _choice_file(tmp_path):
    return tmp_path / ".local" / "state" / "roverhub" / "nav_map.json"


def _launch_args(stdout):
    line = next(line for line in stdout.splitlines() if "then after" in line)
    return line.split("nav.launch.py", 1)[1].split()


def _env(maps):
    return (f"NAV_MAP_YAML={_bash_path(maps / 'loc.yaml')}\nNAV_NAV2=true\n"
            f"NAV_PLANNING_YAML={_bash_path(maps / 'plan.yaml')}\nNAV_LIDAR_Z=0.31\n")


@needs_bash
def test_nav_service_prefers_the_choice(tmp_path, stubs):
    old, new = _maps(tmp_path, "old"), _maps(tmp_path, "new")
    _choice(_choice_file(tmp_path), new / "loc.yaml", new / "plan.yaml")
    r = _run(tmp_path, stubs, _env(old), "--dry-run")
    assert r.returncode == 0, r.stdout + r.stderr
    args = _launch_args(r.stdout)
    assert any(a.startswith("map:=") and a.endswith("new/loc.yaml") for a in args), args
    assert any(a.startswith("planning_map:=") and a.endswith("new/plan.yaml") for a in args), args
    assert not any("old/" in a for a in args), args
    # the env file's other settings still apply, and it is not edited
    assert "lidar_z:=0.31" in args
    assert (tmp_path / "nav.env").read_text() == _env(old)
    assert "map map-new floor 0 was chosen from the console" in r.stdout


@needs_bash
def test_without_a_choice_the_env_files_maps_are_used(tmp_path, stubs):
    old = _maps(tmp_path, "old")
    r = _run(tmp_path, stubs, _env(old), "--dry-run")
    assert r.returncode == 0, r.stderr
    assert any(a.endswith("old/loc.yaml") for a in _launch_args(r.stdout))
    assert "chosen from the console" not in r.stdout


@needs_bash
def test_a_choice_needs_no_env_file(tmp_path, stubs):
    new = _maps(tmp_path, "new")
    _choice(_choice_file(tmp_path), new / "loc.yaml", new / "plan.yaml")
    r = _run(tmp_path, stubs, None, "--dry-run")
    assert r.returncode == 0, r.stdout + r.stderr
    assert any(a.endswith("new/loc.yaml") for a in _launch_args(r.stdout))
    assert "no env file" in r.stdout


@needs_bash
def test_a_choice_without_a_planning_grid_does_not_borrow_the_env_files(tmp_path, stubs):
    old, new = _maps(tmp_path, "old"), _maps(tmp_path, "new")
    _choice(_choice_file(tmp_path), new / "loc.yaml", None)
    r = _run(tmp_path, stubs, _env(old), "--dry-run")
    # NAV_NAV2=true needs a planning grid, and the old map's is not this map's
    assert r.returncode == 78, r.stdout + r.stderr
    assert "needs NAV_PLANNING_YAML" in r.stderr


@needs_bash
@pytest.mark.parametrize("text, words", [
    ("{not json", "not readable JSON"),
    ('{"map_id": "../etc", "floor_index": 0, "map_yaml": "/a.yaml", "zones_file": "/z"}', "map_id"),
    ('{"map_id": "map-x", "floor_index": -1, "map_yaml": "/a.yaml", "zones_file": "/z"}', "floor_index"),
    ('{"map_id": "map-x", "floor_index": 0, "map_yaml": "", "zones_file": "/z"}', "map_yaml"),
])
def test_a_broken_choice_is_refused_78(tmp_path, stubs, text, words):
    old = _maps(tmp_path, "old")
    path = _choice_file(tmp_path)
    path.parent.mkdir(parents=True)
    path.write_text(text)
    r = _run(tmp_path, stubs, _env(old), "--dry-run")
    assert r.returncode == 78, r.stdout + r.stderr
    assert "cannot be used" in r.stderr and words in r.stderr


@needs_bash
def test_no_map_anywhere_is_not_a_config_error(tmp_path, stubs):
    r = _run(tmp_path, stubs, "NAV_NAV2=true\n", "--dry-run")
    assert r.returncode == 0, r.stdout + r.stderr
    # install_nav_service.sh accepts a dry run that says "would run"
    assert "no map yet" in r.stdout and "would run" in r.stdout


@needs_bash
def test_with_no_map_the_unit_waits_and_exits_0_once_one_is_chosen(tmp_path, stubs):
    new = _maps(tmp_path, "new")
    staged = tmp_path / "staged.json"
    _choice(staged, new / "loc.yaml", new / "plan.yaml")
    target = _choice_file(tmp_path)
    target.parent.mkdir(parents=True)
    snippet = (f'( sleep 0.6; cp "{_bash_path(staged)}" "$NAV_MAP_CHOICE_FILE" ) &\n'
               "wait_for_map\necho never-here\n")
    r = _run(tmp_path, stubs, None, snippet=snippet)
    assert r.returncode == 0, r.stdout + r.stderr
    assert "no map yet" in r.stdout and "a map was chosen" in r.stdout
    assert "never-here" not in r.stdout


@pytest.mark.skipif(not sys.platform.startswith("linux") or BASH is None, reason="needs Linux signals")
def test_a_sigint_while_waiting_for_a_map_exits_0(tmp_path, stubs):
    """USE_NAV_MAP's restart is a SIGINT to the unit's main process: while
    the script waits for a map, that ends it cleanly for Restart=always."""
    snippet = "( sleep 0.6; kill -INT $$ ) &\nwait_for_map\necho never-here\n"
    r = _run(tmp_path, stubs, None, snippet=snippet)
    assert r.returncode == 0, r.stdout + r.stderr
    assert "stopped while waiting for a map" in r.stdout and "never-here" not in r.stdout


# ---- a device that has never had a map: provisioning (fix round 1) -----------------
#
# install_nav_service.sh runs on the dev machine and drives the device over
# ssh/scp. Here `ssh` runs its command locally, `scp` copies locally and
# `sudo` is not passwordless, so the installer goes as far as a real Jetson
# does before its sudo step (exit 2, unit staged), against a fake home.

ENV_EXAMPLE = ROOT / "deploy" / "nav.env.example"
INSTALL = ROOT / "scripts" / "install_nav_service.sh"
PROVISION = ROOT / "scripts" / "provision_jetson.sh"


def _device_home(tmp_path):
    home = tmp_path / "home"
    for rel in ("livox_ws/install/setup.bash", "roverhub/nav_ws/install/setup.bash", "ros/setup.bash"):
        f = home / rel
        f.parent.mkdir(parents=True, exist_ok=True)
        f.write_text("")
    return home


def _remote_stubs(stubs):
    for name, body in (
        ("ssh", 'exec bash -c "${@: -1}"\n'),
        ("scp", 'dest="${@: -1}"; src="${@: -2:1}"; cp "$src" "${dest#*:}"\n'),
        ("sudo", "exit 1\n"),
    ):
        p = stubs / name
        p.write_bytes(("#!/usr/bin/env bash\n" + body).encode())
        p.chmod(0o755)


def _install(tmp_path, stubs, home):
    _remote_stubs(stubs)
    log = tmp_path / "stub.log"
    env = dict(os.environ, HOME=_bash_path(home), EDGE_HOME=_bash_path(home), EDGE_PATH=_bash_path(ROOT),
               ROS_SETUP=_bash_path(home / "ros" / "setup.bash"), STUB_LOG=_bash_path(log))
    for key in ("NAV_ENV_FILE", "NAV_MAP_CHOICE_FILE", "DRY_RUN"):
        env.pop(key, None)
    cmd = f'export PATH="{_bash_path(stubs)}:$PATH"; exec bash "{INSTALL.as_posix()}"'
    r = subprocess.run([BASH, "-c", cmd], capture_output=True, text=True, env=env, timeout=120)
    calls = log.read_text().splitlines() if log.exists() else []
    assert [c for c in calls if c.split()[0] in ("ros2", "setsid", "tee")] == []
    return r


def test_the_env_example_names_no_map():
    text = ENV_EXAMPLE.read_text(encoding="utf-8")
    assert re.search(r"^NAV_MAP_YAML=$", text, re.M) and re.search(r"^NAV_PLANNING_YAML=$", text, re.M)
    assert not re.search(r"^NAV_[A-Z_]*YAML=/", text, re.M)


@needs_bash
def test_the_env_example_as_installed_waits_for_a_map(tmp_path, stubs):
    r = _run(tmp_path, stubs, ENV_EXAMPLE.read_text(encoding="utf-8"), "--dry-run")
    assert r.returncode == 0, r.stdout + r.stderr
    assert "no map yet" in r.stdout and "would run" in r.stdout


@needs_bash
def test_the_installer_accepts_a_device_with_no_map_yet(tmp_path, stubs):
    home = _device_home(tmp_path)
    r = _install(tmp_path, stubs, home)
    out = r.stdout + r.stderr
    # staged and stopped at sudo, as on the Jetson: provisioning installs it in its step 7
    assert r.returncode == 2, out
    nav_env = home / ".config" / "roverhub" / "nav.env"
    assert nav_env.read_text(encoding="utf-8") == ENV_EXAMPLE.read_text(encoding="utf-8")
    assert "no map yet: give it one from the console" in out
    assert "nav_service.sh --dry-run accepts it" in out and "FAIL" not in out
    assert (home / "roverhub" / "staging" / "roverhub-nav.service").is_file()


@needs_bash
def test_the_installer_keeps_an_existing_env_file_and_still_refuses_a_missing_map(tmp_path, stubs):
    home = _device_home(tmp_path)
    nav_env = home / ".config" / "roverhub" / "nav.env"
    nav_env.parent.mkdir(parents=True)
    nav_env.write_text("NAV_MAP_YAML=/nowhere/map.yaml\nNAV_NAV2=false\n")
    r = _install(tmp_path, stubs, home)
    assert r.returncode == 1, r.stdout + r.stderr
    assert "kept as it is" in r.stdout and "refused nav.env" in r.stdout and "no map at" in r.stdout
    assert not (home / "roverhub" / "staging" / "roverhub-nav.service").exists()


def test_provisioning_no_longer_needs_a_map_for_the_nav_unit():
    code = PROVISION.read_text(encoding="utf-8")
    assert "it needs this robot's map on the device" not in code
    assert 'run_installer nav roverhub-nav.service "$SCRIPT_DIR/install_nav_service.sh"' in code
    install = INSTALL.read_text(encoding="utf-8")
    assert "rover-jetson's office maps" not in install
    # the dry run's "no map yet" line contains what the installer looks for
    assert 'grep -q "would run"' in install


# ---- NAV_LOCALISER=cloud against the map chosen from the console (2026-12-03) -------

def _cloud(tmp_path, meta):
    pcd = tmp_path / "srv" / "localisation_cloud.pcd"
    pcd.parent.mkdir(parents=True, exist_ok=True)
    pcd.write_bytes(b"pcd")
    if meta is not None:
        (tmp_path / "srv" / "localisation_cloud.json").write_text(
            meta if isinstance(meta, str) else json.dumps(meta))
    return pcd


def _check(tmp_path, stubs, pcd, map_id="map-new", floor=0):
    snippet = (f'NAV_CLOUD_PCD="{_bash_path(pcd)}"; CHOICE_MAP_ID="{map_id}"; CHOICE_FLOOR="{floor}"\n'
               'check_cloud_map && echo CHECKED')
    return _run(tmp_path, stubs, None, snippet=snippet)


@needs_bash
def test_a_cloud_of_the_chosen_map_is_accepted(tmp_path, stubs):
    pcd = _cloud(tmp_path, {"map_id": "map-new", "floor_index": 0, "points": 5})
    r = _check(tmp_path, stubs, pcd)
    assert r.returncode == 0 and "CHECKED" in r.stdout, r.stderr


@needs_bash
@pytest.mark.parametrize("meta, words", [
    ({"map_id": "map-old", "floor_index": 0}, "the console chose map map-new floor 0"),
    ({"map_id": "map-new", "floor_index": 1}, "map/floor 'map-new 1'"),
    ("{not json", "cannot be read"),
])
def test_a_cloud_of_another_map_is_refused_78(tmp_path, stubs, meta, words):
    r = _check(tmp_path, stubs, _cloud(tmp_path, meta))
    assert r.returncode == 78, r.stdout + r.stderr
    assert words in r.stderr and "CHECKED" not in r.stdout


@needs_bash
def test_a_cloud_with_no_record_is_let_through_with_a_warning(tmp_path, stubs):
    r = _check(tmp_path, stubs, _cloud(tmp_path, None))
    assert r.returncode == 0 and "CHECKED" in r.stdout
    assert "cannot be checked against map map-new" in r.stderr


@needs_bash
def test_without_a_choice_there_is_nothing_to_compare(tmp_path, stubs):
    pcd = _cloud(tmp_path, {"map_id": "map-old", "floor_index": 0})
    r = _check(tmp_path, stubs, pcd, map_id="")
    assert r.returncode == 0 and "CHECKED" in r.stdout and not r.stderr


@needs_bash
@pytest.mark.parametrize("cloud_map, code", [("map-new", 0), ("map-old", 0)])
def test_the_service_checks_the_cloud_against_the_chosen_map(tmp_path, stubs, cloud_map, code):
    """The whole start: the console chose map-new; NAV_CLOUD_PCD from the env
    file is map-new's (the cloud localiser on it) or still the old map's --
    since 2026-12-13 AMCL on map-new's 2-D map, never another map's cloud."""
    old, new = _maps(tmp_path, "old"), _maps(tmp_path, "new")
    _choice(_choice_file(tmp_path), new / "loc.yaml", new / "plan.yaml")
    pcd = _cloud(tmp_path, {"map_id": cloud_map, "floor_index": 0})
    env = _env(old) + f"NAV_LOCALISER=cloud\nNAV_CLOUD_PCD={_bash_path(pcd)}\n"
    r = _run(tmp_path, stubs, env, "--dry-run")
    assert r.returncode == code, r.stdout + r.stderr
    args = _launch_args(r.stdout)
    if cloud_map == "map-new":
        assert "localiser:=cloud" in args
        assert any(a.startswith("cloud_pcd:=") and a.endswith("srv/localisation_cloud.pcd") for a in args)
    else:
        assert "localiser:=cloud" not in args and not any(a.startswith("cloud_pcd:=") for a in args)
        assert "has no localisation cloud" in r.stderr and "AMCL" in r.stderr


@needs_bash
def test_a_chosen_map_with_no_cloud_and_no_nav_cloud_pcd_runs_amcl(tmp_path, stubs):
    """2026-12-13: Use this map on the 11-29 survey (no cloud) stopped the nav
    stack -- no lidar, no Set position. Now AMCL on its 2-D map."""
    old, new = _maps(tmp_path, "old"), _maps(tmp_path, "new")
    _choice(_choice_file(tmp_path), new / "loc.yaml", new / "plan.yaml")
    env = _env(old) + "NAV_LOCALISER=cloud\nNAV_CLOUD_PCD=/nowhere/localisation_cloud.pcd\n"
    r = _run(tmp_path, stubs, env, "--dry-run")
    assert r.returncode == 0, r.stdout + r.stderr
    assert "localiser:=cloud" not in _launch_args(r.stdout)
    assert "AMCL" in r.stderr


# ---- the 3-D finder beside AMCL, for the map chosen from the console (2026-12-10) ----

def _survey_cloud(tmp_path, survey, map_id, floor=0, mtime=None):
    d = tmp_path / "surveys" / survey / "pipeline"
    d.mkdir(parents=True, exist_ok=True)
    pcd = d / "localisation_cloud.pcd"
    pcd.write_bytes(b"pcd")
    (d / "localisation_cloud.json").write_text(json.dumps({"map_id": map_id, "floor_index": floor}))
    if mtime is not None:
        os.utime(pcd, (mtime, mtime))
    return pcd


def _finder_args(r):
    return [a for a in _launch_args(r.stdout) if a.startswith(("finder_pcd:=", "localiser:=", "cloud_pcd:="))]


@needs_bash
def test_the_chosen_maps_newest_survey_cloud_starts_the_finder(tmp_path, stubs):
    old, new = _maps(tmp_path, "old"), _maps(tmp_path, "new")
    _choice(_choice_file(tmp_path), new / "loc.yaml", new / "plan.yaml")
    _survey_cloud(tmp_path, "s-1", "map-new", mtime=1_000_000)
    _survey_cloud(tmp_path, "s-2", "map-new", mtime=2_000_000)
    _survey_cloud(tmp_path, "s-3", "map-old", mtime=3_000_000)   # another map: never
    _survey_cloud(tmp_path, "s-4", "map-new", floor=1, mtime=4_000_000)   # another floor: never
    r = _run(tmp_path, stubs, _env(old), "--dry-run")
    assert r.returncode == 0, r.stdout + r.stderr
    got = _finder_args(r)
    assert len(got) == 1 and got[0].endswith("surveys/s-2/pipeline/localisation_cloud.pcd"), got


@needs_bash
def test_no_cloud_for_the_chosen_map_is_amcl_alone_as_before(tmp_path, stubs):
    old, new = _maps(tmp_path, "old"), _maps(tmp_path, "new")
    _choice(_choice_file(tmp_path), new / "loc.yaml", new / "plan.yaml")
    _survey_cloud(tmp_path, "s-3", "map-old")
    r = _run(tmp_path, stubs, _env(old), "--dry-run")
    assert r.returncode == 0, r.stdout + r.stderr
    assert _finder_args(r) == []
    assert "no localisation cloud for map map-new floor 0" in r.stdout


@needs_bash
@pytest.mark.parametrize("cloud_map, used", [("map-new", True), ("map-old", False), (None, False)])
def test_nav_cloud_pcd_feeds_the_finder_only_when_it_is_the_chosen_maps(tmp_path, stubs, cloud_map, used):
    old, new = _maps(tmp_path, "old"), _maps(tmp_path, "new")
    _choice(_choice_file(tmp_path), new / "loc.yaml", new / "plan.yaml")
    pcd = _cloud(tmp_path, None if cloud_map is None else {"map_id": cloud_map, "floor_index": 0})
    r = _run(tmp_path, stubs, _env(old) + f"NAV_CLOUD_PCD={_bash_path(pcd)}\n", "--dry-run")
    assert r.returncode == 0, r.stdout + r.stderr          # never a refusal under AMCL
    got = _finder_args(r)
    if used:
        assert len(got) == 1 and got[0].endswith("srv/localisation_cloud.pcd")
    else:
        assert got == [] and "no 3-D finder (AMCL alone)" in r.stderr


# ---- the map's own cloud, sent with it (map_sync THE LOCALISATION CLOUD, 2026-12-10) ----

def _own_cloud(maps, map_id, floor=0):
    pcd = maps / f"floor{floor}_localisation_cloud.pcd"
    pcd.write_bytes(b"pcd")
    (maps / f"floor{floor}_localisation_cloud.json").write_text(
        json.dumps({"map_id": map_id, "floor_index": floor}))
    return pcd


@needs_bash
def test_the_maps_own_cloud_is_preferred_over_the_surveys(tmp_path, stubs):
    old, new = _maps(tmp_path, "old"), _maps(tmp_path, "new")
    _choice(_choice_file(tmp_path), new / "loc.yaml", new / "plan.yaml")
    _survey_cloud(tmp_path, "s-2", "map-new", mtime=4_000_000_000)   # newer, but a survey's
    _own_cloud(new, "map-new")
    r = _run(tmp_path, stubs, _env(old), "--dry-run")
    assert r.returncode == 0, r.stdout + r.stderr
    got = _finder_args(r)
    assert len(got) == 1 and got[0].endswith("new/floor0_localisation_cloud.pcd"), got
    assert "own localisation cloud (sent with the map)" in r.stdout


@needs_bash
@pytest.mark.parametrize("cloud_map, floor", [("map-old", 0), ("map-new", 1)])
def test_a_cloud_beside_the_map_that_names_another_map_or_floor_is_passed_over(tmp_path, stubs, cloud_map, floor):
    old, new = _maps(tmp_path, "old"), _maps(tmp_path, "new")
    _choice(_choice_file(tmp_path), new / "loc.yaml", new / "plan.yaml")
    pcd = _own_cloud(new, cloud_map)
    if floor != 0:                                   # a floor-1 record under floor 0's name
        (new / "floor0_localisation_cloud.json").write_text(json.dumps({"map_id": cloud_map, "floor_index": 1}))
    _survey_cloud(tmp_path, "s-1", "map-new")
    r = _run(tmp_path, stubs, _env(old), "--dry-run")
    assert r.returncode == 0, r.stdout + r.stderr          # never a refusal
    got = _finder_args(r)
    assert len(got) == 1 and got[0].endswith("surveys/s-1/pipeline/localisation_cloud.pcd"), got
    assert f"{pcd.name}" in r.stderr and "not used for the 3-D finder" in r.stderr


@needs_bash
def test_nav_cloud_pcd_still_wins_over_the_maps_own_cloud(tmp_path, stubs):
    old, new = _maps(tmp_path, "old"), _maps(tmp_path, "new")
    _choice(_choice_file(tmp_path), new / "loc.yaml", new / "plan.yaml")
    _own_cloud(new, "map-new")
    pcd = _cloud(tmp_path, {"map_id": "map-new", "floor_index": 0})
    r = _run(tmp_path, stubs, _env(old) + f"NAV_CLOUD_PCD={_bash_path(pcd)}\n", "--dry-run")
    assert r.returncode == 0, r.stdout + r.stderr
    got = _finder_args(r)
    assert len(got) == 1 and got[0].endswith("srv/localisation_cloud.pcd"), got


# ---- after a site move: the env file's maps are the old site's (2026-12-16) --------
#
# COEX, 2026-12-16: rover-jetson was moved from the office to COEX. SET_SITE
# cleared the map choice and the bridge rightly ran no map, but this script,
# finding no choice, fell back to nav.env's maps -- the office grid and the
# office localisation cloud -- and the cloud localiser searched the office at
# COEX for an hour. A site move now leaves a marker (nav_map_choice.
# env_maps_off_path); with it and no choice, the env file's maps do not apply.

def _env_with_cloud(maps):
    return _env(maps) + f"NAV_LOCALISER=cloud\nNAV_CLOUD_PCD={_bash_path(maps / 'cloud.pcd')}\n"


def _marker(tmp_path):
    return tmp_path / ".local" / "state" / "roverhub" / "nav_map.elsewhere"


@needs_bash
def test_after_a_site_move_the_env_files_maps_are_not_used(tmp_path, stubs):
    old = _maps(tmp_path, "old")
    (old / "cloud.pcd").write_text("not a cloud")
    marker = _marker(tmp_path)
    marker.parent.mkdir(parents=True)
    marker.write_text("moved to site coex; nav.env's maps are site-dev's\n")
    r = _run(tmp_path, stubs, _env_with_cloud(old), "--dry-run")
    assert r.returncode == 0, r.stdout + r.stderr
    assert "no map yet" in r.stdout, r.stdout
    assert "then after" not in r.stdout, r.stdout
    assert "moved to site coex" in r.stdout, r.stdout


@needs_bash
def test_after_a_site_move_a_choice_there_is_used(tmp_path, stubs):
    old, new = _maps(tmp_path, "old"), _maps(tmp_path, "new")
    marker = _marker(tmp_path)
    marker.parent.mkdir(parents=True)
    marker.write_text("moved to site coex\n")
    _choice(_choice_file(tmp_path), new / "loc.yaml", new / "plan.yaml")
    r = _run(tmp_path, stubs, _env(old), "--dry-run")
    assert r.returncode == 0, r.stdout + r.stderr
    args = _launch_args(r.stdout)
    assert any(a.endswith("new/loc.yaml") for a in args), args
    assert not any("old/" in a for a in args), args


@needs_bash
def test_an_unreadable_marker_still_keeps_the_env_files_maps_off(tmp_path, stubs):
    old = _maps(tmp_path, "old")
    marker = _marker(tmp_path)
    marker.mkdir(parents=True)  # a directory: exists, cannot be read as a file
    r = _run(tmp_path, stubs, _env(old), "--dry-run")
    assert r.returncode == 0, r.stdout + r.stderr
    assert "no map yet" in r.stdout and "then after" not in r.stdout, r.stdout
