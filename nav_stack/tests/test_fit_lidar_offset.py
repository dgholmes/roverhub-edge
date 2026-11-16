"""localiser/fit_lidar_offset.py and scripts/calibrate_lidar_mount.sh, offline.

The fit's arithmetic runs on synthetic trajectories: a body that turns on the
spot both ways and walks short straights, a lidar bolted to it at a known
offset and heading, and foot odometry that measures distance short by a known
scale. The fit must hand all three back. The tilt runs on synthetic gravity,
and the pass/fail rule on its limits. No ROS, no bag: read_bag is the only
part that needs either, and it is not called here.

The script itself cannot run without a Jetson. What is checked: bash parses
it, it is LF, it never `pkill -f`s or SIGKILLs by a pattern, and its refusal
when the lidar is in use, with stubs for systemctl and pgrep first on PATH.
"""
import math
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "localiser"))

import fit_lidar_offset as fit  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / "scripts" / "calibrate_lidar_mount.sh"
NAV2_QUAD = ROOT / "nav_stack" / "config" / "nav2_quad.yaml"
BASH = shutil.which("bash")


# ---- synthetic trajectories -------------------------------------------------------

def _body_path(rate_hz=50.0, turns=True, walks=True):
    """(t, x, y, yaw) of base_link: stand, then spot turns both ways and short
    straight walks, then stand. Spot turns at 0.5 rad/s."""
    segs = [("stand", 5.0, 0.0, 0.0)]
    if turns:
        segs += [("turn", 6.0, 0.0, 0.5), ("stand", 1.0, 0, 0), ("turn", 6.0, 0.0, -0.5),
                 ("turn", 8.0, 0.0, 0.45), ("stand", 1.0, 0, 0), ("turn", 10.0, 0.0, -0.4),
                 ("turn", 6.0, 0.0, 0.5), ("turn", 6.0, 0.0, -0.5)]
    if walks:
        segs += [("walk", 5.0, 0.3, 0.0), ("stand", 1.0, 0, 0), ("walk", 5.0, -0.3, 0.0),
                 ("walk", 4.0, 0.25, 0.05)]
    if turns:
        segs += [("turn", 6.0, 0.0, 0.5), ("turn", 6.0, 0.0, -0.5)]
    segs += [("stand", 5.0, 0.0, 0.0)]
    dt = 1.0 / rate_hz
    t, x, y, yaw = 0.0, 0.0, 0.0, 0.0
    rows = [(t, x, y, yaw)]
    for _name, dur, v, w in segs:
        for _ in range(int(round(dur * rate_hz))):
            x += v * math.cos(yaw) * dt
            y += v * math.sin(yaw) * dt
            yaw += w * dt
            t += dt
            rows.append((t, x, y, yaw))
    return np.array(rows)


HEADING = math.radians(-1.3)


def _odometries(body, d=(0.234, 0.015), heading=HEADING, scale=1.10,
                noise=0.0, seed=0):
    """(foot, lio) as read_bag returns them. The lidar sits at `d` in
    base_link, turned by `heading`; foot odometry reports positions shrunk by
    `scale` (s * t_A is the true motion); the lidar's odometry starts at its
    own origin, as FAST-LIO2's does."""
    rng = np.random.default_rng(seed)
    t, x, y, yaw = body.T
    foot = np.column_stack([t, x / scale, y / scale, yaw])
    lx = x + np.cos(yaw) * d[0] - np.sin(yaw) * d[1]
    ly = y + np.sin(yaw) * d[0] + np.cos(yaw) * d[1]
    lyaw = yaw + heading
    # into the lidar's own start frame
    c, s = math.cos(lyaw[0]), math.sin(lyaw[0])
    ox, oy = lx - lx[0], ly - ly[0]
    lio = np.column_stack([t, c * ox + s * oy, -s * ox + c * oy, lyaw - lyaw[0]])
    if noise:
        lio[:, 1:3] += rng.normal(0, noise, (len(lio), 2))
        foot[:, 1:3] += rng.normal(0, noise, (len(foot), 2))
    # FAST-LIO2 publishes ~10 Hz, foot odometry ~200 Hz: thin the lidar's
    lio = lio[::5]
    # wrap the yaws the way a quaternion would hand them back
    for a in (foot, lio):
        a[:, 3] = np.arctan2(np.sin(a[:, 3]), np.cos(a[:, 3]))
    return foot, lio


def _fit(foot, lio, win=3.0):
    W = fit.windows(foot, lio, win)
    turning = fit.turning_mask(W)
    best = fit.solve_planar(W[turning])
    med = float(np.median(fit.window_residuals(best, W[turning])))
    return best, med, int(turning.sum())


def test_recovers_a_known_offset_heading_and_scale():
    foot, lio = _odometries(_body_path())
    (dx, dy, s, th), med, n = _fit(foot, lio)
    assert dx == pytest.approx(0.234, abs=1e-3)
    assert dy == pytest.approx(0.015, abs=1e-3)
    assert s == pytest.approx(1.10, abs=1e-3)
    assert math.degrees(th) == pytest.approx(-1.3, abs=0.05)
    assert med < 1e-3
    assert n >= fit.MIN_TURNING_WINDOWS
    assert fit.offset_verdict(med, n)[0]


@pytest.mark.parametrize("d, heading_deg, scale", [
    ((0.10, -0.05), 0.0, 1.0),
    ((-0.15, 0.08), 4.0, 0.95),
    ((0.30, 0.00), -3.0, 1.12),
])
def test_recovers_other_mounts_with_noise(d, heading_deg, scale):
    foot, lio = _odometries(_body_path(), d=d, heading=math.radians(heading_deg),
                            scale=scale, noise=0.003, seed=7)
    (dx, dy, s, th), med, n = _fit(foot, lio)
    assert dx == pytest.approx(d[0], abs=0.01)
    assert dy == pytest.approx(d[1], abs=0.01)
    # Spot turns barely move base_link, so turning windows pin the scale only
    # loosely; it is reported, never applied.
    assert s == pytest.approx(scale, abs=0.03)
    assert math.degrees(th) == pytest.approx(heading_deg, abs=0.5)
    assert med < fit.MAX_RESIDUAL_M


def test_a_lidar_mounted_backwards_is_found_from_the_other_starts():
    foot, lio = _odometries(_body_path(), d=(0.2, 0.0), heading=math.radians(178.0))
    (dx, dy, _s, th), _med, _n = _fit(foot, lio)
    assert dx == pytest.approx(0.2, abs=1e-3)
    assert math.degrees(th) % 360 == pytest.approx(178.0, abs=0.05)


def test_straight_walks_alone_fail_for_want_of_turns():
    foot, lio = _odometries(_body_path(turns=False))
    W = fit.windows(foot, lio, 3.0)
    n = int(fit.turning_mask(W).sum())
    assert n < fit.MIN_TURNING_WINDOWS
    ok, reasons = fit.offset_verdict(0.01, n)
    assert not ok and "turning windows" in reasons[0]


def test_numpy_solver_matches_scipy_where_scipy_exists():
    scipy_opt = pytest.importorskip("scipy.optimize")
    foot, lio = _odometries(_body_path(), noise=0.004, seed=3)
    W = fit.windows(foot, lio, 3.0)
    W = W[fit.turning_mask(W)]
    x0 = [0.0, 0.0, 1.0, 0.0]
    ref = scipy_opt.least_squares(fit.residual, x0, args=(W,), loss="soft_l1",
                                  f_scale=fit.SOFT_L1_SCALE)
    mine, cost = fit._least_squares_numpy(W, x0)
    assert np.allclose(mine, ref.x, atol=1e-4)
    assert cost == pytest.approx(ref.cost, rel=1e-4)


def test_numpy_solver_alone_recovers_the_mount():
    foot, lio = _odometries(_body_path(), noise=0.002, seed=1)
    W = fit.windows(foot, lio, 3.0)
    W = W[fit.turning_mask(W)]
    x, _ = fit._least_squares_numpy(W, [0.0, 0.0, 1.0, 0.0])
    assert x[0] == pytest.approx(0.234, abs=0.005)
    assert x[1] == pytest.approx(0.015, abs=0.005)


def test_soft_l1_cost_is_scipys_definition():
    r = np.array([0.0, 0.05, -0.2])
    z = (r / 0.05) ** 2
    assert fit.soft_l1_cost(r, 0.05) == pytest.approx(0.5 * 0.05 ** 2 * np.sum(2 * (np.sqrt(1 + z) - 1)))


# ---- the pass/fail rule -------------------------------------------------------------

@pytest.mark.parametrize("residual, n, ok", [
    (0.022, 352, True),           # the 2026-11-13 bag
    (0.050, 20, True),            # both limits are inclusive
    (0.051, 200, False),
    (0.010, 19, False),
    (0.200, 5, False),
    (math.nan, 0, False),         # no fit at all
])
def test_offset_verdict(residual, n, ok):
    got, reasons = fit.offset_verdict(residual, n)
    assert got is ok
    assert bool(reasons) is (not ok)


def test_offset_verdict_names_both_failures():
    _, reasons = fit.offset_verdict(0.3, 3)
    assert len(reasons) == 2


# ---- the tilt ----------------------------------------------------------------------

def _gravity_for(pitch_deg, roll_deg, g=1.0):
    """The accelerometer's mean at rest (specific force: UP), body pitched
    nose-down by pitch and rolled left-up by roll (ROS, ZYX)."""
    p, r = math.radians(pitch_deg), math.radians(roll_deg)
    return np.array([-math.sin(p), math.cos(p) * math.sin(r), math.cos(p) * math.cos(r)]) * g


@pytest.mark.parametrize("pitch, roll", [(5.9, 0.0), (12.0, -2.5), (-3.0, 4.0), (0.0, 0.0)])
def test_pitch_and_roll_from_gravity(pitch, roll):
    t = fit.tilt_from_gravity([_gravity_for(pitch, roll, g=9.81)])
    assert t["pitch_deg"] == pytest.approx(pitch, abs=1e-9)
    assert t["roll_deg"] == pytest.approx(roll, abs=1e-9)
    assert t["g"] == pytest.approx(9.81)


def test_nose_down_is_a_positive_floor_slope_x_as_cloud_to_scan_reads_it():
    # the 2026-11-09 reading: 0.1035 is 5.9 deg nose-down
    t = fit.tilt_from_gravity([_gravity_for(5.91, 0.0)])
    assert t["floor_slope_x"] == pytest.approx(0.1035, abs=5e-4)
    assert t["floor_slope_y"] == pytest.approx(0.0, abs=1e-12)
    # and cloud_to_scan's own levelling turns that floor normal onto +z
    sys.path.insert(0, str(ROOT / "nav_stack"))
    from nav_stack.cloud_to_scan import level_rotation
    up = _gravity_for(5.91, 0.0)
    R = level_rotation(t["floor_slope_x"], t["floor_slope_y"])
    assert np.allclose(R @ up, [0, 0, 1], atol=1e-9)


def test_slopes_and_gravity_agree_both_ways():
    for sx, sy in ((0.1035, 0.0), (0.2, -0.05), (0.0, 0.0)):
        t = fit.tilt_from_slopes(sx, sy)
        back = fit.tilt_from_gravity([_gravity_for(t["pitch_deg"], t["roll_deg"])])
        assert back["floor_slope_x"] == pytest.approx(sx, abs=1e-9)
        assert back["floor_slope_y"] == pytest.approx(sy, abs=1e-9)


def test_tilt_from_noisy_gravity_averages_out():
    rng = np.random.default_rng(0)
    acc = _gravity_for(8.0, -1.0) + rng.normal(0, 0.02, (4000, 3))
    t = fit.tilt_from_gravity(acc)
    assert t["pitch_deg"] == pytest.approx(8.0, abs=0.1)
    assert t["roll_deg"] == pytest.approx(-1.0, abs=0.1)


def _imu(rate_hz=200.0):
    """Still 5 s, moving 10 s, still 3 s, a 1 s still blip mid-move."""
    t = np.arange(0, 18, 1 / rate_hz)
    gyro = np.zeros((len(t), 3))
    moving = (t >= 5) & (t < 15) & ~((t >= 9) & (t < 10))
    gyro[moving, 2] = 0.5
    gyro += np.random.default_rng(0).normal(0, 0.005, gyro.shape)
    return t, gyro, moving


def test_still_mask_keeps_only_long_still_stretches():
    t, gyro, moving = _imu()
    m = fit.still_mask(t, gyro)
    assert not m[moving].any()
    assert m[t < 4.75].all()                       # the opening stand
    assert m[t >= 15.25].all()                     # the closing stand
    assert not m[(t >= 9) & (t < 10)].any()        # 1 s is not long enough


def test_still_mask_of_nothing():
    assert fit.still_mask([], np.zeros((0, 3))).shape == (0,)


def test_tilt_verdict():
    configured = fit.tilt_from_slopes(0.1035, 0.0)               # 5.9 deg
    same = fit.tilt_from_gravity([_gravity_for(5.3, 0.2)])       # standing on the old mount
    steeper = fit.tilt_from_gravity([_gravity_for(15.0, 0.0)])   # a tilted new case
    rolled = fit.tilt_from_gravity([_gravity_for(5.9, 1.6)])
    assert fit.tilt_verdict(same, configured)[0] is False
    change, dp, dr = fit.tilt_verdict(steeper, configured)
    assert change and dp == pytest.approx(15.0 - 5.91, abs=0.02)
    assert fit.tilt_verdict(rolled, configured)[0] is True


def test_configured_slopes_from_the_repos_nav2_quad():
    sx, sy = fit.configured_slopes(NAV2_QUAD.read_text(encoding="utf-8"))
    assert (sx, sy) == (0.1035, 0.0)
    assert fit.DEFAULT_CONFIG == NAV2_QUAD


def test_configured_slopes_reads_only_cloud_to_scan():
    text = ("other_node:\n  ros__parameters:\n    floor_slope_x: 9.0\n"
            "cloud_to_scan:\n  ros__parameters:\n    floor_slope_y: -0.02\n    band_lo: 0.6\n"
            "amcl:\n  ros__parameters:\n    floor_slope_x: 7.0\n")
    assert fit.configured_slopes(text) == (0.0, -0.02)   # x unset: the node's default
    assert fit.configured_slopes("amcl:\n  x: 1\n") is None


def test_report_tilt_says_change_for_a_steeper_mount(tmp_path, capsys):
    cfg = tmp_path / "nav2_quad.yaml"
    cfg.write_text("cloud_to_scan:\n  ros__parameters:\n    floor_slope_x: 0.1035\n    floor_slope_y: 0.0\n")
    t = np.arange(0, 20, 0.005)
    gyro = np.zeros((len(t), 3))
    acc = np.tile(_gravity_for(14.0, 0.0), (len(t), 1))
    walking = (t >= 5) & (t < 15)
    gyro[walking, 2] = 0.6
    acc[walking] = _gravity_for(15.0, 0.0)
    imu = np.column_stack([t, acc, gyro])
    assert fit.report_tilt(imu, cfg) is True
    out = capsys.readouterr().out
    assert "LEVELLING MUST CHANGE" in out
    assert f"floor_slope_x: {math.tan(math.radians(15.0)):.4f}" in out   # the moving reading


def test_report_tilt_ok_and_without_imu(tmp_path, capsys):
    cfg = tmp_path / "nav2_quad.yaml"
    cfg.write_text("cloud_to_scan:\n  ros__parameters:\n    floor_slope_x: 0.1035\n")
    t = np.arange(0, 10, 0.005)
    imu = np.column_stack([t, np.tile(_gravity_for(5.5, 0.1), (len(t), 1)), np.zeros((len(t), 3))])
    assert fit.report_tilt(imu, cfg) is False
    assert "levelling OK" in capsys.readouterr().out
    assert fit.report_tilt(np.zeros((0, 7)), cfg) is False
    assert "tilt not measured" in capsys.readouterr().out


# ---- the whole report, with read_bag replaced ----------------------------------------

def test_main_passes_and_prints_paste_ready_lines(monkeypatch, capsys):
    foot, lio = _odometries(_body_path(), noise=0.002)
    t = np.arange(foot[0, 0], foot[-1, 0], 0.005)
    imu = np.column_stack([t, np.tile(_gravity_for(5.9, 0.0), (len(t), 1)), np.zeros((len(t), 3))])
    monkeypatch.setattr(fit, "read_bag", lambda path: (foot, lio, imu))
    assert fit.main(["bag"]) == 0
    out = capsys.readouterr().out
    assert "=== RESULT: PASS ===" in out
    x = re.search(r"^NAV_LIDAR_X=(-?[0-9]*\.?[0-9]+)$", out, re.M)
    y = re.search(r"^NAV_LIDAR_Y=(-?[0-9]*\.?[0-9]+)$", out, re.M)
    assert x and y      # the exact form nav_service.sh accepts
    assert float(x.group(1)) == pytest.approx(0.234, abs=0.005)
    assert float(y.group(1)) == pytest.approx(0.015, abs=0.005)
    assert "levelling OK" in out


def test_main_fails_without_turns(monkeypatch, capsys):
    foot, lio = _odometries(_body_path(turns=False))
    monkeypatch.setattr(fit, "read_bag", lambda path: (foot, lio, np.zeros((0, 7))))
    assert fit.main(["bag"]) == 1
    out = capsys.readouterr().out
    assert "=== RESULT: FAIL ===" in out and "NAV_LIDAR_X=" not in out


def test_main_fails_without_foot_odometry(monkeypatch, capsys):
    _foot, lio = _odometries(_body_path())
    monkeypatch.setattr(fit, "read_bag", lambda path: (np.zeros((0, 4)), lio, np.zeros((0, 7))))
    assert fit.main(["bag"]) == 1
    assert "/foot_odom/data" in capsys.readouterr().out


# ---- scripts/calibrate_lidar_mount.sh ---------------------------------------------

def _bash_path(p: Path) -> str:
    s = p.as_posix()
    if re.match(r"^[A-Za-z]:/", s) and os.name == "nt":
        return "/" + s[0].lower() + s[2:]
    return s


def _code(path: Path) -> str:
    return "\n".join(line for line in path.read_text(encoding="utf-8").splitlines()
                     if not line.lstrip().startswith("#"))


@pytest.mark.skipif(BASH is None, reason="no bash")
def test_script_parses():
    r = subprocess.run([BASH, "-n", SCRIPT.as_posix()], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr


def test_script_is_lf_and_never_kills_by_pattern():
    raw = SCRIPT.read_bytes()
    assert b"\r\n" not in raw
    assert raw.startswith(b"#!/usr/bin/env bash\n")
    code = _code(SCRIPT)
    assert not re.search(r"pkill\s+(-\w+\s+)*-\w*f", code)
    # every pkill is by exact process name
    for line in re.findall(r"pkill[^\n]*", code):
        assert " -x " in f" {line} ", line


def test_script_records_what_the_fit_reads_and_runs_the_fit():
    code = _code(SCRIPT)
    topics = re.search(r"^TOPICS=\(([^)]*)\)", code, re.M).group(1).split()
    assert set(topics) == {"/Odometry", "/foot_odom/data", "/livox/imu"}
    rec = re.search(r"ros2 bag record[^\n]*", code).group(0)
    assert '"${TOPICS[@]}"' in rec
    assert "-s mcap" in rec                       # read_bag opens mcap
    assert "fit_lidar_offset.py" in code
    assert "msg_MID360s_launch.py" in code        # CustomMsg: what FAST-LIO2 reads
    assert "fastlio_mapping" in code


def test_script_bounds_every_foreground_ros2_query():
    code = _code(SCRIPT)
    for line in code.splitlines():
        if re.search(r"\bros2\s+(topic|node|service|param)\b", line):
            assert "timeout" in line, line


@pytest.fixture
def stubs(tmp_path):
    """systemctl / pgrep stubs driven by env; ros2, python3 and setsid record
    being called so a test can assert nothing was started."""
    d = tmp_path / "stubs"
    d.mkdir()
    (d / "systemctl").write_bytes(
        b'#!/usr/bin/env bash\n'
        b'[ "$1" = is-active ] && [ "${STUB_NAV_ACTIVE:-no}" = yes ] && exit 0\nexit 3\n')
    (d / "pgrep").write_bytes(
        b'#!/usr/bin/env bash\n'
        b'for a in "$@"; do case " ${STUB_RUNNING:-} " in *" $a "*) echo 4242; exit 0;; esac; done\n'
        b'exit 1\n')
    for name in ("ros2", "python3", "setsid", "timedatectl"):
        (d / name).write_bytes(b'#!/usr/bin/env bash\necho "$(basename "$0") $*" >>"$STUB_LOG"; exit 1\n')
    for p in d.iterdir():
        p.chmod(0o755)
    return d


def _run(tmp_path, stubs, *args, **env_over):
    log = tmp_path / "stub.log"
    env = dict(os.environ, HOME=_bash_path(tmp_path), STUB_LOG=_bash_path(log), **env_over)
    cmd = f'export PATH="{_bash_path(stubs)}:$PATH"; exec bash "{SCRIPT.as_posix()}" "$@"'
    r = subprocess.run([BASH, "-c", cmd, "x", *args], capture_output=True, text=True,
                       env=env, timeout=60, stdin=subprocess.DEVNULL)
    calls = log.read_text().splitlines() if log.exists() else []
    started = [c for c in calls if c.split()[0] in ("ros2", "python3", "setsid")]
    return r, started


@pytest.mark.skipif(BASH is None, reason="no bash")
def test_refuses_while_the_nav_service_runs(tmp_path, stubs):
    r, started = _run(tmp_path, stubs, STUB_NAV_ACTIVE="yes")
    assert r.returncode == 1
    assert "roverhub-nav.service" in r.stderr
    assert "sudo systemctl stop roverhub-nav.service" in r.stderr
    assert started == []


@pytest.mark.skipif(BASH is None, reason="no bash")
@pytest.mark.parametrize("running, hint", [
    ("livox_ros_drive", "nav_down.sh"),
    ("fastlio_mapping", "/tmp/survey/stop.sh"),
    ("amcl", "nav_down.sh"),
])
def test_refuses_while_something_else_uses_the_lidar(tmp_path, stubs, running, hint):
    r, started = _run(tmp_path, stubs, STUB_RUNNING=running)
    assert r.returncode == 1
    assert hint in r.stderr
    assert started == []


@pytest.mark.skipif(BASH is None, reason="no bash")
@pytest.mark.parametrize("args", [["--drive-s", "abc"], ["--still-s", "-1"], ["--bogus"],
                                  ["--fit"], ["--window", "x"]])
def test_refuses_bad_arguments(tmp_path, stubs, args):
    r, started = _run(tmp_path, stubs, *args)
    assert r.returncode == 2
    assert "usage" in r.stderr
    assert started == []


@pytest.mark.skipif(BASH is None, reason="no bash")
def test_help(tmp_path, stubs):
    r, started = _run(tmp_path, stubs, "--help")
    assert r.returncode == 0 and "calibrate_lidar_mount.sh" in r.stdout
    assert started == []


@pytest.mark.skipif(BASH is None, reason="no bash")
def test_fit_only_refuses_a_missing_bag(tmp_path, stubs):
    r, started = _run(tmp_path, stubs, "--fit", _bash_path(tmp_path / "nope"))
    assert r.returncode == 2 and "no bag" in r.stderr
    assert started == []
