"""replay.py's bag readers and take builders: a survey bag (bagkit's synthetic
ones) read into the "original" take, and a hand-run replay bag imported as a
"manual-..." take. The maths under them is test_replay_maths.py's."""
from __future__ import annotations

import json
import math
import os
import re

import numpy as np
import pytest
from bagkit import (
    GRAVITY,
    SCAN_NS,
    T0_NS,
    Survey,
    make_survey,
    odometry_cdr,
    room_walls,
    write_mcap,
    write_replay_bag,
)

from survey_pipeline.replay import (
    import_take,
    lidar_stamps,
    original_take,
    read_gravity,
    read_track,
    take_slug,
)

# shared.schemas.survey_replay, copied (survey_pipeline must not import
# `shared`); the backend validates the uploaded files against the real ones.
REPLAY_TAKE_FIELDS = [
    "take_id", "survey_id", "source", "label", "preset", "window_start_s",
    "window_duration_s", "rate", "status", "progress", "error", "poses",
    "scans_in_window", "kept_up", "first_bad_s", "late_segments", "take_m", "legs_m",
    "has_legs", "fit", "fit_residual_m", "created_at", "warnings",
]
TAKE_SEGMENT_FIELDS = [
    "start_s", "end_s", "legs_m", "take_m", "ratio", "heading_diff_deg", "z_range_m",
    "max_step_m", "late_p50_s", "late_p95_s", "verdict", "late",
]
TAKE_ID_RE = re.compile(r"^(original|rerun-[0-9]{8}T[0-9]{6}Z|manual-[a-z0-9-]{1,40})\Z")


def now():
    return "T"


# --------------------------------------------------------------------------
# the brief's tests
# --------------------------------------------------------------------------

def test_original_take_from_a_good_survey(tmp_path):
    d, _ = make_survey(tmp_path, n=400, people=False, rays=500)
    files = original_take(d, "srv-test", now=now)
    assert files.take["kept_up"] is True and files.take["first_bad_s"] is None and files.take["has_legs"]
    assert {s["verdict"] for s in files.segments} <= {"good", "standing"}
    assert (d / "pipeline/replay/original/paths.json").is_file()


def test_original_take_catches_a_runaway(tmp_path):
    d, _ = make_survey(tmp_path, n=400, people=False, rays=500, runaway_from=250)
    assert original_take(d, "srv-test", now=now).take["first_bad_s"] == 20.0


def test_take_without_legs(tmp_path):                  # Review Focus 1
    d, _ = make_survey(tmp_path, n=200, people=False, rays=500, legs=False)
    t = original_take(d, "srv-test", now=now)
    assert t.take["has_legs"] is False and {s["verdict"] for s in t.segments} == {"no_data"}
    assert t.paths["legs"] == []
    assert t.take["first_bad_s"] is None and t.take["legs_m"] == 0.0


def test_legs_use_receive_time(tmp_path):              # Review Focus 3
    # bagkit's legs carry header stamps ~1.79e9 s off the Jetson clock, log_time on it
    d, _ = make_survey(tmp_path, n=200, people=False, rays=500)
    t = original_take(d, "srv-test", now=now)
    assert t.paths["take"][0][0] == 0.0 and abs(t.paths["legs"][0][0]) < 0.2
    assert {s["verdict"] for s in t.segments} <= {"good", "standing"}


def test_original_take_is_levelled(tmp_path):
    d, _ = make_survey(tmp_path, n=200, people=False, rays=500, pitch_deg=5.0)
    zs = [p[3] for p in original_take(d, "srv-test", now=now).paths["take"]]
    assert max(zs) - min(zs) < 0.05                    # a flat walk stays flat once levelled


def test_import_a_windowed_replay(tmp_path):
    d, survey = make_survey(tmp_path, n=400, people=False, rays=500)
    rep = write_replay_bag(tmp_path / "rp_A", survey, first=100, last=300, frame_yaw_deg=40)
    t = import_take(d, "srv-test", rep, label="A stock", preset="stock", window_start_s=10.0,
                    window_duration_s=20.0, rate=0.8, now=now)
    assert t.take["take_id"] == "manual-a-stock" and t.take["fit"] == "original"
    assert t.take["fit_residual_m"] < 0.05 and t.take["kept_up"] is True
    assert t.paths["take"][0][0] == pytest.approx(10.0, abs=0.15)  # on the original's time axis


# --------------------------------------------------------------------------
# more on the builders
# --------------------------------------------------------------------------

def test_import_lands_on_the_original_path(tmp_path):
    d, survey = make_survey(tmp_path, n=400, people=False, rays=500)
    original = original_take(d, "srv-test", now=now)
    rep = write_replay_bag(tmp_path / "rp_A", survey, first=100, last=300, frame_yaw_deg=40)
    t = import_take(d, "srv-test", rep, label="A stock", preset="stock", window_start_s=10.0,
                    window_duration_s=20.0, rate=0.8, now=now)
    by_t = {round(row[0], 1): row for row in original.paths["take"]}
    for row in t.paths["take"]:
        ref = by_t[round(row[0], 1)]
        assert np.allclose(row[1:4], ref[1:4], atol=0.01)
        assert math.isclose(row[4], ref[4], abs_tol=0.01)
    assert t.take["source"] == "manual" and t.take["rate"] == 0.8 and t.take["preset"] == "stock"
    assert t.take["window_start_s"] == 10.0 and t.take["window_duration_s"] == 20.0
    assert t.take["poses"] == 201 and t.take["scans_in_window"] == 202
    # The segments are on the original's time axis too, judged against the same legs.
    assert t.segments[0]["start_s"] == pytest.approx(10.0, abs=0.01)
    assert {s["verdict"] for s in t.segments} <= {"good", "standing"}
    assert (d / "pipeline/replay/manual-a-stock/segments.json").is_file()


def test_import_falls_back_to_the_legs_where_the_original_drifted(tmp_path):
    d, survey = make_survey(tmp_path, n=400, people=False, rays=500, runaway_from=50)
    rep = write_replay_bag(tmp_path / "rp_E", survey, first=100, last=300, frame_yaw_deg=40)
    t = import_take(d, "srv-test", rep, label="E", preset="stock", window_start_s=10.0,
                    window_duration_s=20.0, rate=1.0, now=now)
    assert t.take["fit"] == "legs"
    # The re-run does not run away: judged against the same legs it is good.
    assert t.take["first_bad_s"] is None


def _stand_then_walk(tmp_path, stand_scans=350, walk_m=5.0, walk_scans=100):
    """A survey whose robot stands for stand_scans, then walks walk_m along x."""
    still = np.tile([[3.0, 3.0]], (stand_scans, 1))
    walk = np.column_stack([np.linspace(3.0, 3.0 + walk_m, walk_scans), np.full(walk_scans, 3.0)])
    survey = Survey(room_walls(), np.vstack([still, walk]), rays=200)
    return survey.write(tmp_path / "srv-still-start"), survey


def test_import_that_starts_standing_still_gets_its_heading(tmp_path):   # ruling R10
    # The robot stands 35 s, then walks: a 30 s placement window would see no
    # movement, leave the yaw undetermined and still report a perfect residual.
    d, survey = _stand_then_walk(tmp_path)
    original = original_take(d, "srv-still-start", now=now)
    rep = write_replay_bag(tmp_path / "rp", survey, first=0, last=449, frame_yaw_deg=40)
    t = import_take(d, "srv-still-start", rep, label="still", preset=None, window_start_s=0.0,
                    window_duration_s=None, rate=None, now=now)
    assert t.take["fit"] == "original" and t.take["fit_residual_m"] < 0.05
    by_t = {round(row[0], 1): row for row in original.paths["take"]}
    for row in t.paths["take"]:
        ref = by_t[round(row[0], 1)]
        assert math.hypot(row[1] - ref[1], row[2] - ref[2]) < 0.1
        assert abs(math.remainder(row[4] - ref[4], math.tau)) < 0.02
    assert not any("could not be determined" in w for w in t.take["warnings"])


def test_import_that_never_moves_warns_its_heading_is_unknown(tmp_path):  # ruling R10
    d, survey = _stand_then_walk(tmp_path, stand_scans=150, walk_m=0.2, walk_scans=10)
    rep = write_replay_bag(tmp_path / "rp", survey, first=0, last=159, frame_yaw_deg=40)
    t = import_take(d, "srv-still-start", rep, label="still", preset=None, window_start_s=0.0,
                    window_duration_s=None, rate=None, now=now)
    assert any("heading could not be determined" in w for w in t.take["warnings"])


def test_original_take_without_an_imu_is_unlevelled_with_a_warning(tmp_path):
    d, _ = make_survey(tmp_path, n=200, people=False, rays=500, pitch_deg=5.0, imu=False)
    t = original_take(d, "srv-test", now=now)
    assert any("not levelled" in w for w in t.take["warnings"])
    zs = [p[3] for p in t.paths["take"]]
    assert max(zs) - min(zs) > 0.5                     # 10 m at 5 deg: still tilted


def test_warns_when_the_legs_never_walk_in_the_fit_window(tmp_path):     # controller item 3
    still = np.tile([[3.0, 3.0]], (120, 1))
    survey = Survey(room_walls(), still, rays=300)
    d = survey.write(tmp_path / "srv-still")
    t = original_take(d, "srv-still", now=now)
    assert any("heading" in w and "fit" in w for w in t.take["warnings"])
    assert {s["verdict"] for s in t.segments} == {"standing"}


def test_a_nan_pose_never_reaches_a_written_file(tmp_path):              # controller item 2
    d, survey = make_survey(tmp_path, n=200, people=False, rays=500)
    messages = survey.messages()
    stamp = T0_NS + 50 * SCAN_NS + SCAN_NS // 2
    quat = survey.poses[0][2]
    messages.append(("/Odometry", "nav_msgs/msg/Odometry", stamp + 1,
                     odometry_cdr(stamp, (float("nan"), 0.0, 0.0), quat)))
    messages.append(("/Odometry", "nav_msgs/msg/Odometry", stamp + 2,
                     odometry_cdr(stamp + 1, (0.0, float("inf"), 0.0), quat)))
    messages.append(("/foot_odom/data", "nav_msgs/msg/Odometry", stamp + 3,
                     odometry_cdr(stamp, (0.0, 0.0, float("nan")), quat)))
    # One pose recorded out of order: the reader sorts by stamp.
    odometry = [i for i, m in enumerate(messages) if m[0] == "/Odometry"]
    a, b = odometry[10], odometry[11]
    messages[a], messages[b] = messages[b], messages[a]
    write_mcap(d / "bag" / "bag_0.mcap", messages)

    track = read_track(d / "bag" / "bag_0.mcap", "/Odometry")
    assert len(track) == 200 and np.all(np.diff(track.stamp_ns) > 0)
    assert np.isfinite(track.pos).all() and np.isfinite(track.yaw).all()

    t = original_take(d, "srv-test", now=now)
    assert t.take["poses"] == 200
    def refuse(constant):
        pytest.fail("a written file holds {}".format(constant))

    for name in ("take.json", "paths.json", "segments.json"):
        text = (d / "pipeline/replay/original" / name).read_text(encoding="utf-8")
        json.loads(text, parse_constant=refuse)


def test_written_files_carry_every_field(tmp_path):                      # controller item 4
    d, survey = make_survey(tmp_path, n=300, people=False, rays=500)
    original_take(d, "srv-test", now=now)
    rep = write_replay_bag(tmp_path / "rp_E", survey, first=0, last=299)
    import_take(d, "srv-test", rep, label="E · stock 1×", preset=None, window_start_s=0.0,
                window_duration_s=None, rate=None, now=now)
    takes = sorted((d / "pipeline/replay").glob("*/take.json"))
    assert [p.parent.name for p in takes] == ["manual-e-stock-1", "original"]
    for path in takes:
        take = json.loads(path.read_text(encoding="utf-8"))
        assert sorted(take) == sorted(REPLAY_TAKE_FIELDS)
        assert TAKE_ID_RE.match(take["take_id"]) and take["take_id"] == path.parent.name
        assert take["survey_id"] == "srv-test" and take["created_at"] == "T"
        assert take["status"] == "done" and 1 <= len(take["label"]) <= 80
        segments = json.loads((path.parent / "segments.json").read_text(encoding="utf-8"))
        assert segments and all(sorted(s) == sorted(TAKE_SEGMENT_FIELDS) for s in segments)
        paths = json.loads((path.parent / "paths.json").read_text(encoding="utf-8"))
        # TakePaths' fields, plus the clock facts the store keeps as sent
        # (path_t0_bag_s; a tail window's kind and bag-clock window).
        assert {"legs", "take", "take_id"} <= set(paths) and paths["take_id"] == take["take_id"]
        assert set(paths) - {"legs", "take", "take_id"} <= {
            "path_t0_bag_s", "kind", "window_start_bag_s", "window_end_bag_s"}
        assert isinstance(paths["path_t0_bag_s"], float) and paths["path_t0_bag_s"] >= 0.0
        for row in paths["take"] + paths["legs"]:
            assert len(row) == 5 and all(math.isfinite(v) for v in row)
            assert all(round(v, 3) == v for v in row)
        assert len(paths["take"]) <= take["poses"]
        assert take["late_segments"] == sum(s["late"] for s in segments)


def test_fewer_than_two_poses_is_a_plain_error(tmp_path):
    d, survey = make_survey(tmp_path, n=60, people=False, rays=300)
    messages = [m for m in survey.messages() if m[0] != "/Odometry"]
    messages.append(survey.messages()[1])                          # one pose only
    write_mcap(d / "bag" / "bag_0.mcap", sorted(messages, key=lambda m: m[2]))
    with pytest.raises(ValueError, match="fewer than 2"):
        original_take(d, "srv-test", now=now)
    empty = tmp_path / "rp_empty"
    empty.mkdir()
    write_mcap(empty / "rp_empty_0.mcap", [m for m in survey.messages() if m[0] == "/livox/imu"])
    d2, _ = make_survey(tmp_path / "b", n=60, people=False, rays=300)
    with pytest.raises(ValueError, match="fewer than 2"):
        import_take(d2, "srv-test", empty, label="x", preset=None, window_start_s=0.0,
                    window_duration_s=None, rate=None, now=now)


def test_import_checks_its_metadata(tmp_path):
    d, survey = make_survey(tmp_path, n=60, people=False, rays=300)
    rep = write_replay_bag(tmp_path / "rp", survey, first=0, last=59)
    kw = dict(preset=None, window_start_s=0.0, window_duration_s=None, rate=None, now=now)
    with pytest.raises(ValueError, match="label"):
        import_take(d, "srv-test", rep, label="  ", **kw)
    with pytest.raises(ValueError, match="rate"):
        import_take(d, "srv-test", rep, label="x", **{**kw, "rate": 5.0})
    with pytest.raises(ValueError, match="window"):
        import_take(d, "srv-test", rep, label="x", **{**kw, "window_start_s": -1.0})


# --------------------------------------------------------------------------
# the readers
# --------------------------------------------------------------------------

def test_take_slug_satisfies_the_take_id_rule():
    assert take_slug("A stock") == "a-stock"
    assert take_slug("E · stock 1×") == "e-stock-1"
    assert take_slug("E stock 1x") == "e-stock-1x"
    long = take_slug("Fine filters, niced, 0.8x rate, from 925 s for 290 s -- third try")
    assert len(long) <= 40 and not long.endswith("-") and not long.startswith("-")
    for label in ("A stock", "  --Trailing--  ", "x" * 80, long):
        assert TAKE_ID_RE.match("manual-" + take_slug(label))
    with pytest.raises(ValueError):
        take_slug("· ×")


def test_read_track_and_gravity(tmp_path):
    d, survey = make_survey(tmp_path, n=60, people=False, rays=300, pitch_deg=5.0)
    bag = d / "bag" / "bag_0.mcap"
    assert read_track(bag, "/no/such/topic") is None
    odometry = read_track(bag, "/Odometry")
    assert len(odometry) == 60 and odometry.stamp_ns[0] == T0_NS
    legs = read_track(bag, "/foot_odom/data")
    assert len(legs) == 119 and legs.stamp_ns[0] == T0_NS + 2_000_000   # by receive time
    g = read_gravity(bag)
    assert np.allclose(g, survey.P @ np.array([0.0, 0.0, GRAVITY]))
    assert read_gravity(bag, start_ns=T0_NS + 3600 * 10**9) is None     # nothing in that window
    d2, _ = make_survey(tmp_path / "b", n=30, people=False, rays=300, imu=False)
    assert read_gravity(d2 / "bag" / "bag_0.mcap") is None


def test_lidar_stamps_are_cached(tmp_path):
    d, _ = make_survey(tmp_path, n=60, people=False, rays=300)
    bag = d / "bag" / "bag_0.mcap"
    cache = tmp_path / "cache" / "lidar_stamps.npy"
    stamps = lidar_stamps(bag, cache)
    assert np.array_equal(stamps, T0_NS + np.arange(60, dtype=np.int64) * SCAN_NS)
    assert cache.is_file()
    np.save(cache, np.array([1, 2, 3], dtype=np.int64))          # the cache is what is read...
    assert list(lidar_stamps(bag, cache)) == [1, 2, 3]
    later = cache.stat().st_mtime_ns + 10**9
    os.utime(bag, ns=(later, later))                             # ...until the bag is newer
    assert len(lidar_stamps(bag, cache)) == 60
    assert len(lidar_stamps(bag, None)) == 60


# --------------------------------------------------------------------------
# final review fixes
# --------------------------------------------------------------------------

def test_legs_that_never_overlap_the_take_are_not_legs(tmp_path):        # final review item 1
    # A runaway, with the legs logged an hour late: nothing can be judged, so
    # the take must not read as "no drift found" with legs present.
    d, _ = make_survey(tmp_path, n=400, people=False, rays=500, runaway_from=250,
                       leg_log_shift_ns=3600 * 10**9)
    t = original_take(d, "srv-test", now=now)
    assert {s["verdict"] for s in t.segments} == {"no_data"}
    assert t.take["first_bad_s"] is None
    assert t.take["has_legs"] is False
    assert any("does not overlap" in w for w in t.take["warnings"])


def test_an_import_whose_legs_never_overlap_has_no_legs(tmp_path):       # final review item 1
    d, survey = make_survey(tmp_path, n=400, people=False, rays=500,
                            leg_log_shift_ns=3600 * 10**9)
    rep = write_replay_bag(tmp_path / "rp_A", survey, first=100, last=300)
    t = import_take(d, "srv-test", rep, label="A", preset=None, window_start_s=10.0,
                    window_duration_s=None, rate=None, now=now)
    assert {s["verdict"] for s in t.segments} == {"no_data"}
    assert t.take["has_legs"] is False


def test_an_unlevelled_take_is_not_judged_on_its_tilt(tmp_path):         # final review item 6
    d, _ = make_survey(tmp_path, n=200, people=False, rays=500, pitch_deg=5.0, imu=False)
    t = original_take(d, "srv-test", now=now)
    assert any("not levelled" in w for w in t.take["warnings"])
    assert max(s["z_range_m"] for s in t.segments) > 0.5      # tilted, as the test above shows
    assert "bad" not in {s["verdict"] for s in t.segments}
    assert t.take["first_bad_s"] is None
