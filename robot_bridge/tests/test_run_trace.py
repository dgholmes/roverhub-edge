"""RunTracer writes every mission run's trace to disk as the run goes, uploads
it when the run ends (later if the cloud is down, and after a restart), and
can never raise into nav, the executor or main (spec 2026-11-27 section 1)."""
import asyncio
import csv
import json
import logging
import urllib.error
from datetime import datetime, timezone

import pytest
from joy_trim import ClosedLoop
from nav_link import BodyVelocity, CmdVel, ControllerReport, NavPathSample, PoseSample
from run_trace import ABANDONED_MARKER, KEEP_UPLOADED_RUNS, MIN_FREE_BYTES, UPLOADED_MARKER, RunTracer
from test_nav_supervisor import rig  # noqa: F401 -- the fixture
from walk_score import WalkScore

from shared.schemas.run_trace import TRACE_COLUMNS, TraceLeg, TraceMeta, TracePlan
from shared.schemas.runs import RunEvent

WALL = datetime(2026, 11, 27, 10, 36, 0, tzinfo=timezone.utc)


class Clock:
    def __init__(self, t=100.0):
        self.t = t

    def __call__(self):
        return self.t


class FakeLink:
    def __init__(self, clock):
        self._clock = clock
        self.last_pose = None
        self.last_cmd_vel = None
        self.last_odom_v = None
        self.last_controller = None
        self.goal_seq = 0
        self.goal_state = None
        self.last_nav_path = None

    def body_velocity(self, now=None):
        return self.last_odom_v


class FakeSup:
    cmd_vel_stale_s = 0.3

    def __init__(self):
        self.last_sent = None
        self.on_walk_score = None


class FakeJoy:
    def __init__(self):
        self.forward_dropped_total = 0


class FakeConfig:
    robot_id = "rover-jetson"
    site_id = "pictlab"
    nav_map_id = "map-1"
    run_trace_hz = 5.0
    bridge_state_dir = ""


class Uploads:
    def __init__(self, fail=None):
        self.calls = []
        self.fail = fail  # callable(rel) -> exception or None

    def __call__(self, run_id, rel, path):
        self.calls.append((run_id, rel, path.read_bytes()))
        if self.fail is not None:
            exc = self.fail(rel)
            if exc is not None:
                raise exc


def http_error(code):
    return urllib.error.HTTPError("http://cloud/x", code, "nope", {}, None)


def event(kind, run_id="run-1", at="2026-11-27T10:36:00Z", seq=0):
    return RunEvent(run_id=run_id, seq=seq, at=at, kind=kind)


def make(tmp_path, uploads=None, link=True, video=None, free=10 * MIN_FREE_BYTES):
    clock = Clock()
    lk = FakeLink(clock) if link else None
    sup = FakeSup() if link else None
    joy = FakeJoy()
    state = {"value": ("AUTO_MISSION", "mission:run-1", False)}
    tracer = RunTracer(FakeConfig(), lk, sup, joy, lambda: state["value"], uploads or Uploads(), clock,
                       runs_dir=tmp_path / "runs", video=video, boot_id="boot-1",
                       wall_clock=lambda: WALL, free_bytes=lambda p: free)
    return tracer, clock, lk, sup, joy, state


def rows(tmp_path, run_id="run-1"):
    with open(tmp_path / "runs" / run_id / "samples.csv", encoding="utf-8") as fh:
        return list(csv.reader(fh))


def meta(tmp_path, run_id="run-1"):
    return TraceMeta.model_validate_json((tmp_path / "runs" / run_id / "meta.json").read_text())


# --- the trace ---------------------------------------------------------------


def test_a_run_writes_rows_with_the_contract_columns(tmp_path):
    tracer, clock, link, sup, joy, _ = make(tmp_path)
    tracer.on_event(event("run_started"))
    clock.t += 0.2
    link.last_pose = PoseSample(1.5, -2.25, 0.5, 0.012, 0.01, captured_at=clock.t)
    link.last_cmd_vel = CmdVel(0.4, 0.0, 0.1, captured_at=clock.t)
    link.last_odom_v = BodyVelocity(0.38, 0.01, 0.09, age_s=0.05)
    link.last_controller = ControllerReport("FollowPath", True, None, captured_at=clock.t)
    link.goal_seq, link.goal_state = 3, "accepted"
    sup.last_sent = (0.3, 0.0, 0.075)
    tracer.sample()
    tracer.on_event(event("run_ended", at="2026-11-27T10:40:00Z", seq=1))
    header, row = rows(tmp_path)
    assert tuple(header) == TRACE_COLUMNS
    got = dict(zip(header, row, strict=True))
    assert got["t"] == "0.20"
    assert got["at"] == "2026-11-27T10:36:00Z"
    assert (got["x"], got["y"], got["yaw"]) == ("1.500", "-2.250", "0.500")
    assert got["cov_xy"] == "0.01200"
    assert (got["ask_vx"], got["ask_wz"]) == ("0.400", "0.100")
    assert (got["sent_vx"], got["sent_wz"]) == ("0.300", "0.075")
    assert got["meas_vx"] == "0.380"
    assert got["controller"] == "FollowPath"
    assert (got["goal_id"], got["goal_state"]) == ("3", "accepted")
    assert (got["state"], got["control_owner"], got["estop"]) == ("AUTO_MISSION", "mission:run-1", "0")
    m = meta(tmp_path)
    assert (m.run_id, m.robot_id, m.site_id, m.map_id, m.bridge_boot_id) == (
        "run-1", "rover-jetson", "pictlab", "map-1", "boot-1")
    assert (m.started_at, m.ended_at, m.samples, m.cut_short) == (
        "2026-11-27T10:36:00Z", "2026-11-27T10:40:00Z", 1, False)


def test_missing_or_stale_inputs_are_blank_never_zero(tmp_path):
    tracer, clock, link, sup, joy, _ = make(tmp_path)
    tracer.on_event(event("run_started"))
    tracer.sample()                                   # nothing known yet
    link.last_pose = PoseSample(1.0, 1.0, 0.0, 0.01, 0.01, captured_at=clock.t)
    link.last_cmd_vel = CmdVel(0.4, 0.0, 0.0, captured_at=clock.t)
    link.last_odom_v = BodyVelocity(0.4, 0.0, 0.0, age_s=5.0)  # old odometry
    clock.t += 3.5                                    # pose and ask both stale now
    tracer.sample()
    tracer.on_event(event("run_ended", seq=1))
    _, first, second = rows(tmp_path)
    for r in (first, second):
        got = dict(zip(TRACE_COLUMNS, r, strict=True))
        for col in ("x", "y", "yaw", "cov_xy", "ask_vx", "sent_vx", "meas_vx", "controller"):
            assert got[col] == "", col
    assert dict(zip(TRACE_COLUMNS, first, strict=True))["goal_id"] == "0"


def test_a_run_with_no_nav_still_records_state(tmp_path):
    tracer, clock, *_ = make(tmp_path, link=False)
    tracer.on_event(event("run_started"))
    tracer.sample()
    tracer.on_event(event("run_ended", seq=1))
    _, row = rows(tmp_path)
    got = dict(zip(TRACE_COLUMNS, row, strict=True))
    assert got["state"] == "AUTO_MISSION" and got["x"] == "" and got["goal_id"] == "0"


def test_estop_and_dropped_forward_asks_per_row(tmp_path):
    tracer, clock, link, sup, joy, state = make(tmp_path)
    joy.forward_dropped_total = 7                     # dropped before the run
    tracer.on_event(event("run_started"))
    tracer.sample()
    joy.forward_dropped_total = 10
    state["value"] = ("E_STOP", None, True)
    tracer.sample()
    tracer.sample()
    tracer.on_event(event("run_ended", seq=1))
    _, a, b, c = rows(tmp_path)
    col = TRACE_COLUMNS.index("fwd_dropped")
    assert (a[col], b[col], c[col]) == ("0", "3", "0")
    est = TRACE_COLUMNS.index("estop")
    assert (a[est], b[est]) == ("0", "1")
    assert b[TRACE_COLUMNS.index("control_owner")] == ""


def test_plans_are_written_only_when_they_change(tmp_path):
    tracer, clock, link, *_ = make(tmp_path)
    tracer.on_event(event("run_started"))

    def plan(points, failed=False, goal=1):
        return NavPathSample(goal=goal, t=0.0, points=tuple(points), length_m=None, planning_failed=failed)

    link.last_nav_path = plan([(0, 0), (1, 0)])
    tracer.sample()
    tracer.sample()                                    # same object
    link.last_nav_path = plan([(0, 0), (1, 0)])        # same content, new line
    tracer.sample()
    link.last_nav_path = plan([(0, 0), (1, 1)])
    clock.t += 0.4
    tracer.sample()
    link.last_nav_path = plan([(0, 0), (1, 1)], failed=True)
    tracer.sample()
    tracer.on_event(event("run_ended", seq=1))
    lines = (tmp_path / "runs" / "run-1" / "plans.jsonl").read_text().splitlines()
    plans = [TracePlan.model_validate_json(x) for x in lines]
    assert [(p.goal_id, p.failed, p.points[-1]) for p in plans] == [
        ("1", False, (1.0, 0.0)), ("1", False, (1.0, 1.0)), ("1", True, (1.0, 1.0))]
    assert plans[1].t == pytest.approx(0.4)


def test_legs_come_from_the_walk_score(tmp_path):
    tracer, clock, link, sup, *_ = make(tmp_path)
    assert sup.on_walk_score is not None
    tracer.on_event(event("run_started"))
    link.goal_seq, link.goal_state = 2, "succeeded"
    clock.t += 40.0
    score = WalkScore(duration_s=38.0, walked_m=5.9, first_plan_m=5.1, straight_m=4.6,
                      heading_deg_per_m=41.0, turn_in_place_s=12.0, plans=19, route_changes=3, tight_s=None)
    sup.on_walk_score(score)
    tracer.on_event(event("run_ended", seq=1))
    sup.on_walk_score(score)                             # after the run: not written
    (line,) = (tmp_path / "runs" / "run-1" / "legs.jsonl").read_text().splitlines()
    leg = TraceLeg.model_validate_json(line)
    assert (leg.t_start, leg.t_end, leg.goal_id, leg.outcome) == (2.0, 40.0, "2", "succeeded")
    assert (leg.walked_m, leg.heading_change_deg_per_m, leg.plans, leg.route_changes) == (5.9, 41.0, 19, 3)
    assert leg.line == score.line()


def test_the_log_takes_nav_and_mission_lines_only_during_the_run(tmp_path, caplog):
    tracer, clock, *_ = make(tmp_path)
    caplog.set_level(logging.INFO)
    nav = logging.getLogger("robot_bridge.nav_supervisor")
    other = logging.getLogger("robot_bridge.heartbeat")
    nav.info("before the run")
    tracer.on_event(event("run_started"))
    clock.t += 1.25
    nav.warning("nav stopped: %s", "no_progress")
    logging.getLogger("robot_bridge.mission_executor").info("step 2\nstarted")
    logging.getLogger("robot_bridge.joy_driver").info("joy closed loop, last nav goal: x")
    logging.getLogger("robot_bridge.nav_link").debug("debug is not kept")
    other.info("heartbeat is not kept")
    tracer.on_event(event("run_ended", seq=1))
    nav.info("after the run")
    lines = (tmp_path / "runs" / "run-1" / "log.txt").read_text(encoding="utf-8").splitlines()
    assert lines[0] == "1.25\tWARNING\trobot_bridge.nav_supervisor\tnav stopped: no_progress"
    assert lines[1].endswith("\trobot_bridge.mission_executor\tstep 2 | started")
    assert "joy closed loop" in lines[2]
    assert len(lines) == 3


def test_a_sampling_fault_is_logged_once_and_never_raised(tmp_path, caplog):
    class BrokenLink(FakeLink):
        @property
        def last_pose(self):
            raise RuntimeError("boom")

        @last_pose.setter
        def last_pose(self, value):
            pass

    tracer, clock, *_ = make(tmp_path)
    tracer._link = BrokenLink(clock)
    tracer.on_event(event("run_started"))
    with caplog.at_level(logging.ERROR, logger="robot_bridge.run_trace"):
        for _ in range(5):
            tracer.sample()
    faults = [r for r in caplog.records if "failed" in r.getMessage() and r.name == "robot_bridge.run_trace"]
    assert len(faults) == 1
    tracer.on_event(event("run_ended", seq=1))
    assert len(rows(tmp_path)) == 6                      # every row still written


def test_a_broken_event_never_raises(tmp_path):
    tracer, *_ = make(tmp_path)
    tracer.on_event(object())
    tracer.on_event(event("run_started", run_id="../escape"))
    assert tracer.active_run_id is None
    assert not (tmp_path / "escape").exists()


def test_rows_reach_the_disk_within_a_second(tmp_path):
    tracer, clock, *_ = make(tmp_path)
    tracer.on_event(event("run_started"))
    for _ in range(6):
        clock.t += 0.2
        tracer.sample()
    assert len(rows(tmp_path)) >= 6                      # header + rows, before the run ends
    tracer.on_event(event("run_ended", seq=1))


# --- finishing and uploading -------------------------------------------------


async def run_loop(tracer, until, timeout=3.0):
    stop = asyncio.Event()
    task = asyncio.create_task(tracer.run(stop))
    try:
        deadline = asyncio.get_running_loop().time() + timeout
        while not until():
            assert asyncio.get_running_loop().time() < deadline, "condition never became true"
            await asyncio.sleep(0.01)
    finally:
        stop.set()
        await asyncio.wait_for(task, 2.0)


async def test_run_ended_uploads_every_file_and_marks_it(tmp_path):
    uploads = Uploads()
    tracer, clock, *_ = make(tmp_path, uploads)
    tracer.on_event(event("run_started"))
    tracer.sample()
    tracer.on_event(event("run_ended", seq=1))
    folder = tmp_path / "runs" / "run-1"
    await run_loop(tracer, lambda: (folder / UPLOADED_MARKER).exists())
    rels = [rel for _, rel, _ in uploads.calls]
    assert rels == ["trace/samples.csv", "trace/plans.jsonl", "trace/legs.jsonl", "trace/log.txt",
                    "trace/meta.json"]
    assert all(run_id == "run-1" for run_id, _, _ in uploads.calls)
    assert tracer.pending_run_ids == []


@pytest.mark.parametrize("failure", [http_error(503), http_error(400), urllib.error.URLError("down"),
                                     TimeoutError("slow")])
async def test_uploads_retry_with_backoff_while_the_cloud_is_down(tmp_path, failure):
    state = {"down": True}
    uploads = Uploads(fail=lambda rel: failure if state["down"] else None)
    tracer, clock, *_ = make(tmp_path, uploads)
    tracer.on_event(event("run_started"))
    tracer.on_event(event("run_ended", seq=1))
    folder = tmp_path / "runs" / "run-1"
    await run_loop(tracer, lambda: len(uploads.calls) >= 1)
    assert not (folder / UPLOADED_MARKER).exists()
    assert tracer.pending_run_ids == ["run-1"]
    item = tracer._pending["run-1"]
    assert item.next_try > clock.t                       # backing off, not hammering
    calls = len(uploads.calls)
    await tracer.upload_due()
    assert len(uploads.calls) == calls                   # not due yet
    clock.t = item.next_try
    state["down"] = False
    await tracer.upload_due()
    assert (folder / UPLOADED_MARKER).exists()
    assert tracer.pending_run_ids == []


async def test_404_or_422_stops_uploading_and_keeps_the_files(tmp_path):
    uploads = Uploads(fail=lambda rel: http_error(404))
    tracer, clock, *_ = make(tmp_path, uploads)
    tracer.on_event(event("run_started"))
    tracer.on_event(event("run_ended", seq=1))
    folder = tmp_path / "runs" / "run-1"
    await run_loop(tracer, lambda: (folder / ABANDONED_MARKER).exists())
    assert len(uploads.calls) == 1
    assert tracer.pending_run_ids == []
    assert (folder / "samples.csv").exists()


async def test_nothing_uploads_while_a_run_is_being_recorded(tmp_path):
    uploads = Uploads()
    tracer, clock, *_ = make(tmp_path, uploads)
    tracer.on_event(event("run_started", run_id="old"))
    tracer.on_event(event("run_ended", run_id="old", seq=1))
    tracer.on_event(event("run_started", run_id="new"))
    stop = asyncio.Event()
    task = asyncio.create_task(tracer.run(stop))
    await asyncio.sleep(0.5)
    assert uploads.calls == []
    tracer.on_event(event("run_ended", run_id="new", seq=1))
    try:
        for _ in range(300):
            if (tmp_path / "runs" / "new" / UPLOADED_MARKER).exists():
                break
            await asyncio.sleep(0.01)
    finally:
        stop.set()
        await asyncio.wait_for(task, 2.0)
    assert (tmp_path / "runs" / "old" / UPLOADED_MARKER).exists()
    assert (tmp_path / "runs" / "new" / UPLOADED_MARKER).exists()


# --- restarts ----------------------------------------------------------------


async def test_a_restart_mid_run_is_finalised_cut_short_and_uploaded(tmp_path):
    # The first bridge: a run in progress, then the process goes.
    first, clock, *_ = make(tmp_path, Uploads(fail=lambda rel: http_error(503)))
    first.on_event(event("run_started"))
    for _ in range(3):
        clock.t += 0.4
        first.sample()
    first.flush()
    await first.close()
    assert meta(tmp_path).ended_at is None
    # An older run that ended but never reached the cloud, and one that did.
    done = tmp_path / "runs" / "done-run"
    done.mkdir()
    (done / UPLOADED_MARKER).write_text("x")
    # The next bridge.
    uploads = Uploads()
    second, *_ = make(tmp_path, uploads)
    await second.recover_pending()
    m = meta(tmp_path)
    assert m.cut_short is True and m.samples == 3
    assert second.pending_run_ids == ["run-1"]
    await second.upload_due()
    assert (tmp_path / "runs" / "run-1" / UPLOADED_MARKER).exists()
    assert {run_id for run_id, _, _ in uploads.calls} == {"run-1"}
    sent_meta = json.loads(next(body for _, rel, body in uploads.calls if rel == "trace/meta.json"))
    assert sent_meta["cut_short"] is True


async def test_a_finished_run_left_unsent_is_uploaded_unchanged(tmp_path):
    first, *_ = make(tmp_path, Uploads(fail=lambda rel: http_error(503)))
    first.on_event(event("run_started"))
    first.on_event(event("run_ended", at="2026-11-27T10:50:00Z", seq=1))
    second, *_ = make(tmp_path)
    await second.recover_pending()
    m = meta(tmp_path)
    assert m.cut_short is False and m.ended_at == "2026-11-27T10:50:00Z"
    assert second.pending_run_ids == ["run-1"]


# --- retention ---------------------------------------------------------------


def test_only_the_last_uploaded_runs_are_kept(tmp_path):
    import os
    tracer, *_ = make(tmp_path)
    runs = tmp_path / "runs"
    for i in range(KEEP_UPLOADED_RUNS + 5):
        folder = runs / f"r{i:02d}"
        folder.mkdir(parents=True)
        (folder / UPLOADED_MARKER).write_text("x")
        os.utime(folder / UPLOADED_MARKER, (1000 + i, 1000 + i))
    (runs / "waiting").mkdir()
    tracer.prune()
    left = sorted(p.name for p in runs.iterdir())
    assert "waiting" in left                              # never uploaded: kept
    assert [n for n in left if n.startswith("r")] == [f"r{i:02d}" for i in range(5, KEEP_UPLOADED_RUNS + 5)]


def test_unsent_runs_are_deleted_only_when_the_disk_is_nearly_full(tmp_path):
    import os
    free = {"bytes": MIN_FREE_BYTES - 1}
    tracer, *_ = make(tmp_path)
    tracer._free_bytes = lambda p: free["bytes"]
    runs = tmp_path / "runs"
    for i, name in enumerate(["oldest", "newer"]):
        (runs / name).mkdir(parents=True)
        os.utime(runs / name, (1000 + i, 1000 + i))

    def free_up(p):
        # Deleting one folder frees enough.
        return free["bytes"] if (runs / "oldest").exists() else MIN_FREE_BYTES * 2

    tracer._free_bytes = free_up
    tracer.prune()
    assert not (runs / "oldest").exists()
    assert (runs / "newer").exists()


# --- video -------------------------------------------------------------------


class FakeVideo:
    cameras = ("front",)

    def __init__(self):
        self.started = None
        self.first_byte = {}
        self.recording = False

    def start(self, run_dir, run_id):
        self.started = (run_dir, run_id)
        self.recording = True

    def started_at(self):
        return dict(self.first_byte)

    def stop(self):
        self.recording = False
        (self.started[0] / "video").mkdir(exist_ok=True)
        (self.started[0] / "video" / "run_front.mp4").write_bytes(b"mp4")
        return {"front": {"started_at": "2026-11-27T10:36:01Z", "note": None}}


async def test_run_video_starts_with_the_run_and_is_uploaded_after_the_trace(tmp_path):
    video = FakeVideo()
    uploads = Uploads()
    tracer, *_ = make(tmp_path, uploads, video=video)
    tracer.on_event(event("run_started"))
    assert video.started == (tmp_path / "runs" / "run-1", "run-1")
    video.first_byte = {"front": "2026-11-27T10:36:01Z"}
    tracer.sample()
    assert meta(tmp_path).video_started_at == {"front": "2026-11-27T10:36:01Z"}  # kept across a restart
    tracer.on_event(event("run_ended", seq=1))
    await run_loop(tracer, lambda: (tmp_path / "runs" / "run-1" / UPLOADED_MARKER).exists())
    assert uploads.calls[-1][1:] == ("video/run_front.mp4", b"mp4")


async def test_no_video_becomes_a_note(tmp_path):
    class NoVideo(FakeVideo):
        def stop(self):
            return {"front": {"started_at": None, "note": "could not open the front stream"}}

    uploads = Uploads()
    tracer, *_ = make(tmp_path, uploads, video=NoVideo())
    tracer.on_event(event("run_started"))
    tracer.on_event(event("run_ended", seq=1))
    await run_loop(tracer, lambda: (tmp_path / "runs" / "run-1" / UPLOADED_MARKER).exists())
    m = meta(tmp_path)
    assert m.video_started_at == {} and "front" in m.video_notes
    assert not any(rel.startswith("video/") for _, rel, _ in uploads.calls)


# --- the bridge's side of the contract ---------------------------------------


def test_walk_score_as_dict_has_the_trace_leg_numbers():
    score = WalkScore(duration_s=1.0, walked_m=2.0, first_plan_m=None, straight_m=1.5,
                      heading_deg_per_m=None, turn_in_place_s=0.5, plans=2, route_changes=0, tight_s=0.25)
    d = score.as_dict()
    leg = TraceLeg(t_start=0.0, t_end=1.0, **d)
    assert leg.tight_s == 0.25 and leg.straight_m == 1.5
    assert set(d) <= set(TraceLeg.model_fields)


def test_forward_dropped_total_survives_goals():
    loop = ClosedLoop()
    loop.sticks(0.01, 0.0, None, 0.05)
    loop.end_goal()
    loop.sticks(0.01, 0.0, None, 0.05)
    assert loop.forward_dropped_total == 2


async def test_supervisor_reports_what_it_sent_and_each_walk_score(rig):  # noqa: F811
    r = rig()
    scores = []
    r.sup.on_walk_score = scores.append
    r.sup.arm()
    r.state.mark_refreshed(r.clock())
    r.link.last_cmd_vel = CmdVel(0.3, 0.0, 0.1, captured_at=r.clock())
    await r.sup.tick()
    assert r.sup.last_sent == pytest.approx((0.3, 0.0, 0.1))
    r.sup.disarm()
    await r.sup.tick()                                     # the stop
    assert r.sup.last_sent is None
    assert len(scores) == 1 and isinstance(scores[0], WalkScore)
    assert r.sup.cmd_vel_stale_s == pytest.approx(0.3)


def test_run_trace_config(make_config, monkeypatch):
    from config import BridgeConfig
    assert make_config().run_trace is True
    assert make_config().run_video == ("front",)
    monkeypatch.setenv("RUN_TRACE", "off")
    monkeypatch.setenv("RUN_TRACE_HZ", "2")
    monkeypatch.setenv("RUN_VIDEO", "")
    cfg = BridgeConfig.from_env()
    assert (cfg.run_trace, cfg.run_trace_hz, cfg.run_video) == (False, 2.0, ())
    with pytest.raises(ValueError, match="RUN_TRACE_HZ"):
        make_config(run_trace_hz=0.0)


# --- main.py wiring ----------------------------------------------------------


class _Conn:
    def __init__(self):
        self.run_events = []

    def publish_run_event(self, event):
        self.run_events.append(event)


def test_the_reporter_hears_run_events_through_the_tracer_hook(make_config):
    import main
    conn, heard = _Conn(), []

    def broken(event):
        heard.append(event.kind)
        raise RuntimeError("tracer fault")

    reporter = main.make_reporter_factory(make_config(), conn, lambda: "2026-11-27T10:36:00Z",
                                          on_event=broken)("r1")
    reporter.emit("run_started")
    assert [e.kind for e in conn.run_events] == ["run_started"]   # the live publish still happened
    assert heard == ["run_started"]


def test_build_run_tracer_follows_the_settings(make_config):
    import main
    snap = lambda: (None, None, False)  # noqa: E731
    assert main.build_run_tracer(make_config(run_trace=False), None, None, None, snap, "b") is None
    dds = main.build_run_tracer(make_config(), None, None, None, snap, "b")
    assert isinstance(dds, RunTracer) and dds._video is None
    rtsp = main.build_run_tracer(make_config(video_source="rtsp"), None, None, None, snap, "b",
                                 which=lambda name: None)
    assert rtsp._video is not None and rtsp._video.cameras == ("front",)
    none = main.build_run_tracer(make_config(video_source="rtsp", run_video=()), None, None, None, snap, "b")
    assert none._video is None
