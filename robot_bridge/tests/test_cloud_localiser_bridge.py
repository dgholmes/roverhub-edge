"""The bridge's side of the 3D cloud localiser (2026-12-03), without ROS.

The relay child (nav_relay_process THE CLOUD LOCALISER): LocaliserWatch learns
which localiser runs from /cloud_localiser/status, CloudPlacer answers Set
position and the pre-walk check from the node's status, and main() wires them
(pinned by reading its source, as test_nav_relay_process does). The bridge:
NavLink's `localiser` lines, and NavLocalised's cloud rules.
"""
import asyncio
import inspect
import json
import threading
import time

import pytest

import nav_link
import nav_relay_process
from command_sender import LOCALISED_OUTCOMES, placement_result
from nav_link import CloudLocaliserStatus, CloudLocate, NavLink, PlacedPose
from nav_localised import NavLocalised
from nav_relay_process import (
    CLOUD_STATUS_STALE_S,
    CLOUD_TIMEOUT_REASON,
    OPERATOR_COV,
    CloudPlacer,
    LocaliserWatch,
    localiser_line,
    parse_cloud_status,
)


def status(state="localised", reason=None, locate=None, pose=(1.0, 2.0, 0.5), t=100.0, **extra):
    body = {"localiser": "cloud", "state": state, "reason": reason, "fit": 0.82, "dynamic_share": 0.1,
            "matched": 640, "pose": None if pose is None else {"x": pose[0], "y": pose[1], "yaw": pose[2]},
            "t": t, "locate": locate}
    body.update(extra)
    return body


def locate(seq, source="initialpose", accepted=True, reason=None, pose=(1.2, 2.1, 0.4)):
    return {"seq": seq, "source": source, "accepted": accepted, "reason": reason, "fit": 0.8,
            "rival_ratio": 0.6, "seconds": 1.7,
            "pose": None if pose is None else {"x": pose[0], "y": pose[1], "yaw": pose[2]},
            "hint": {"x": 1.0, "y": 2.0, "yaw": 0.5}, "t": 99.0}


def parsed(**kw):
    out = parse_cloud_status(json.dumps(status(**kw)))
    assert isinstance(out, dict), out
    return out


# ---- the status contract --------------------------------------------------------


def test_a_status_by_the_contract_parses_and_is_normalised():
    out = parsed(locate=locate(3))
    assert out["state"] == "localised" and out["pose"] == {"x": 1.0, "y": 2.0, "yaw": 0.5}
    assert out["fit"] == 0.82 and out["matched"] == 640 and out["t"] == 100.0
    assert out["locate"]["seq"] == 3 and out["locate"]["accepted"] is True
    assert out["locate"]["pose"] == {"x": 1.2, "y": 2.1, "yaw": 0.4}
    assert parsed(state="starting", reason="building_map", pose=None, fit=None)["pose"] is None


@pytest.mark.parametrize("bad", [
    "not json", "[]", json.dumps(status(localiser="amcl")), json.dumps(status(state="happy")),
    json.dumps(status(reason="sleepy")), json.dumps(status(fit="0.8")), json.dumps(status(t=None)),
    json.dumps(status(matched=-1)), json.dumps(status(matched=True)),
    json.dumps(status(pose=None) | {"pose": {"x": 1, "y": 2}}),
    json.dumps(status(locate=locate(1) | {"seq": -1})),
    json.dumps(status(locate=locate(1) | {"source": "operator"})),
    json.dumps(status(locate=locate(1) | {"accepted": 1})),
    json.dumps(status(locate=locate(1) | {"reason": "lost"})),
    json.dumps(status(locate=locate(1, pose=None))),  # accepted needs its pose
])
def test_a_status_off_the_contract_is_refused(bad):
    assert isinstance(parse_cloud_status(bad), str)


def test_every_reason_of_the_contract_is_known():
    for reason in ("no_pose", "building_map", "poor_fit", "ambiguous", "crowded", "lost", "no_scan",
                   "no_imu", "no_tf"):
        assert parsed(state="not_localised", reason=reason)["reason"] == reason
    for reason in ("poor_fit", "ambiguous", "no_scan", "crowded"):
        assert parsed(locate=locate(1, accepted=False, reason=reason, pose=None))["locate"]["reason"] == reason


# ---- which localiser runs -------------------------------------------------------


def test_no_publisher_and_no_status_is_amcl_said_once():
    watch = LocaliserWatch()
    assert watch.mode() is None
    assert watch.publishers(0, 1.0) == [localiser_line("amcl", None)]
    assert watch.publishers(0, 2.0) == []
    assert not watch.is_cloud()


def test_a_status_makes_it_cloud_and_every_status_is_forwarded():
    watch = LocaliserWatch()
    watch.publishers(0, 0.0)
    s = parsed()
    assert watch.add_status(s, 1.0) == [{"localiser": {"mode": "cloud", "status": s}}]
    assert watch.add_status(s, 2.0) == [{"localiser": {"mode": "cloud", "status": s}}]
    assert watch.is_cloud()
    # A publisher count that lags discovery does not undo a fresh status.
    assert watch.publishers(0, 2.5) == []
    assert watch.is_cloud()


def test_a_publisher_before_any_status_is_cloud_with_no_status():
    watch = LocaliserWatch()
    assert watch.publishers(1, 0.0) == [localiser_line("cloud", None)]
    assert watch.latest(0.0) == (None, None)


def test_a_node_that_goes_away_turns_it_back_to_amcl():
    watch = LocaliserWatch()
    watch.add_status(parsed(), 10.0)
    watch.publishers(1, 10.5)
    assert watch.publishers(0, 10.0 + CLOUD_STATUS_STALE_S - 0.1) == []
    assert watch.publishers(0, 10.0 + CLOUD_STATUS_STALE_S + 0.1) == [localiser_line("amcl", None)]
    assert watch.latest(20.0) == (None, None) and watch.locate_seq() == -1


def test_wait_locate_waits_for_a_newer_locate_from_set_position():
    watch = LocaliserWatch()
    watch.add_status(parsed(locate=locate(4)), 0.0)
    assert watch.locate_seq() == 4

    def later():
        time.sleep(0.05)
        watch.add_status(parsed(locate=locate(5, source="startup")), 0.1)  # not ours
        time.sleep(0.05)
        watch.add_status(parsed(locate=locate(6)), 0.2)

    threading.Thread(target=later, daemon=True).start()
    found = watch.wait_locate(4, "initialpose", 2.0)
    assert found is not None and found["seq"] == 6


def test_wait_locate_times_out_and_gives_up_when_the_node_goes():
    watch = LocaliserWatch()
    watch.add_status(parsed(locate=locate(4)), time.monotonic())
    start = time.monotonic()
    assert watch.wait_locate(4, "initialpose", 0.1) is None
    assert time.monotonic() - start >= 0.09
    watch.publishers(0, time.monotonic() + 60.0)  # stale, no publisher: amcl
    assert watch.wait_locate(4, "initialpose", 5.0) is None


# ---- Set position and the pre-walk check under the cloud localiser --------------


class Rig:
    def __init__(self, answer=None, believed=(1.0, 2.0, 0.5), wait_s=0.3, now=None):
        self.watch = LocaliserWatch()
        self.published = []
        self.lines = []
        self.answer = answer  # the status the "node" publishes after /initialpose
        self.believed = believed
        self.now = now
        self.placer = CloudPlacer(self.watch, self.publish, lambda: self.believed, self.lines.append,
                                  wait_s=wait_s, clock=(lambda: self.now) if now is not None else time.monotonic)

    def publish(self, pose, cov):
        self.published.append((pose, cov))
        if self.answer is not None:
            self.watch.add_status(self.answer, time.monotonic())


def test_set_position_publishes_the_operators_pose_and_answers_with_the_accepted_locate():
    rig = Rig(answer=parsed(locate=locate(1, pose=(1.3, 2.2, 0.45))))
    rig.watch.add_status(parsed(state="not_localised", reason="no_pose", pose=None), time.monotonic())
    rig.placer.place({"x": 1.0, "y": 2.0, "yaw": 0.5, "id": 7})
    assert rig.published == [((1.0, 2.0, 0.5), OPERATOR_COV)]
    assert rig.lines == [{"initial_pose_result": {
        "id": 7, "matched": True, "reason": None, "x": 1.3, "y": 2.2, "yaw": 0.45, "fit": 0.8, "scans": 0}}]


@pytest.mark.parametrize("reason", ["poor_fit", "ambiguous", "crowded", "no_scan"])
def test_a_refused_locate_is_unmatched_with_the_nodes_reason(reason):
    rig = Rig(answer=parsed(locate=locate(1, accepted=False, reason=reason, pose=None)))
    rig.placer.place({"x": 1.0, "y": 2.0, "yaw": 0.5, "id": 2})
    body = rig.lines[0]["initial_pose_result"]
    assert body["matched"] is False and body["reason"] == reason
    assert (body["x"], body["y"], body["yaw"]) == (1.0, 2.0, 0.5) and "published" not in body


def test_no_locate_in_time_answers_timeout():
    rig = Rig(answer=None, wait_s=0.05)
    rig.watch.add_status(parsed(), time.monotonic())
    rig.placer.place({"x": 1.0, "y": 2.0, "yaw": 0.5, "id": 3})
    body = rig.lines[0]["initial_pose_result"]
    assert body["matched"] is False and body["reason"] == CLOUD_TIMEOUT_REASON and "published" not in body


def test_a_startup_locate_does_not_answer_set_position():
    rig = Rig(answer=parsed(locate=locate(1, source="startup")), wait_s=0.05)
    rig.placer.place({"x": 1.0, "y": 2.0, "yaw": 0.5, "id": 3})
    assert rig.lines[0]["initial_pose_result"]["reason"] == CLOUD_TIMEOUT_REASON


@pytest.mark.parametrize("answer, published", [
    (None, False),                                                        # never answered
    (dict(locate=locate(1, accepted=False, reason="no_scan", pose=None)), False),  # nothing to match
    (dict(locate=locate(1, accepted=False, reason="poor_fit", pose=None)), True),
])
def test_a_restore_that_placed_nothing_says_so(answer, published):
    rig = Rig(answer=None if answer is None else parsed(**answer), wait_s=0.05)
    rig.placer.place({"x": 1.0, "y": 2.0, "yaw": 0.5, "id": 3, "restore": True})
    assert rig.lines[0]["initial_pose_result"].get("published", True) is published


def test_the_pre_walk_check_answers_from_the_status_and_publishes_nothing():
    rig = Rig(now=100.0)
    rig.watch.add_status(parsed(pose=(3.0, 4.0, 1.0)), 99.5)
    rig.placer.check({"id": 1})
    body = rig.lines[-1]["locate_result"]
    assert body["outcome"] == "ok" and (body["x"], body["y"], body["yaw"]) == (3.0, 4.0, 1.0)
    assert body["fit"] == 0.82 and rig.published == []


@pytest.mark.parametrize("state, reason, expected", [
    ("not_localised", "crowded", "crowded"),
    ("not_localised", "lost", "lost"),
    ("locating", None, "locating"),
    ("starting", "building_map", "building_map"),
])
def test_the_pre_walk_check_is_lost_while_the_node_is_not_localised(state, reason, expected):
    rig = Rig(now=100.0)
    rig.watch.add_status(parsed(state=state, reason=reason, pose=None), 99.5)
    rig.placer.check({"id": 1})
    body = rig.lines[-1]["locate_result"]
    assert body["outcome"] == "lost" and body["reason"] == expected and rig.published == []


def test_the_pre_walk_check_is_unavailable_without_a_fresh_status():
    rig = Rig(now=100.0)
    rig.placer.check({"id": 1})
    assert rig.lines[-1]["locate_result"]["reason"] == "no_status"
    rig.watch.add_status(parsed(), 100.0 - CLOUD_STATUS_STALE_S - 1.0)
    rig.placer.check({"id": 2})
    assert rig.lines[-1]["locate_result"]["outcome"] == "unavailable"
    assert rig.lines[-1]["locate_result"]["reason"] == "status_stale"


def test_a_localised_status_without_a_pose_falls_back_to_tf_or_is_unavailable():
    rig = Rig(now=100.0, believed=(5.0, 6.0, 0.0))
    rig.watch.add_status(parsed(pose=None), 100.0)
    rig.placer.check({"id": 1})
    assert rig.lines[-1]["locate_result"]["outcome"] == "ok" and rig.lines[-1]["locate_result"]["x"] == 5.0
    rig.believed = None
    rig.placer.check({"id": 2})
    assert rig.lines[-1]["locate_result"]["reason"] == "no_pose"


def test_the_cloud_answers_parse_on_the_bridge_side():
    rig = Rig(answer=parsed(locate=locate(1, accepted=False, reason="crowded", pose=None)), wait_s=0.05)
    rig.placer.place({"x": 1.0, "y": 2.0, "yaw": 0.5, "id": 1})
    rig.placer.place({"x": 1.0, "y": 2.0, "yaw": 0.5, "id": 2})  # no newer locate: timeout
    placed = [nav_link._placed_pose(line["initial_pose_result"]) for line in rig.lines]
    assert [p.reason for p in placed] == ["crowded", CLOUD_TIMEOUT_REASON]
    rig2 = Rig(now=1.0)
    rig2.watch.add_status(parsed(state="locating", pose=None), 1.0)
    rig2.placer.check({"id": 1})
    check = nav_link._localisation_check(rig2.lines[-1]["locate_result"])
    assert check is not None and check.outcome == "lost" and check.reason == "locating"


def test_placement_result_passes_the_cloud_reasons_through_and_stays_unlocalised():
    for reason in ("crowded", CLOUD_TIMEOUT_REASON):
        placed = PlacedPose(False, reason, 1.0, 2.0, 0.5, None)
        result = placement_result(1.0, 2.0, 28.6, placed)["locate"]
        assert result["outcome"] == "unconfirmed" and result["reason"] == reason
        assert result["outcome"] not in LOCALISED_OUTCOMES


# ---- main() wiring --------------------------------------------------------------


def _main_body() -> str:
    return inspect.getsource(nav_relay_process.main)


def test_main_subscribes_to_the_status_latched_and_counts_its_publishers():
    body = _main_body()
    assert "node.create_subscription(String, CLOUD_STATUS_TOPIC, on_cloud_status, amcl_qos," in body
    assert "node.count_publishers(CLOUD_STATUS_TOPIC)" in body
    assert "node.create_timer(1.0 / LOCALISER_CHECK_HZ, check_localiser," in body
    assert nav_relay_process.CLOUD_STATUS_TOPIC == "/cloud_localiser/status"


def test_the_idle_recheck_stands_down_unless_amcl_is_known_to_run():
    body = _main_body()
    tick = body[body.index("def on_idle_tick("):body.index("if idle_relocalise:")]
    assert tick.index("check_localiser()") < tick.index('if localiser_watch.mode() != "amcl":')
    assert tick.index('if localiser_watch.mode() != "amcl":') < tick.index("idle_relocaliser.tick(")


def test_the_walk_check_is_not_touched_by_the_cloud_localiser():
    body = _main_body()
    walk = body[body.index("def on_walk_tick("):body.index("if walk_check:")]
    assert "localiser_watch" not in walk


def test_the_protocol_doc_names_the_new_line():
    doc = nav_relay_process.__doc__
    assert '{"localiser": {"mode": "cloud" | "amcl",' in doc and "THE CLOUD LOCALISER" in doc


def test_the_cloud_wait_fits_the_consoles_ack_deadline():
    # commandDeadline.ts gives RESET_POSITION 15 s; NavLink must wait longer
    # than the child, and the child well under the console.
    assert nav_relay_process.CLOUD_PLACE_WAIT_S <= 12.0
    assert nav_link.CLOUD_RESULT_TIMEOUT_S > nav_relay_process.CLOUD_PLACE_WAIT_S


# ---- NavLink ----------------------------------------------------------------------


class FakeStdin:
    def __init__(self):
        self.sent = []

    def write(self, data):
        self.sent.append(json.loads(data))

    async def drain(self):
        pass

    def close(self):
        pass


class FakeStdout:
    def __init__(self):
        self.queue = asyncio.Queue()

    async def readline(self):
        return await self.queue.get()


class FakeProcess:
    def __init__(self):
        self.stdin, self.stdout, self.returncode = FakeStdin(), FakeStdout(), None

    def say(self, obj):
        self.stdout.queue.put_nowait((json.dumps(obj) + "\n").encode())

    async def wait(self):
        return 0

    def terminate(self):
        self.returncode = -15
        self.stdout.queue.put_nowait(b"")

    def kill(self):
        self.terminate()


async def settle():
    for _ in range(5):
        await asyncio.sleep(0)


async def make_link():
    proc = FakeProcess()

    async def spawn():
        return proc

    proc.say({"ready": True})
    link = NavLink(spawn, clock=lambda: 50.0, ready_timeout_s=1.0, result_timeout_s=0.2)
    await link.start()
    return link, proc


async def test_localiser_lines_are_kept_and_handed_to_the_listener():
    link, proc = await make_link()
    heard = []
    link.on_localiser = lambda mode, s: heard.append((mode, s))
    proc.say(localiser_line("amcl", None))
    proc.say(localiser_line("cloud", parsed(locate=locate(2))))
    await settle()
    assert link.localiser_mode == "cloud"
    assert [mode for mode, _ in heard] == ["amcl", "cloud"]
    s = link.last_localiser
    assert isinstance(s, CloudLocaliserStatus) and s.localised and s.pose == (1.0, 2.0, 0.5)
    assert s.locate == CloudLocate(2, "initialpose", True, None, 0.8, 0.6, 1.7, (1.2, 2.1, 0.4), (1.0, 2.0, 0.5))
    assert link.last_localisation.good is True
    proc.say(localiser_line("cloud", parsed(state="not_localised", reason="crowded", pose=None)))
    await settle()
    assert link.last_localisation.good is False and "crowded" in link.last_localisation.what
    proc.say(localiser_line("amcl", None))
    await settle()
    assert link.localiser_mode == "amcl" and link.last_localiser is None


@pytest.mark.parametrize("body", [
    {"mode": "ros"}, {"mode": "amcl", "status": status()}, {"mode": "cloud", "status": {"state": "localised"}},
    "cloud",
])
async def test_a_malformed_localiser_line_is_skipped(body):
    link, proc = await make_link()
    proc.say({"localiser": body})
    await settle()
    assert link.localiser_mode is None and link._skipped_lines == 1


async def test_set_position_waits_longer_under_the_cloud_localiser():
    link, proc = await make_link()
    assert link._placement_timeout_s() is None
    proc.say(localiser_line("cloud", parsed()))
    await settle()
    assert link._placement_timeout_s() == nav_link.CLOUD_RESULT_TIMEOUT_S

    async def answer():
        while not proc.stdin.sent:
            await asyncio.sleep(0)
        rid = proc.stdin.sent[-1]["initial_pose"]["id"]
        proc.say({"initial_pose_result": {"id": rid, "matched": False, "reason": "crowded", "x": 1.0,
                                          "y": 2.0, "yaw": 0.5, "fit": 0.4, "scans": 0}})

    asyncio.get_running_loop().create_task(answer())
    placed = await link.set_initial_pose(1.0, 2.0, 0.5)
    assert placed is not None and placed.reason == "crowded"


# ---- NavLocalised --------------------------------------------------------------


def cloud(state="localised", reason=None, seq=None, accepted=True, source="initialpose"):
    loc = None if seq is None else CloudLocate(seq, source, accepted, None, 0.8, None, 1.0, None, None)
    return CloudLocaliserStatus(state, reason, 0.8, 0.1, 500, (1.0, 2.0, 0.0), 1.0, loc, 0.0)


def tracked():
    seen = []
    nav = NavLocalised(True, seen.append)
    return nav, seen


def test_amcl_mode_is_exactly_as_before():
    nav, seen = tracked()
    nav.localiser("amcl", None)
    nav.placement(True)
    nav.placement(False)
    assert seen == [True, False]


def test_the_cloud_status_drives_it():
    nav, seen = tracked()
    nav.localiser("cloud", None)
    nav.localiser("cloud", cloud("starting", "building_map"))
    nav.localiser("cloud", cloud("localised"))
    nav.localiser("cloud", cloud("locating"))
    nav.localiser("cloud", cloud("localised"))
    nav.localiser("cloud", cloud("not_localised", "crowded"))
    assert seen == [True, False, True, False]


def test_a_repeated_localised_does_not_undo_a_rule_but_a_new_accepted_locate_does():
    nav, seen = tracked()
    nav.localiser("cloud", cloud("localised", seq=1))
    nav.set(False, "Use this map")
    nav.localiser("cloud", cloud("localised", seq=1))  # the old node, repeating itself
    assert nav.value is False
    nav.localiser("cloud", cloud("localised", seq=2, accepted=False))  # refused: not evidence
    assert nav.value is False
    nav.localiser("cloud", cloud("localised", seq=3))
    assert nav.value is True and seen == [True, False, True]


def test_a_refused_set_position_leaves_the_cloud_localisers_word():
    nav, seen = tracked()
    nav.localiser("cloud", cloud("localised"))
    nav.placement(False)
    assert nav.value is True
    nav.placement(True)
    assert seen == [True]


def test_the_cloud_localiser_going_away_is_not_localised():
    nav, seen = tracked()
    nav.localiser("cloud", cloud("localised"))
    nav.localiser("amcl", None)
    assert seen == [True, False]
    nav.placement(False)  # AMCL again: placements count as before
    nav.placement(True)
    assert seen == [True, False, True]


def test_nothing_said_while_a_survey_holds_the_lidar_counts():
    nav, seen = tracked()
    nav.survey_state("recording")
    nav.localiser("cloud", cloud("localised"))
    assert nav.value is False
    nav.survey_state("idle")
    nav.localiser("cloud", cloud("localised", seq=4))
    assert nav.value is True


def test_without_nav_it_says_nothing():
    nav = NavLocalised(False, lambda v: None)
    nav.localiser("cloud", cloud("localised"))
    assert nav.value is None
