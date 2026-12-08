"""nav_doors.py (door prompts, 0.0.43): the run's doors, which of them a
leg's static plan crosses, when one is due, and the wait's timeline."""
import pytest

import nav_doors
from nav_doors import Door, DoorWait, DoorWatch, doors_on_route, parse_doors


def _square(cx, cy, half=0.5):
    return [[cx - half, cy - half], [cx + half, cy - half], [cx + half, cy + half], [cx - half, cy + half]]


def _raw(door_id="d1", label="Lab door", cx=5.0, cy=0.0, **over):
    raw = {"door_id": door_id, "label": label, "floor": 0, "polygon": _square(cx, cy)}
    raw.update(over)
    return raw


# --- parse_doors -----------------------------------------------------------------------------


def test_parse_doors_reads_a_good_list():
    doors = parse_doors([_raw(), _raw("d2", "Store", cx=8.0)])
    assert [d.door_id for d in doors] == ["d1", "d2"]
    assert doors[0].label == "Lab door" and len(doors[0].polygon) == 4


def test_missing_or_empty_is_no_doors():
    assert parse_doors(None) == () and parse_doors([]) == ()


@pytest.mark.parametrize("bad", [
    "doors",
    [_raw(polygon=[[0, 0], [1, 0]])],                             # two points
    [_raw(polygon=[[0, 0], [1, 0], [2, 0]])],                     # no area
    [_raw(polygon=[[0, 0], [1, 0], [float("nan"), 1]])],          # not finite
    [_raw(), _raw()],                                            # duplicate ids
    [_raw(door_id="")],
    [_raw(polygon=_square(0, 0, half=2.0))],                     # 16 m^2: a room
    ["not a door"],
])
def test_a_bad_list_drops_every_door(bad, caplog):
    assert parse_doors(bad) == ()
    assert "door" in caplog.text.lower()


def test_floor_filter():
    doors = parse_doors([_raw(), _raw("d2", floor=1, cx=8.0)], floor=1)
    assert [d.door_id for d in doors] == ["d2"]


def test_a_door_with_no_label_is_called_the_door():
    assert parse_doors([_raw(label="")])[0].label == "the door"


# --- crossings ---------------------------------------------------------------------------------


ROUTE = [(0.0, 0.0), (10.0, 0.0)]


def test_doors_on_route_in_order_along_it():
    doors = parse_doors([_raw("far", cx=8.0), _raw("near", cx=3.0), _raw("off", cx=5.0, cy=4.0)])
    crossings = doors_on_route(ROUTE, doors)
    assert [c.door.door_id for c in crossings] == ["near", "far"]
    assert crossings[0].along_m == pytest.approx(2.5, abs=0.06)
    assert crossings[0].exit_m == pytest.approx(3.5, abs=0.06)


def test_no_route_no_crossings():
    assert doors_on_route([], parse_doors([_raw()])) == []


# --- the watch ---------------------------------------------------------------------------------


def _watch(*raws):
    watch = DoorWatch(parse_doors(list(raws) or [_raw()]))
    watch.plan(ROUTE)
    return watch


def test_next_due_within_the_lookahead_along_the_route():
    watch = _watch()                                    # door from 4.5 to 5.5
    assert watch.next_due((2.9, 0.0)) is None           # 1.6 m to go
    assert watch.next_due((3.1, 0.0)).door_id == "d1"   # 1.4 m
    assert watch.next_due((4.8, 0.0)).door_id == "d1"   # inside it


def test_next_due_in_a_straight_line_too():
    watch = _watch()
    # Off the route sideways (Nav2 swung wide), 1.2 m from the polygon.
    assert watch.next_due((3.3, 0.6)).door_id == "d1"


def test_a_waited_or_passed_door_is_not_due():
    watch = _watch(_raw(), _raw("d2", cx=8.0))
    watch.mark_waited(watch.doors[0])
    assert watch.next_due((4.0, 0.0)) is None
    assert watch.next_due((6.6, 0.0)).door_id == "d2"
    other = _watch()
    assert other.next_due((5.8, 0.0)) is None          # beyond its far side


def test_nothing_is_due_without_a_static_plan():
    watch = DoorWatch(parse_doors([_raw()]))
    watch.plan(None)
    assert watch.next_due((4.0, 0.0)) is None


def test_detour_threshold():
    watch = _watch()
    door = watch.doors[0]
    # Nav2's plan goes round, 3.5 m longer than the static 10 m: blocked.
    round_it = [(0.0, 0.0), (4.0, 0.0), (4.0, 2.0), (6.0, 2.0), (6.0, 0.0), (10.0, 0.0)]
    assert watch.detour(round_it, 13.5, door) is True
    assert watch.detour(round_it, 12.9, door) is False  # only 2.9 m longer
    assert watch.detour(ROUTE, 13.5, door) is False     # it crosses the door: not a detour
    assert watch.detour([], 13.5, door) is False


def test_near_stuck_only_for_doors_not_yet_waited():
    watch = _watch()
    assert watch.near_stuck((4.1, 0.0)).door_id == "d1"   # 0.4 m from the polygon
    assert watch.near_stuck((3.8, 0.0)) is None          # 0.7 m
    assert watch.near_stuck(None) is None
    watch.mark_waited(watch.doors[0])
    assert watch.near_stuck((4.1, 0.0)) is None


def test_near_stuck_without_a_plan_looks_at_every_door():
    watch = DoorWatch(parse_doors([_raw(cx=5.0, cy=4.0)]))
    watch.plan(None)
    assert watch.near_stuck((5.0, 3.2)).door_id == "d1"


def test_passed_needs_inside_then_out_on_the_far_side():
    watch = _watch()
    door = watch.doors[0]
    assert watch.passed((4.0, 0.0), door) is False
    assert watch.passed((5.0, 0.0), door) is False      # inside
    assert watch.passed((4.2, 0.0), door) is False      # back out the near side
    assert watch.passed((5.0, 0.0), door) is False
    assert watch.passed((5.8, 0.0), door) is True       # out the far side


def test_remaining_along_the_static_plan():
    watch = _watch()
    assert watch.remaining((4.0, 0.3)) == pytest.approx(6.0)
    assert DoorWatch(()).remaining((4.0, 0.0)) is None


# --- the wait ------------------------------------------------------------------------------------


def test_the_wait_asks_reasks_and_gives_up():
    wait = DoorWait(0.0)
    assert wait.tick(0.0, None) == "ask" and wait.asks == 1
    assert wait.tick(10.0, "blocked") is None
    assert wait.tick(19.9, None) is None
    assert wait.tick(20.0, "blocked") == "reask" and wait.asks == 2
    assert wait.tick(30.0, None) is None
    assert wait.tick(44.9, "blocked") is None
    assert wait.tick(45.0, None) == "give_up"
    assert wait.tick(46.0, "clear") is None              # over


def test_two_clear_reads_in_a_row_resume():
    wait = DoorWait(0.0)
    wait.tick(0.0, None)
    assert wait.tick(1.0, "clear") is None
    assert wait.tick(2.0, "blocked") is None             # the run broken
    assert wait.tick(3.0, "clear") is None
    assert wait.tick(4.0, "unknown") is None             # neither counts nor breaks the run
    assert wait.tick(5.0, "clear") == "resume"


def test_unknown_answers_never_resume_a_wait():
    wait = DoorWait(0.0)
    wait.tick(0.0, None)
    for t in range(1, 45):
        assert wait.tick(float(t), "unknown") in (None, "reask")
    assert wait.tick(45.0, "unknown") == "give_up"


def test_the_wait_uses_its_settings():
    wait = DoorWait(100.0, wait_s=10.0, reask_s=4.0, clear_reads=1)
    assert wait.tick(100.0, None) == "ask"
    assert wait.tick(104.0, None) == "reask"
    assert wait.tick(105.0, "clear") == "resume"


def test_defaults_match_the_spec():
    assert (nav_doors.DOOR_WAIT_S, nav_doors.DOOR_REASK_S, nav_doors.DOOR_CLEAR_READS) == (45.0, 20.0, 2)
    assert (nav_doors.DOOR_LOOKAHEAD_M, nav_doors.DOOR_DETOUR_M, nav_doors.DOOR_NEAR_M) == (1.5, 3.0, 0.6)
    assert (nav_doors.DOOR_THANKS_PROGRESS_M, nav_doors.DOOR_THANKS_WINDOW_S) == (1.0, 30.0)
    assert nav_doors.EXCUSE_ME_MIN_GAP_S == 30.0


def test_door_is_hashable_and_plain():
    door = Door("d", "Lab", 0, ((0.0, 0.0), (1.0, 0.0), (1.0, 1.0)))
    assert {door: 1}[door] == 1


def test_detour_against_what_is_left_of_the_static_plan():
    watch = _watch()
    round_it = [(4.0, 0.0), (4.0, 2.0), (6.0, 2.0), (6.0, 0.0), (10.0, 0.0)]   # 10 m from x = 4
    assert watch.detour(round_it, 10.0, watch.doors[0], static_len=6.0) is True
    assert watch.detour(round_it, 10.0, watch.doors[0]) is False             # against the whole 10 m


def test_near_stuck_can_include_a_waited_door():
    watch = _watch()
    watch.mark_waited(watch.doors[0])
    assert watch.near_stuck((4.1, 0.0), include_waited=True).door_id == "d1"


def test_load_door_schema():
    from shared.schemas import robot_state
    assert nav_doors.load_door_schema() is robot_state
