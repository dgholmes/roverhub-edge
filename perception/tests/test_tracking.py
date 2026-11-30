import pytest

from shared.schemas.detection import Detection
from tracking import IouTracker, iou


def _d(x, y, w=0.1, h=0.3):
    return Detection(label="person", confidence=0.9, bbox=(x, y, w, h), camera="front",
                     model="m", detector_id="p")


def test_iou():
    assert iou((0, 0, 1, 1), (0, 0, 1, 1)) == pytest.approx(1.0)
    assert iou((0, 0, 1, 1), (2, 2, 1, 1)) == 0.0
    assert iou((0, 0, 2, 1), (1, 0, 2, 1)) == pytest.approx(1 / 3)


def test_tracker_keeps_id_across_frames():
    t = IouTracker()
    a = t.update([_d(0.1, 0.1)], now=0.0)
    b = t.update([_d(0.11, 0.1)], now=0.1)
    assert a[0].track_id == b[0].track_id
    assert b[0].detection.track_id == b[0].track_id
    assert b[0].first_seen == 0.0 and b[0].last_seen == 0.1


def test_tracker_new_id_for_disjoint_box():
    t = IouTracker()
    a = t.update([_d(0.1, 0.1)], now=0.0)
    b = t.update([_d(0.1, 0.1), _d(0.7, 0.1)], now=0.1)
    ids = {tr.track_id for tr in b}
    assert len(ids) == 2 and a[0].track_id in ids


def test_tracker_matches_greedily_by_highest_iou():
    t = IouTracker()
    first = t.update([_d(0.10, 0.1), _d(0.22, 0.1)], now=0.0)
    ids = {round(tr.detection.bbox[0], 2): tr.track_id for tr in first}
    # Both move right a little; each should keep its own id.
    second = t.update([_d(0.24, 0.1), _d(0.12, 0.1)], now=0.1)
    got = {round(tr.detection.bbox[0], 2): tr.track_id for tr in second}
    assert got[0.12] == ids[0.10]
    assert got[0.24] == ids[0.22]


def test_tracker_survives_short_gap_and_drops_after_max_missed():
    t = IouTracker(max_missed_s=1.5)
    a = t.update([_d(0.1, 0.1)], now=0.0)
    assert t.update([], now=1.0) == []
    b = t.update([_d(0.1, 0.1)], now=1.4)
    assert b[0].track_id == a[0].track_id      # gap under max_missed: same track
    t.update([], now=2.0)
    c = t.update([_d(0.1, 0.1)], now=3.0)      # 1.6 s unseen: dropped
    assert c[0].track_id != a[0].track_id
    assert c[0].first_seen == 3.0


def test_a_raised_arm_keeps_the_id():
    """The box grows upwards when an arm goes over the head; IoU drops, the
    feet stay put (rover-jetson 2026-11-30: box top 0.23 -> 0.01)."""
    t = IouTracker()
    a = t.update([_d(0.40, 0.25, w=0.20, h=0.60)], now=0.0)        # feet at 0.85
    b = t.update([_d(0.38, 0.01, w=0.30, h=0.84)], now=0.1)        # arm up, feet at 0.85
    assert b[0].track_id == a[0].track_id


def test_someone_back_after_turning_away_for_3_s_keeps_the_id():
    t = IouTracker()
    a = t.update([_d(0.4, 0.3)], now=0.0)
    t.update([], now=1.0)
    b = t.update([_d(0.43, 0.3)], now=3.0)
    assert b[0].track_id == a[0].track_id


def test_a_person_elsewhere_is_still_someone_new():
    t = IouTracker()
    a = t.update([_d(0.10, 0.3)], now=0.0)
    b = t.update([_d(0.50, 0.3)], now=0.5)                          # 0.4 of the frame away
    assert b[0].track_id != a[0].track_id


def test_two_people_side_by_side_keep_their_own_ids():
    t = IouTracker()
    first = t.update([_d(0.30, 0.3), _d(0.45, 0.3)], now=0.0)
    ids = [tr.track_id for tr in first]
    # Both shift a little; the near step must not swap them.
    second = t.update([_d(0.32, 0.3), _d(0.47, 0.3)], now=0.1)
    assert [tr.track_id for tr in second] == ids
