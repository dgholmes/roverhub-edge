import math

import numpy as np

from fall import FallClassifier, classify_posture
from shared.schemas.detection import Detection
from tracking import Track

ASPECT = 16 / 9  # frame width / height


def kps(angle_deg, conf=0.9, cx=0.5, cy=0.5, torso_px=0.2):
    """A 17-point COCO skeleton whose torso (shoulder mid -> hip mid) makes
    `angle_deg` with the horizontal, measured in pixels on a 16:9 frame."""
    pts = np.full((17, 3), [cx, cy, 0.05])  # everything else low-confidence
    a = math.radians(angle_deg)
    # torso_px is a length in units of frame height; x is scaled back by the aspect.
    dx, dy = torso_px * math.cos(a) / ASPECT, torso_px * math.sin(a)
    for i, (x, y) in {5: (cx, cy), 6: (cx, cy), 11: (cx + dx, cy + dy), 12: (cx + dx, cy + dy)}.items():
        pts[i] = (x, y, conf)
    return pts


def det(keypoints=None, bbox=(0.4, 0.3, 0.05, 0.4)):
    return Detection(label="person", confidence=0.9, bbox=bbox, camera="front", model="m",
                     detector_id="p", keypoints=None if keypoints is None else [tuple(p) for p in keypoints])


def track(tid, d, t):
    return Track(tid, d.model_copy(update={"track_id": tid}), first_seen=0.0, last_seen=t)


UP, DOWN = kps(90), kps(10)


# --- classify_posture -------------------------------------------------------

def test_upright_torso_is_upright():
    assert classify_posture(kps(90), (0.4, 0.3, 0.05, 0.4), ASPECT) == "upright"


def test_horizontal_torso_is_down():
    assert classify_posture(kps(10), (0.3, 0.5, 0.3, 0.1), ASPECT) == "down"


def test_angle_threshold_uses_pixels_not_normalised_units():
    # 35 degrees in pixels is "down"; the same normalised vector read without
    # the aspect correction would be ~51 degrees and wrongly "upright".
    assert classify_posture(kps(35), (0.4, 0.3, 0.1, 0.2), ASPECT) == "down"
    assert classify_posture(kps(50), (0.4, 0.3, 0.1, 0.2), ASPECT) == "upright"


def test_low_confidence_falls_back_to_aspect():
    weak = kps(90, conf=0.1)
    wide = (0.3, 0.6, 0.3, 0.15)   # 0.3*16/9 / 0.15 = 3.6 in pixels -> down
    tall = (0.4, 0.3, 0.05, 0.4)
    assert classify_posture(weak, wide, ASPECT) == "down"
    assert classify_posture(weak, tall, ASPECT) == "upright"
    assert classify_posture(None, wide, ASPECT) == "down"


def test_one_confident_side_is_enough():
    pts = kps(10)
    pts[6, 2] = pts[12, 2] = 0.05   # right shoulder and hip hidden (side view)
    assert classify_posture(pts, (0.4, 0.3, 0.05, 0.4), ASPECT) == "down"


def test_no_keypoints_and_no_usable_bbox_is_unknown():
    assert classify_posture(None, (0.5, 0.5, 0.0, 0.0), ASPECT) == "unknown"


# --- FallClassifier ----------------------------------------------------------

def run(fc, timeline, tid="t1"):
    """timeline: [(t, keypoints-or-"unknown")] -> all events."""
    events = []
    for t, k in timeline:
        if isinstance(k, str):
            d = det(kps(90, conf=0.0), bbox=(0.5, 0.5, 0.0, 0.0))  # unknown posture
        else:
            d = det(k, bbox=(0.3, 0.5, 0.3, 0.1) if k is DOWN else (0.4, 0.3, 0.05, 0.4))
        events += fc.update([track(tid, d, t)], now=t)
    return events


def steps(t0, t1, k, dt=0.1):
    n = int(round((t1 - t0) / dt))
    return [(round(t0 + i * dt, 3), k) for i in range(n + 1)]


def test_upright_then_down_fires_fallen_after_persist():
    fc = FallClassifier()
    before = run(fc, steps(0.0, 1.0, UP) + steps(1.2, 3.1, DOWN))
    assert before == []
    after = run(fc, steps(3.2, 5.0, DOWN))
    assert len(after) == 1
    e = after[0]
    assert e.label == "fallen_person" and e.track_id == "t1"
    assert e.at >= 3.2 - 1e-9
    assert e.detection.track_id == "t1"


def test_first_seen_down_is_lying():
    events = run(FallClassifier(), steps(0.0, 3.0, DOWN))
    assert [e.label for e in events] == ["person_lying"]


def test_slow_lie_down_is_lying_not_fallen():
    # Upright, then out of view/unknown for 3 s, then down: no fast transition.
    events = run(FallClassifier(), steps(0.0, 1.0, UP) + steps(1.1, 4.0, "unknown") + steps(4.1, 7.0, DOWN))
    assert [e.label for e in events] == ["person_lying"]


def test_brief_crouch_does_not_fire():
    events = run(FallClassifier(), steps(0.0, 1.0, UP) + steps(1.1, 2.6, DOWN) + steps(2.7, 6.0, UP))
    assert events == []


def test_no_repeat_until_recovered():
    fc = FallClassifier()
    first = run(fc, steps(0.0, 10.0, DOWN))
    assert len(first) == 1
    # Upright only 1 s: not recovered, so going down again does not re-fire.
    assert run(fc, steps(10.1, 11.1, UP) + steps(11.2, 15.0, DOWN)) == []
    # Upright 3.5 s, then down 2.5 s: a second event.
    second = run(fc, steps(15.1, 18.6, UP) + steps(18.7, 21.2, DOWN))
    assert [e.label for e in second] == ["fallen_person"]


def test_unknown_frames_do_not_reset():
    fc = FallClassifier()
    events = run(fc, steps(0.0, 1.0, DOWN) + steps(1.1, 1.6, "unknown") + steps(1.7, 2.1, DOWN))
    assert len(events) == 1
    assert events[0].at <= 2.1


def test_tracks_are_independent_and_forgotten():
    fc = FallClassifier()
    a = run(fc, steps(0.0, 2.5, DOWN), tid="a")
    assert len(a) == 1
    b = run(fc, steps(2.6, 5.5, DOWN), tid="b")
    assert len(b) == 1
    # Long after "a" disappeared its state is gone: it fires afresh if seen again.
    again = run(fc, steps(30.0, 32.5, DOWN), tid="a")
    assert len(again) == 1


def test_retracked_during_the_fall_is_still_fallen():
    # The box changes shape so fast that the tracker gives the person a new id:
    # upright as t1, down as t2 at the same spot. Still a fall, not "lying".
    fc = FallClassifier()
    up = det(UP, bbox=(0.4, 0.3, 0.05, 0.4))
    down = det(DOWN, bbox=(0.38, 0.55, 0.2, 0.1))
    events = []
    for t, _ in steps(0.0, 1.0, UP):
        events += fc.update([track("t1", up, t)], now=t)
    for t, _ in steps(1.1, 3.5, DOWN):
        events += fc.update([track("t2", down, t)], now=t)
    assert [(e.label, e.track_id) for e in events] == [("fallen_person", "t2")]


def test_down_far_from_anyone_upright_is_lying():
    fc = FallClassifier()
    up = det(UP, bbox=(0.05, 0.3, 0.05, 0.4))
    down = det(DOWN, bbox=(0.7, 0.55, 0.2, 0.1))
    events = []
    for t, _ in steps(0.0, 1.0, UP):
        events += fc.update([track("t1", up, t)], now=t)
    for t, _ in steps(1.1, 3.5, DOWN):
        events += fc.update([track("t2", down, t)], now=t)
    assert [e.label for e in events] == ["person_lying"]


def test_reset_forgets_everything():
    fc = FallClassifier()
    run(fc, steps(0.0, 1.0, DOWN))
    fc.reset()
    assert run(fc, steps(1.1, 2.0, DOWN)) == []   # the 2 s clock restarted
