"""Greeter mode: greet people who walk up to, or stand facing, an idle robot
(schema 0.0.36; spec 2026-11-26-greet-and-greeter-mode-design.md; guide 19).

WHERE THE PEOPLE COME FROM. Perception (its own unit, perception/) finds and
tracks people on the front camera. It may not import the bridge, and until
0.0.36 it published only incidents and its status, to the cloud broker -- no
per-frame people at all, and nothing that works with the cloud link down. So
perception now also sends each processed frame's tracked people to this
bridge over a loopback UDP datagram (perception/people_feed.py,
PERCEPTION_PEOPLE_FEED_PORT, default 47811; GREETER_PEOPLE_PORT here). One
datagram per frame, also when nobody is seen, so silence means perception is
not running (or detection is off), never "nobody there":

    {"v": 1, "source": "<per-process id>", "at": <frame time, unix s>,
     "camera": "front",
     "people": [{"track_id": "t3", "bbox": [x, y, w, h], "confidence": 0.9,
                 "keypoints": [[x, y, conf] x 17] | null}]}

bbox and keypoints are normalised to the frame (0..1), keypoints in COCO-17
order (0 nose, 1 left eye, 2 right eye), as shared.schemas.detection.Detection.

THE DECISION (Greeter.tick), all of it on the robot:
  * idle and standing: not E-Stopped, no mission run, nobody holding control
    (an operator or a nav goal), the robot link up, not fallen, standing
    (state_machine.GREET_STANDING_SDK_STATES), battery known and at or above
    the setting's min_battery_pct, and people frames arriving (detection on);
  * walks past or up: one track continuously within trigger_distance_m for
    >= WALK_UP_HOLD_S (0.5 s) of frames;
  * stands and faces it: one track within facing_distance_m, roughly still
    (STATIONARY_*), nose and both eyes visible (FACE_KEYPOINT_MIN_CONF) in
    every frame, for >= FACING_HOLD_S (2 s);
  * waves (0.0.38, only with the setting's greet_on_wave): one track within
    facing_distance_m with a wrist (COCO 9 left / 10 right) above its own
    shoulder (5 / 6; image y smaller), both found with confidence >=
    WAVE_KEYPOINT_MIN_CONF (0.3), whose x relative to that shoulder changes
    direction at least WAVE_MIN_DIRECTION_CHANGES (2) times within
    WAVE_WINDOW_S (1.5 s), each swing >= WAVE_MIN_SWING (0.02 of the frame's
    width) -- so left-right-left at the least (raised_wrists,
    wave_direction_changes, is_waving). A wave never bypasses the rules above;
  * dance only if, over the last DANCE_LOOKBACK_S of frames, everyone seen has
    a distance and it is at least dance_min_distance_m (estimated as if they
    were short, see DISTANCE) -- otherwise wave and speak only;
  * not while an operator is using it: any command an operator sends (a pose,
    a gesture, a drive -- with or without taking control; not SET_GREETER)
    holds Greeter mode off for OPERATOR_QUIET_S (2 min), blocked_reason
    operator_control (2026-11-27: a pose from the console was overridden by a
    greeting 7 s later);
  * once per visit: a track greeted by walk-up or facing is not greeted that
    way again while it stays in view; out of view for GREETED_GONE_S (10 s) it
    is forgotten, and greeted again if it comes back (2026-11-27: one person
    standing by the robot was greeted every 30 s, the cooldown, five times);
  * cooldown: the robot greets at most once per cooldown_s overall (counted
    from when a greeting fires, whether it completes or not, so a refused
    greeting is not retried in a loop). A WAVE is the exception (the operator's choice,
    2026-11-27): it is answered also inside the overall cooldown, and also
    from someone already greeted by walk-up or facing once WAVE_AFTER_GREET_S
    (5 s) have passed since -- only a WAVE greeting holds that track's next
    wave off for WAVE_REPEAT_S (30 s) (2026-11-30: a walk-up greeting 14 s
    before swallowed the operator's wave, and in practice nearly every wave,
    since people wave as they come up). A greeting a wave fires still starts
    the overall cooldown for walk-ups and facing.
THE TRIGGER (setting.trigger, 0.0.39). "approach" is everything above.
"hand" greets only someone within facing_distance_m who raises a hand above
the shoulder and holds it HAND_UP_HOLD_S (1 s) -- sightings may drop out for
up to HAND_LOWERED_S without starting the hold again, since a moving hand
blurs out of the pose model's frames -- or who waves; never someone who just
walks past (operator, 2026-11-30: of 3,868 raised-hand moments only ~1 %
showed the swing a wave needs). A raised hand is answered like a wave: also
inside the overall cooldown, once per raise (the hand must come down for
HAND_LOWERED_S first), and not from the same track again within
WAVE_REPEAT_S.
Each greeting logs which trigger fired it: walk_up, facing, wave or hand,
and the status carries it (GreeterStatus.last_reason, 0.0.39).
Any doubt is no greeting: no frames, a frame too old, a person with no usable
distance, an unknown battery, an unknown state. The status says which
(GreeterStatus.blocked_reason).

DISTANCE (distance_estimate). From the depth camera if the bridge has depth
for that pixel -- `depth_lookup`; nothing provides one yet, see guide 19 --
otherwise from the bounding box, with the camera constants in CameraModel
(GREETER_CAMERA_* in the bridge's .env, UNMEASURED defaults):
  * ground: the box's bottom edge is the person's feet on a flat floor; with
    the camera's height and pitch that gives a distance (works with heads cut
    off, which on a knee-high camera is most people within 2-3 m);
  * height: an upright person of person_height_m filling the box's height.
The nearer of the two that is usable is taken (a box cut off at the bottom has
no ground estimate; one cut off at the top has no height estimate). For the
dance check the height estimate assumes a short person (short_person_height_m)
-- a child reads nearer, never farther. Which one was used is logged with each
greeting and kept in `last_distance_source` ("depth" | "box_ground" |
"box_height"); GreeterStatus (0.0.36) has no field for it.

A greeting is the same GREET a person presses (send_greet: main hands it to
CommandSender.handle_command as initiated_by GREETER_INITIATOR, with no ack
published), so it meets the same safety gate. The watcher pauses while any
greeting runs, and forgets every track after one: the robot has moved.

A restart never turns Greeter mode on: it starts from the stored setting
(greeter_setting.py), and only an operator's SET_GREETER stores enabled true.
"""
from __future__ import annotations

import asyncio
import json
import logging
import math
import time
from collections import deque
from dataclasses import dataclass, field
from datetime import datetime, timezone
from typing import Awaitable, Callable, Deque, Dict, List, Optional, Tuple

from clock import utc_now
from state_machine import GREET_STANDING_SDK_STATES, PASSIVE_SDK_STATES

try:  # shared/ older than 0.0.36: main does not build a Greeter at all
    from shared.schemas.greeter import GreeterStatus, SetGreeterParams
except ImportError:  # pragma: no cover - exercised only on an un-updated device
    GreeterStatus = None  # type: ignore[assignment]
    SetGreeterParams = None  # type: ignore[assignment]

logger = logging.getLogger("robot_bridge.greeter")

FEED_PORT_DEFAULT = 47811
FEED_VERSION = 1
# No frame for this long: perception is not running, or detection is off.
FEED_STALE_S = 1.5
# A frame whose own time is further than this from ours is not used (both
# processes run on this device and share its clock).
FRAME_MAX_AGE_S = 2.0
# A track unseen for longer than this starts its streaks again.
TRACK_GAP_S = 0.5
# A track unseen for this long is forgotten (its greeting is remembered
# separately, for the cooldown).
TRACK_FORGET_S = 5.0
WALK_UP_HOLD_S = 0.5
FACING_HOLD_S = 2.0
# "Roughly still": within this of where the facing streak started.
STATIONARY_DISTANCE_M = 0.5
STATIONARY_CENTRE = 0.08          # of the frame's width
FACE_KEYPOINTS = (0, 1, 2)        # COCO-17: nose, left eye, right eye
FACE_KEYPOINT_MIN_CONF = 0.5
DANCE_LOOKBACK_S = 1.0
# A wave (0.0.38): a raised wrist swinging side to side.
WAVE_WINDOW_S = 1.5
WAVE_MIN_DIRECTION_CHANGES = 2
WAVE_MIN_SWING = 0.02             # of the frame's width
WAVE_KEYPOINT_MIN_CONF = 0.3
# A wave is answered inside the overall cooldown, but not twice from the
# same track within this.
WAVE_REPEAT_S = 30.0
# A wave from someone just greeted (walk-up or facing) waits this long, so
# the greeting that is answering them is not repeated at once.
WAVE_AFTER_GREET_S = 5.0
# "hand" trigger (0.0.39): a hand held up this long is a request to be greeted.
HAND_UP_HOLD_S = 1.0
# Not seen raised for this long: the hand is down, and the next sighting is a
# new raise. Shorter gaps are dropouts of a moving or blurred wrist.
HAND_LOWERED_S = 1.0
# A greeted person is greeted again (walk-up or facing) only after being out
# of view this long: once per visit, not once per cooldown.
GREETED_GONE_S = 10.0
# A new track that appears where a greeted one was last seen, while that one
# is out of view, is the same person picked up again (perception lost and
# re-found them), not somebody new: it stays greeted. Centre and feet (box
# bottom) within this of the frame, and the greeted one gone no longer than
# SAME_PERSON_GAP_S. Two tracks in view at once are never merged, so a real
# newcomer beside them is still greeted. (2026-11-30: one person at the robot
# was greeted every 30 s cooldown under a new track id each time.)
SAME_PERSON_NEAR = 0.15
SAME_PERSON_GAP_S = 6.0
# An operator's command pauses Greeter mode this long.
OPERATOR_QUIET_S = 120.0
# Commands that change a setting and neither move the robot nor make it
# speak: sending one is not "using the robot", so it does not start
# OPERATOR_QUIET_S. 2026-11-30: switching AI detection on -- which greeting
# needs -- held Greeter mode off for 2 min, "an operator is using the robot".
# Anything not listed (a new command type included) still pauses it.
SETTINGS_ONLY_COMMANDS = frozenset({
    "SET_GREETER", "SET_DETECTION", "SNAPSHOT", "SET_SPEAK_VOLUME",
    "SET_OBSTACLE_AVOIDANCE", "SET_NAV_STUCK_POLICY", "SET_LIDAR_MOUNT",
    "SYNC_MAP", "USE_NAV_MAP", "RESET_POSITION", "SET_SITE",
    "REPROCESS_SURVEY", "SET_SURVEY_KEEP", "DELETE_SURVEY_RECORDING", "DELETE_SURVEY_CAMERAS",
    "DELETE_STORAGE_ENTRY",
    "SET_IDLE_TIMEOUT",
    # Saved WiFi (0.0.52): the device's networks, not the robot.
    "SAVE_WIFI", "FORGET_WIFI", "SWITCH_WIFI",
})
# COCO-17: (side, shoulder, wrist).
WAVE_ARMS = (("left", 5, 9), ("right", 6, 10))
TICK_S = 0.2
# A box edge this close to the frame's edge is cut off there.
EDGE_MARGIN = 0.02
GREETER_WAVE_S = 3.0
# Who a watcher's GREET is from: not an operator, not a mission or nav label.
GREETER_INITIATOR = "greeter"

# GreeterStatus.blocked_reason values (machine text; the console words them).
BLOCKED_ESTOP = "estop"
BLOCKED_MISSION = "mission_running"
BLOCKED_OPERATOR = "operator_control"
BLOCKED_NAV = "nav_goal"
BLOCKED_NO_ROBOT = "robot_unreachable"
BLOCKED_FALLEN = "fallen"
BLOCKED_LYING = "lying_down"
BLOCKED_NOT_STANDING = "not_standing"
BLOCKED_BATTERY = "battery"
BLOCKED_NO_DETECTION = "no_detection"
BLOCKED_NO_DEPTH = "no_depth"
BLOCKED_FEED = "feed_unavailable"


@dataclass(frozen=True)
class CameraModel:
    """The front camera, for the box distance. UNMEASURED defaults -- measure
    them on each robot before relying on Greeter mode (guide 19 section 4):
    vfov_deg the vertical field of view of the frames perception reads,
    height_m the lens above the floor with the robot standing, pitch_deg
    positive looking down."""
    vfov_deg: float = 58.0
    height_m: float = 0.30
    pitch_deg: float = 0.0
    person_height_m: float = 1.70
    short_person_height_m: float = 1.20

    @property
    def half_tan(self) -> float:
        return math.tan(math.radians(self.vfov_deg) / 2.0)


# One immutable default, shared: a frozen dataclass cannot be changed by whoever
# receives it, so it is safe as an argument default.
DEFAULT_CAMERA = CameraModel()


@dataclass
class Person:
    track_id: str
    bbox: Tuple[float, float, float, float]
    confidence: float
    keypoints: Optional[List[Tuple[float, float, float]]] = None


@dataclass
class PeopleFrame:
    received_at: float            # our monotonic clock
    source: str
    camera: str
    people: List[Person]


def _num(value) -> float:
    if isinstance(value, bool):
        raise ValueError("a bool is not a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError("not finite")
    return number


def parse_feed(data: bytes, received_at: float, wall_now: Optional[float] = None) -> Optional[PeopleFrame]:
    """One datagram as a PeopleFrame, or None for anything malformed, of
    another version, or too old (FRAME_MAX_AGE_S against `wall_now`)."""
    try:
        raw = json.loads(data.decode("utf-8"))
        if raw.get("v") != FEED_VERSION:
            return None
        if wall_now is not None and abs(wall_now - _num(raw["at"])) > FRAME_MAX_AGE_S:
            return None
        people = []
        for item in raw.get("people") or []:
            x, y, w, h = (_num(v) for v in item["bbox"])
            if w <= 0 or h <= 0:
                continue
            keypoints = None
            if item.get("keypoints") is not None:
                keypoints = [(_num(k[0]), _num(k[1]), _num(k[2])) for k in item["keypoints"]]
            people.append(Person(str(item["track_id"]), (x, y, w, h), _num(item.get("confidence", 0.0)),
                                 keypoints))
        return PeopleFrame(received_at, str(raw.get("source", "")), str(raw.get("camera", "")), people)
    except (ValueError, KeyError, TypeError, AttributeError, IndexError, UnicodeDecodeError):
        return None


def ground_distance(bbox, camera: CameraModel) -> Optional[float]:
    """Feet on a flat floor: the box's bottom edge below the horizon, from
    the camera's height and pitch. None when the feet are cut off by the
    frame's bottom, or at or above the horizon."""
    _x, y, _w, h = bbox
    bottom = y + h
    if bottom >= 1.0 - EDGE_MARGIN:
        return None
    below_axis = math.atan((bottom - 0.5) * 2.0 * camera.half_tan)
    below_horizon = below_axis + math.radians(camera.pitch_deg)
    if below_horizon <= math.radians(1.0):
        return None
    return camera.height_m / math.tan(below_horizon)


def height_distance(bbox, camera: CameraModel, person_height_m: float) -> Optional[float]:
    """An upright person of `person_height_m` filling the box's height. None
    when the box is cut off at the top or the bottom (then it is shorter than
    the person, and the person reads farther than they are)."""
    _x, y, _w, h = bbox
    if y <= EDGE_MARGIN or y + h >= 1.0 - EDGE_MARGIN or h <= 0:
        return None
    return person_height_m / (h * 2.0 * camera.half_tan)


def distance_estimate(person: Person, camera: CameraModel, person_height_m: Optional[float] = None,
                      depth_lookup: Optional[Callable[[float, float], Optional[float]]] = None,
                      ) -> Tuple[Optional[float], Optional[str]]:
    """(metres, source): "depth" when depth_lookup has the box's centre,
    else the nearer usable box estimate ("box_ground" / "box_height"), else
    (None, None)."""
    x, y, w, h = person.bbox
    if depth_lookup is not None:
        try:
            depth = depth_lookup(x + w / 2.0, y + h / 2.0)
        except Exception:  # noqa: BLE001 -- no depth is "no depth"
            depth = None
        if depth is not None and math.isfinite(depth) and depth > 0:
            return float(depth), "depth"
    tall = camera.person_height_m if person_height_m is None else person_height_m
    estimates = [(d, source) for d, source in (
        (ground_distance(person.bbox, camera), "box_ground"),
        (height_distance(person.bbox, camera, tall), "box_height"),
    ) if d is not None]
    if not estimates:
        return None, None
    return min(estimates)


def _feet(person: Person) -> Tuple[float, float]:
    """(horizontal centre, bottom edge) of the person's box, frame fractions."""
    x, y, w, h = person.bbox
    return x + w / 2.0, y + h


def face_visible(person: Person) -> bool:
    """Nose and both eyes found with confidence, inside the box: the person
    faces the camera. No keypoints (pose off) is not facing."""
    keypoints = person.keypoints
    if not keypoints or len(keypoints) <= max(FACE_KEYPOINTS):
        return False
    x, y, w, h = person.bbox
    for index in FACE_KEYPOINTS:
        kx, ky, conf = keypoints[index]
        if conf < FACE_KEYPOINT_MIN_CONF:
            return False
        if not (x <= kx <= x + w and y <= ky <= y + h):
            return False
    return True


def raised_wrists(person: Person) -> Dict[str, float]:
    """{side: wrist x - shoulder x} for each arm whose wrist is above its
    shoulder (image y smaller), both found with confidence >=
    WAVE_KEYPOINT_MIN_CONF. Empty without keypoints (pose off)."""
    keypoints = person.keypoints
    out: Dict[str, float] = {}
    if not keypoints or len(keypoints) <= max(wrist for _side, _shoulder, wrist in WAVE_ARMS):
        return out
    for side, shoulder, wrist in WAVE_ARMS:
        sx, sy, sconf = keypoints[shoulder]
        wx, wy, wconf = keypoints[wrist]
        if sconf >= WAVE_KEYPOINT_MIN_CONF and wconf >= WAVE_KEYPOINT_MIN_CONF and wy < sy:
            out[side] = wx - sx
    return out


def wave_direction_changes(offsets, min_swing: float = WAVE_MIN_SWING) -> int:
    """How many times a series of x offsets turns back, counting only swings
    of at least `min_swing`: the first such swing sets a direction, and each
    later one the other way is a change. Jitter below min_swing is no swing."""
    values = list(offsets)
    if len(values) < 2:
        return 0
    changes, direction = 0, 0
    low = high = extreme = values[0]
    for x in values[1:]:
        if direction == 0:
            low, high = min(low, x), max(high, x)
            if x - low >= min_swing:
                direction, extreme = 1, x
            elif high - x >= min_swing:
                direction, extreme = -1, x
        elif direction > 0:
            if x > extreme:
                extreme = x
            elif extreme - x >= min_swing:
                changes, direction, extreme = changes + 1, -1, x
        else:
            if x < extreme:
                extreme = x
            elif x - extreme >= min_swing:
                changes, direction, extreme = changes + 1, 1, x
    return changes


def is_waving(samples, now: float, window_s: float = WAVE_WINDOW_S) -> bool:
    """`samples`: (time, wrist x - shoulder x) for one arm, oldest first. A
    wave: >= WAVE_MIN_DIRECTION_CHANGES within the last `window_s`."""
    recent = [x for t, x in samples if now - t <= window_s]
    return wave_direction_changes(recent) >= WAVE_MIN_DIRECTION_CHANGES


@dataclass
class GreeterInputs:
    """The bridge's own readings, read at each tick (main.greeter_inputs)."""
    estop: bool
    control_owner: Optional[str]
    mission_run: bool
    sdk_state: Optional[str]
    link_up: bool
    fallen: bool
    battery_percent: Optional[float]


@dataclass
class _Track:
    last_seen: float
    within_since: Optional[float] = None
    facing_since: Optional[float] = None
    anchor: Optional[Tuple[float, float]] = None      # (distance, centre x) of the facing streak
    distance: Optional[float] = None
    source: Optional[str] = None
    # (time, wrist x - shoulder x) per raised arm, WAVE_WINDOW_S deep.
    arms: Dict[str, Deque[Tuple[float, float]]] = field(default_factory=dict)
    waving: bool = False


@dataclass
class _Candidate:
    key: Tuple[str, str]
    why: str
    distance: float
    source: str


@dataclass
class _Counters:
    last_greeted_at: Optional[str] = None
    last_reason: Optional[str] = None
    last_distance_m: Optional[float] = None
    greetings_today: int = 0
    day: Optional[str] = None


SendGreet = Callable[[dict], Awaitable[Optional[str]]]


class Greeter:
    """The watcher. on_frame() takes people frames; tick() decides; status()
    reports. run() does both off the loopback feed until stopped."""

    def __init__(self, send_greet: SendGreet, inputs: Callable[[], GreeterInputs],
                 setting=None, camera: CameraModel = DEFAULT_CAMERA,
                 clock: Callable[[], float] = time.monotonic,
                 wall: Callable[[], datetime] = utc_now,
                 system_time: Callable[[], float] = time.time,
                 depth_lookup: Optional[Callable[[float, float], Optional[float]]] = None,
                 greeting_active: Callable[[], bool] = lambda: False,
                 on_change: Optional[Callable[[], None]] = None) -> None:
        self._send_greet = send_greet
        self._inputs = inputs
        self._setting = setting if setting is not None else SetGreeterParams(enabled=False)
        self._camera = camera
        self._clock = clock
        # utc_now: the time the bridge sends (last_greeted_at). system_time:
        # this host's own clock, which perception stamps its frames with.
        self._wall = wall
        self._system_time = system_time
        self._depth_lookup = depth_lookup
        self._greeting_active = greeting_active
        self.on_change = on_change
        self._tracks: Dict[Tuple[str, str], _Track] = {}
        # Greeted tracks: when they were greeted, and when last seen. A track
        # stays greeted while it stays in view (once per visit); one out of
        # view for GREETED_GONE_S is forgotten, and is a new visit if it returns.
        self._greeted: Dict[Tuple[str, str], float] = {}
        self._greeted_seen: Dict[Tuple[str, str], float] = {}
        # When a track was last greeted for a WAVE (WAVE_REPEAT_S); forgotten
        # with the track.
        self._waved: Dict[Tuple[str, str], float] = {}
        # "hand" trigger: per track, (when this raise started, when the hand
        # was last seen up). Kept across greetings (streaks are reset after
        # each one), so a hand still held is not greeted again.
        self._hands: Dict[Tuple[str, str], Tuple[float, float]] = {}
        # Where each greeted track was last seen: (centre x, feet y).
        self._greeted_at: Dict[Tuple[str, str], Tuple[float, float]] = {}
        self._last_greet_at: Optional[float] = None
        # The last operator command (operator_activity), for OPERATOR_QUIET_S.
        self._operator_at: Optional[float] = None
        self._frames: Deque[PeopleFrame] = deque()
        self._latest: Optional[PeopleFrame] = None
        self._task: Optional[asyncio.Task] = None
        self._counters = _Counters()
        self._feed_problem: Optional[str] = None
        self._published = None
        self.last_distance_source: Optional[str] = None

    # -- the setting -------------------------------------------------------

    @property
    def setting(self):
        return self._setting

    def apply(self, setting) -> None:
        """A new setting (SET_GREETER). Streaks start again; the cooldowns,
        counters and greeted tracks are kept."""
        was_on = self._setting.enabled
        self._setting = setting
        self._reset_streaks()
        if setting.enabled and not was_on:
            logger.warning("Greeter mode is ON: the robot greets people by itself while it stands idle")
        self.refresh()

    def operator_activity(self) -> None:
        """An operator sent the robot a command (CommandSender.handle_command,
        anything but SET_GREETER and the watcher's own GREET): Greeter mode
        holds off for OPERATOR_QUIET_S, so it never pulls the robot out of a
        pose or a gesture someone just asked for."""
        self._operator_at = self._clock()
        self.refresh()

    def operator_done(self) -> None:
        """The operator released control (RELEASE_CONTROL): they are done,
        so the OPERATOR_QUIET_S pause ends now rather than 2 min later
        (operator, 2026-11-30). While anyone holds control greeting stays
        blocked anyway (BLOCKED_OPERATOR from the control owner)."""
        self._operator_at = None
        self.refresh()

    # -- people ------------------------------------------------------------

    def on_datagram(self, data: bytes) -> None:
        frame = parse_feed(data, self._clock(), self._system_time())
        if frame is not None:
            self.on_frame(frame)

    def on_frame(self, frame: PeopleFrame) -> None:
        now = frame.received_at
        self._latest = frame
        self._frames.append(frame)
        while self._frames and now - self._frames[0].received_at > DANCE_LOOKBACK_S:
            self._frames.popleft()
        # Greeted people are followed also while a greeting runs: whether they
        # stayed decides whether they are greeted again.
        in_view = {(frame.source, person.track_id) for person in frame.people}
        for person in frame.people:
            key = (frame.source, person.track_id)
            if key not in self._greeted:
                self._pick_up_again(key, person, in_view, now)
            if key in self._greeted:
                self._greeted_seen[key] = now
                self._greeted_at[key] = _feet(person)
        for key in [k for k, seen in self._greeted_seen.items() if now - seen > GREETED_GONE_S]:
            del self._greeted_seen[key]
            self._greeted.pop(key, None)
            self._waved.pop(key, None)
            self._greeted_at.pop(key, None)
        if self._task is not None or self._greeting_active():
            return
        setting = self._setting
        for person in frame.people:
            key = (frame.source, person.track_id)
            track = self._tracks.get(key)
            if track is None or now - track.last_seen > TRACK_GAP_S:
                track = _Track(last_seen=now)
                self._tracks[key] = track
            track.last_seen = now
            distance, source = distance_estimate(person, self._camera, depth_lookup=self._depth_lookup)
            track.distance, track.source = distance, source
            if distance is not None and distance <= setting.trigger_distance_m:
                if track.within_since is None:
                    track.within_since = now
            else:
                track.within_since = None
            centre = person.bbox[0] + person.bbox[2] / 2.0
            if distance is not None and distance <= setting.facing_distance_m and face_visible(person):
                anchor = track.anchor
                still = anchor is not None and abs(distance - anchor[0]) <= STATIONARY_DISTANCE_M \
                    and abs(centre - anchor[1]) <= STATIONARY_CENTRE
                if track.facing_since is None or not still:
                    track.facing_since, track.anchor = now, (distance, centre)
            else:
                track.facing_since, track.anchor = None, None
            raised = raised_wrists(person)
            for side, offset in raised.items():
                track.arms.setdefault(side, deque()).append((now, offset))
            if raised and distance is not None and distance <= setting.facing_distance_m:
                hand = self._hands.get(key)
                if hand is None or now - hand[1] > HAND_LOWERED_S:
                    hand = (now, now)                     # a new raise
                self._hands[key] = (hand[0], now)
            for samples in track.arms.values():
                while samples and now - samples[0][0] > WAVE_WINDOW_S:
                    samples.popleft()
            track.waving = (distance is not None and distance <= setting.facing_distance_m
                            and any(is_waving(samples, now) for samples in track.arms.values()))
        for key in [k for k, t in self._tracks.items() if now - t.last_seen > TRACK_FORGET_S]:
            del self._tracks[key]
        for key in [k for k, (_since, up) in self._hands.items() if now - up > GREETED_GONE_S]:
            del self._hands[key]

    def _reset_streaks(self) -> None:
        self._tracks.clear()

    # -- the decision ------------------------------------------------------

    def _blocked_reason(self, now: float) -> Optional[str]:
        setting = self._setting
        try:
            inputs = self._inputs()
        except Exception:  # noqa: BLE001 -- a reading we cannot have is doubt
            logger.exception("Greeter inputs failed; not greeting")
            return BLOCKED_NO_ROBOT
        owner = inputs.control_owner
        if inputs.estop:
            return BLOCKED_ESTOP
        if inputs.mission_run or (owner is not None and owner.startswith("mission:")):
            return BLOCKED_MISSION
        if owner is not None:
            return BLOCKED_NAV if owner.startswith("nav:") else BLOCKED_OPERATOR
        # An operator sent a command recently, with or without taking control
        # (a pose from the console takes none): they are using the robot.
        if self._operator_at is not None and now - self._operator_at < OPERATOR_QUIET_S:
            return BLOCKED_OPERATOR
        if not inputs.link_up or inputs.sdk_state is None:
            return BLOCKED_NO_ROBOT
        if inputs.fallen:
            return BLOCKED_FALLEN
        if inputs.sdk_state in PASSIVE_SDK_STATES:
            return BLOCKED_LYING
        if inputs.sdk_state not in GREET_STANDING_SDK_STATES:
            return BLOCKED_NOT_STANDING
        battery = inputs.battery_percent
        if battery is None or not math.isfinite(battery) or battery < setting.min_battery_pct:
            return BLOCKED_BATTERY
        if self._feed_problem is not None:
            return BLOCKED_FEED
        latest = self._latest
        if latest is None or now - latest.received_at > FEED_STALE_S:
            return BLOCKED_NO_DETECTION
        if latest.people and all(
                distance_estimate(p, self._camera, depth_lookup=self._depth_lookup)[0] is None
                for p in latest.people):
            return BLOCKED_NO_DEPTH
        return None

    def _hand_reason(self, key, track: _Track, now: float) -> Optional[str]:
        """"hand" or "wave" if this track asks to be greeted in the "hand"
        trigger, else None. Once per raise; not again within WAVE_REPEAT_S of
        this track's last hand or wave greeting."""
        answered = self._waved.get(key)
        if answered is not None and now - answered < WAVE_REPEAT_S:
            return None
        hand = self._hands.get(key)
        if hand is not None:
            since, up = hand
            fresh = answered is None or since > answered      # lowered since the last greeting
            if fresh and now - up <= HAND_LOWERED_S and up - since >= HAND_UP_HOLD_S:
                return "hand"
        if track.waving:
            return "wave"
        return None

    def _pick_up_again(self, key, person: Person, in_view, now: float) -> None:
        """`key` is a track never greeted: if it stands where a greeted track
        was last seen, and that track is out of view and was seen within
        SAME_PERSON_GAP_S, it is that person again -- hand the greeting over
        (SAME_PERSON_NEAR)."""
        cx, feet = _feet(person)
        best = None
        for old, (ox, ofeet) in self._greeted_at.items():
            if old in in_view or old[0] != key[0]:
                continue
            if now - self._greeted_seen.get(old, float("-inf")) > SAME_PERSON_GAP_S:
                continue
            gap = max(abs(cx - ox), abs(feet - ofeet))
            if gap <= SAME_PERSON_NEAR and (best is None or gap < best[0]):
                best = (gap, old)
        if best is None:
            return
        old = best[1]
        self._greeted[key] = self._greeted.pop(old)
        self._greeted_seen.pop(old, None)
        self._greeted_at.pop(old, None)
        if old in self._waved:
            self._waved[key] = self._waved.pop(old)
        logger.info("Greeter: track %s is %s again (picked up where they were); not greeted twice", key[1], old[1])

    def _in_cooldown(self, now: float) -> bool:
        return self._last_greet_at is not None and now - self._last_greet_at < self._setting.cooldown_s

    def _candidate(self, now: float) -> Optional[_Candidate]:
        """The nearest track due a greeting. A walk-up or facing waits out
        both cooldowns; a wave (greet_on_wave) only that track's WAVE_REPEAT_S."""
        setting = self._setting
        overall_wait = self._in_cooldown(now)
        greet_on_wave = getattr(setting, "greet_on_wave", True)
        by_hand = getattr(setting, "trigger", "approach") == "hand"
        best: Optional[_Candidate] = None
        for key, track in self._tracks.items():
            if now - track.last_seen > TRACK_GAP_S or track.distance is None:
                continue
            greeted = self._greeted.get(key)
            why = None
            # A walk-up or facing greeting is once per visit (greeted is
            # forgotten only once they have been out of view GREETED_GONE_S).
            if by_hand:
                why = self._hand_reason(key, track, now)
                if why is None:
                    continue
                if best is None or track.distance < best.distance:
                    best = _Candidate(key, why, track.distance, track.source or "?")
                continue
            if not overall_wait and greeted is None:
                if track.within_since is not None and track.last_seen - track.within_since >= WALK_UP_HOLD_S:
                    why = "walk_up"
                elif track.facing_since is not None and track.last_seen - track.facing_since >= FACING_HOLD_S:
                    why = "facing"
            waved = self._waved.get(key)
            if why is None and greet_on_wave and track.waving and (
                    greeted is None or now - greeted >= WAVE_AFTER_GREET_S) and (
                    waved is None or now - waved >= WAVE_REPEAT_S):
                why = "wave"
            if why is None:
                continue
            if best is None or track.distance < best.distance:
                best = _Candidate(key, why, track.distance, track.source or "?")
        return best

    def dance_clear(self, now: float) -> bool:
        """Everyone seen in the last DANCE_LOOKBACK_S is at least
        dance_min_distance_m away, read as if they were short. Anyone without
        a distance, or no frames at all, is not clear."""
        frames = [f for f in self._frames if now - f.received_at <= DANCE_LOOKBACK_S]
        if not frames:
            return False
        minimum = self._setting.dance_min_distance_m
        for frame in frames:
            for person in frame.people:
                distance, _source = distance_estimate(
                    person, self._camera, person_height_m=self._camera.short_person_height_m,
                    depth_lookup=self._depth_lookup)
                if distance is None or distance < minimum:
                    return False
        return True

    def tick(self) -> Optional[_Candidate]:
        """Decide, and fire a greeting if one is due. Returns what fired."""
        now = self._clock()
        fired = None
        if (self._setting.enabled and self._task is None and not self._greeting_active()
                and self._blocked_reason(now) is None):
            candidate = self._candidate(now)
            if candidate is not None:
                self._fire(candidate, now)
                fired = candidate
        self.refresh()
        return fired

    def _fire(self, candidate: _Candidate, now: float) -> None:
        setting = self._setting
        dance = setting.dance if setting.dance and self.dance_clear(now) else None
        self._greeted[candidate.key] = now
        self._greeted_seen[candidate.key] = now
        latest = self._latest
        for person in (latest.people if latest is not None else ()):
            if (latest.source, person.track_id) == candidate.key:
                self._greeted_at[candidate.key] = _feet(person)
        if candidate.why in ("wave", "hand"):
            self._waved[candidate.key] = now
        self._counters.last_reason = candidate.why
        self._counters.last_distance_m = round(candidate.distance, 1)
        self._last_greet_at = now
        self.last_distance_source = candidate.source
        params = {"clip_id": setting.clip_id, "dance": dance, "wave_seconds": GREETER_WAVE_S}
        logger.warning("Greeter: greeting track %s (trigger %s) at %.1f m (%s)%s", candidate.key[1], candidate.why,
                       candidate.distance, candidate.source,
                       f", then {dance}" if dance else (", no dance (someone is near, or unmeasured)"
                                                        if setting.dance else ""))
        self._task = asyncio.ensure_future(self._greet(params))

    async def _greet(self, params: dict) -> None:
        try:
            failure = await self._send_greet(params)
        except Exception as exc:  # noqa: BLE001 -- one failed greeting never stops the watcher
            failure = repr(exc)
        try:
            if failure is None:
                self._count_greeting()
            else:
                logger.warning("Greeter: the greeting did not complete: %s", failure)
        finally:
            self._task = None
            # The robot moved: every streak starts again.
            self._reset_streaks()
            self.refresh()

    def _count_greeting(self) -> None:
        at = self._wall()
        day = at.astimezone().date().isoformat()
        counters = self._counters
        if counters.day != day:
            counters.day, counters.greetings_today = day, 0
        counters.greetings_today += 1
        counters.last_greeted_at = at.astimezone(timezone.utc).isoformat()

    # -- status ------------------------------------------------------------

    def status(self):
        now = self._clock()
        setting = self._setting
        counters = self._counters
        today = self._wall().astimezone().date().isoformat()
        greetings_today = counters.greetings_today if counters.day == today else 0
        blocked = None
        if not setting.enabled:
            phase = "off"
        elif self._task is not None or self._greeting_active():
            phase = "greeting"
        else:
            blocked = self._blocked_reason(now)
            if blocked is not None:
                phase = "blocked"
            elif self._in_cooldown(now):
                phase = "cooldown"
            else:
                phase = "watching"
        return GreeterStatus(enabled=setting.enabled, phase=phase, blocked_reason=blocked,
                             last_greeted_at=counters.last_greeted_at, greetings_today=greetings_today,
                             setting=setting, **self._last_fields(counters))

    @staticmethod
    def _last_fields(counters: _Counters) -> dict:
        """last_reason / last_distance_m (0.0.39), only where shared/ has them:
        a device still on 0.0.38 builds its status without."""
        if "last_reason" not in GreeterStatus.model_fields or counters.last_reason is None:
            return {}
        return {"last_reason": counters.last_reason, "last_distance_m": counters.last_distance_m}

    def refresh(self) -> None:
        """Call on_change if the status differs from the one last reported
        (also the greeting routine's on_change: a Greet press is `greeting`)."""
        status = self.status()
        dumped = status.model_dump(mode="json")
        if dumped == self._published:
            return
        self._published = dumped
        listener = self.on_change
        if listener is not None:
            try:
                listener()
            except Exception:  # noqa: BLE001
                logger.exception("Greeter status listener failed")

    # -- running -----------------------------------------------------------

    def people_distances(self, max_age_s: float = FEED_STALE_S) -> Optional[List[Optional[float]]]:
        """Each person's distance estimate (None where there is none) in the
        latest frame, or None when there is no frame newer than `max_age_s`.
        For the walk's slowdown near people (nav_avoidance.PeopleSlow)."""
        latest = self._latest
        if latest is None or self._clock() - latest.received_at > max_age_s:
            return None
        return [distance_estimate(p, self._camera, depth_lookup=self._depth_lookup)[0] for p in latest.people]

    def nearest(self) -> Optional[Tuple[str, float, str]]:
        """(track id, metres, source) of the nearest person in the latest
        frame with a distance, or None. For measuring the camera (guide 19)."""
        latest = self._latest
        if latest is None:
            return None
        found = []
        for p in latest.people:
            distance, source = distance_estimate(p, self._camera, depth_lookup=self._depth_lookup)
            if distance is not None:
                found.append((distance, p.track_id, source))
        if not found:
            return None
        distance, track_id, source = min(found)
        return track_id, distance, source

    async def run(self, stop: asyncio.Event, port: int = FEED_PORT_DEFAULT, host: str = "127.0.0.1",
                  log_distances: bool = False) -> None:
        """Listen for perception's people on loopback UDP and tick until
        `stop`. A port that cannot be bound leaves Greeter mode blocked
        (feed_unavailable) and the bridge running."""
        loop = asyncio.get_running_loop()
        transport = None
        greeter = self

        class _Feed(asyncio.DatagramProtocol):
            def datagram_received(self, data, addr):  # noqa: D401 - asyncio protocol
                greeter.on_datagram(data)

        try:
            transport, _ = await loop.create_datagram_endpoint(_Feed, local_addr=(host, port))
            self._feed_problem = None
        except OSError as exc:
            self._feed_problem = str(exc)
            logger.error("Greeter: cannot listen for perception's people on %s:%s (%s) -- Greeter mode "
                         "stays blocked", host, port, exc)
        logged_at = 0.0
        try:
            while not stop.is_set():
                try:
                    self.tick()
                    # GREETER_LOG_DISTANCES: what the bridge makes of the
                    # nearest person, every 2 s, to measure the camera by.
                    if log_distances and self._clock() - logged_at >= 2.0:
                        logged_at = self._clock()
                        nearest = self.nearest()
                        if nearest is not None:
                            logger.info("Greeter: nearest person %s at %.2f m (%s)", *nearest)
                except Exception:  # noqa: BLE001 -- never kill the bridge's gather
                    logger.exception("Greeter tick failed")
                try:
                    await asyncio.wait_for(stop.wait(), TICK_S)
                except asyncio.TimeoutError:
                    pass
        finally:
            if transport is not None:
                transport.close()
