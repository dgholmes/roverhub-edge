"""Which Nav2 controller walks now: the normal one, or the tight-space one.

WHY (2026-11-24). With reverse and sideways steps on (NAV_REVERSE, NAV_STRAFE)
Pictlab's 7-waypoint run on rover-jetson finished -- all 7 legs, no takeover,
2:15 -- but MPPI used them to cruise: sideways on 33-68 % of every leg, a mean
16-47 deg between heading and motion, 17 s of asking to reverse, and a
+-0.2 m snake down the corridor. Earlier that day, with both off, the robot
jerked left-right on the spot at a leg start in a tight place instead of
backing out, and stuck behind a box the operator then walked it past. So
sideways and reverse are wanted where there is no room, and nowhere else.

THE CONTRACT with nav_stack (do not change it from this side). With reverse
or sideways on, controller_server loads two controllers: FOLLOW_PATH
(forward-only, the normal walk) and FOLLOW_PATH_TIGHT (may step sideways
and/or reverse). With both off only FOLLOW_PATH exists. The behaviour tree's
ControllerSelector reads CONTROLLER_SELECTOR_TOPIC (std_msgs/String) and
defaults to FOLLOW_PATH. Humble 1.1.20's ControllerSelector subscribes
KeepLast(1), reliable, transient local (controller_selector_node.cpp at tag
1.1.20; the device runs ros-humble-nav2-behavior-tree 1.1.20), and its
FollowPath node re-sends the goal when controller_id changes, so a switch
takes effect mid-walk.

THE RULE (TightSpot). Tight when either:
  * no room to turn, while the robot is not walking: a LETHAL cell of the
    local costmap lies inside the circle the body sweeps turning on the spot
    -- TURN_RADIUS_M from base_link, the footprint's circumscribed radius
    hypot(0.38, 0.186) = 0.423 m plus TURN_PADDING_M -- and the robot walks
    forward under TIGHT_WALKING_MPS, both held for TIGHT_ENTER_S. The robot
    cannot turn where it stands, so a forward-only controller can only jerk.
  * a stuck-recovery walk (a `follow` line: going through an opening or
    backing out, the tight case by definition) -- at once.
Back to normal only once neither has held for RELAX_S, where clear means the
nearest lethal cell at TURN_RADIUS_M + TIGHT_EXIT_MARGIN_M or beyond (or none
there); any return restarts that.

WHY NOT AT ONCE ANY MORE (2026-12-07). Walking straight past a desk with
under ~0.26 m beside the body puts a lethal cell inside the turn circle with
nothing wrong: the forward walker is doing its job. In the office, with
furniture moved, the circle read 0.41-0.44 m again and again and the relay
flipped FollowPath <-> FollowPathTight every few seconds -- half of a clean
8.9 m corridor leg in the tight controller, and 88-100 % of the legs that
stalled, where it asked for reverse the robot cannot step at (Pictlab route
6, 2026-12-07 14:55). Not turning-room alone, then, but turning-room while
the robot has stopped making way: what a robot boxed in looks like, in any
room. Every number here is the robot's own (its footprint, its slowest step),
none is a site's.

NOT "creeping" any more (removed 2026-11-25). Until then speed_cap's x0.4
held 2 s also counted as tight. But speed_cap slows the robot whenever
anything is in the body's path within 1.5 m -- nearly always in an office --
so on the 2026-11-25 11:15 Pictlab run (rover-jetson, edge a14690b) it held
FollowPathTight on 65-90 % of most legs, and the run was 33 % sideways and
20 % reverse. Something ahead is the forward controller's job, slowed by the
cap: it is not a reason to step sideways.

Pure Python, no ROS and no numpy: the relay child (nav_relay_process.py)
feeds it, and the bridge imports the names.
"""
from __future__ import annotations

import math
import threading
from array import array
from typing import Callable, Optional, Sequence

FOLLOW_PATH = "FollowPath"
FOLLOW_PATH_TIGHT = "FollowPathTight"
CONTROLLER_NAMES = (FOLLOW_PATH, FOLLOW_PATH_TIGHT)
CONTROLLER_SELECTOR_TOPIC = "/controller_selector"
# controller_server's own parameter service, and the parameter that lists its
# controllers. Humble's rclpy has no parameter client (rclpy.parameter_client
# is missing on rover-jetson, 2026-11-24), so the service is called directly.
CONTROLLER_PARAMS_SERVICE = "/controller_server/get_parameters"
CONTROLLER_PLUGINS_PARAM = "controller_plugins"
# rcl_interfaces/msg/ParameterType.PARAMETER_STRING_ARRAY
PARAMETER_STRING_ARRAY = 9

# nav2_quad.yaml's footprint (base_link), and the global costmap's padding.
FOOTPRINT = ((0.38, 0.186), (0.38, -0.186), (-0.38, -0.186), (-0.38, 0.186))
TURN_PADDING_M = 0.025
TURN_RADIUS_M = round(max(math.hypot(x, y) for x, y in FOOTPRINT) + TURN_PADDING_M, 3)  # 0.448
# Nav2 writes lethal (254) as 100 on its OccupancyGrid; 99 is the inscribed
# ring and below that inflation, neither of which is a thing.
LETHAL = 100

# "Not walking": measured forward speed (foot odometry, the relay's averaged
# report) under this. Twice joy_trim.NAV_FORWARD_RESUME_MPS, the slowest step
# the robot takes: a robot doing less than two of its slowest steps' worth is
# not walking past anything. Unknown (no fresh report) counts as not walking,
# as before this existed.
TIGHT_WALKING_MPS = 0.14
# How long no-room-while-not-walking must hold before switching: five decide
# ticks, so one costmap that blinks a cell into the circle does not switch.
TIGHT_ENTER_S = 1.0
# Clear, once tight, means this much beyond TURN_RADIUS_M: one costmap cell
# (0.05 m), so a clearance hovering at the radius does not flip back and forth.
TIGHT_EXIT_MARGIN_M = 0.05

# THE REAR BOX (2026-12-07; tight_moves.py BACKWARD). A backward step goes to
# the robot only while no LETHAL cell of the local costmap lies in this box
# behind the body, in base_link: from the tail (FOOTPRINT's -0.38) back
# REAR_CLEAR_M, and the body's half-width plus REAR_SIDE_MARGIN_M either side.
# 0.35 m: the stop from backwards 0.30 m/s took 0.11-0.17 m (2026-11-24,
# supervised), plus one decide tick at the 0.22 m/s step (0.044 m), plus two
# costmap cells. What it cannot see: the local costmap's obstacles behind the
# robot come from the back scan (74 deg, 3.5 m); something low behind and to
# the side is not in it (nav_stack/config/reverse.yaml).
REAR_CLEAR_M = 0.35
REAR_SIDE_MARGIN_M = 0.05
_TAIL_X = min(x for x, _ in FOOTPRINT)
_HALF_WIDTH = max(abs(y) for _, y in FOOTPRINT)
REAR_BOX = (_TAIL_X - REAR_CLEAR_M, _TAIL_X, -(_HALF_WIDTH + REAR_SIDE_MARGIN_M),
            _HALF_WIDTH + REAR_SIDE_MARGIN_M)   # x_min, x_max, y_min, y_max
# The relay says the rear again at least this often, changed or not.
REAR_REPEAT_S = 0.5

# TURN ROOM (2026-12-08; tight_moves.Turnaround). The bridge turns the robot on
# the spot briskly at a turnaround only while no LETHAL cell of the local
# costmap lies within this radius of base_link: the circle the body sweeps
# turning (TURN_RADIUS_M) plus TURN_ROOM_MARGIN_M for the drift of a quad
# turning on the spot -- 0.01-0.10 m/s of forward and backward slip measured
# while turning in place (office, 2026-12-08) -- and one decide tick. With
# nothing there, how fast it turns cannot touch anything.
TURN_ROOM_MARGIN_M = 0.10
TURN_ROOM_RADIUS_M = round(TURN_RADIUS_M + TURN_ROOM_MARGIN_M, 3)  # 0.548


def rear_line(clear: bool, turn_room: bool = False) -> dict:
    """The relay's `rear` line: whether REAR_BOX is clear, and whether the
    circle of TURN_ROOM_RADIUS_M is (unknown is neither)."""
    return {"rear": {"clear": bool(clear), "turn_room": bool(turn_room)}}


# -- when the steering finds no move (2026-12-07) --------------------------------------
#
# MPPI reports "Optimizer fail to compute path" when every trajectory it
# samples touches an obstacle; the follow aborts, and the tree waits 5 s
# (MARK_LIFETIME_S) before planning again, so a person who stepped in front
# has walked off. The office walk of 2026-12-07 17:21 did that 5 times in a
# row with the robot 0.21 m from a desk and nothing moving: 21.6 s of a 53 s
# leg with no command at all. So the relay reads controller_server's log for
# that failure and tells the bridge, with whether the robot is BOXED IN
# (something inside its turn circle, TURN_RADIUS_M). Boxed in, the bridge
# steps back if the rear is clear (tight_moves.Escape) and then asks the relay
# to skip the wait; with room to turn the first failure is retried after
# QUICK_RETRY_S and a repeat keeps the wait, for the person (2026-12-22).
STEERING_FAILED_NODE = "controller_server"
STEERING_FAILED_TEXT = "Optimizer fail to compute path"
# The skip reaches the tree through Humble's IsBatteryLow condition, the one
# built-in condition that reads a topic: SUCCESS while the latest
# sensor_msgs/BatteryState on battery_topic has percentage <= min_battery.
# The relay publishes 1.0 (do not skip) and, for SKIP_WAIT_PULSE_S after the
# bridge asks, 0.0. It is not a battery; the topic name says what it is.
SKIP_WAIT_TOPIC = "/nav_recovery/skip_wait"
SKIP_WAIT_MIN = 0.5            # the tree's min_battery: 0.0 skips, 1.0 does not
# 1.0 s until 2026-12-22: ReactiveFallback reads the flag on every tick, so
# one ask skipped EVERY wait inside the pulse -- at 16:55:08 seven failures in
# 0.7 s, six rounds and the goal gone. Now 0.5 s (five publishes; the tree
# ticks every 10 ms), and the relay ends the pulse when the retry it bought
# starts (is_follow_started) and at any steering failure (SkipWait.cancel):
# one ask, one wait.
SKIP_WAIT_PULSE_S = 0.5
SKIP_WAIT_REPEAT_S = 0.1
# How old the relay's last turn-circle check may be to say "boxed in".
BOXED_IN_FRESH_S = 1.0


def is_steering_failure(node_name: str, text: str) -> bool:
    """Whether a /rosout entry is controller_server's no-move failure."""
    return node_name.lstrip("/").split(".")[-1] == STEERING_FAILED_NODE and STEERING_FAILED_TEXT in text


# controller_server logs this when it takes a follow goal: the tree's wait is
# over (it ran out or was skipped) and a retry has begun. The relay ends the
# skip pulse here, 30-150 ms BEFORE that retry can fail (2026-12-22 16:55:08),
# where ending it on the failure itself would race the tree, which reads the
# flag within 10 ms of the abort.
FOLLOW_STARTED_TEXT = "Received a goal, begin computing control effort"


def is_follow_started(node_name: str, text: str) -> bool:
    """Whether a /rosout entry is controller_server taking a follow goal."""
    return node_name.lstrip("/").split(".")[-1] == STEERING_FAILED_NODE and FOLLOW_STARTED_TEXT in text


def steering_failed_line(boxed_in: bool) -> dict:
    """The relay's `steering_failed` line."""
    return {"steering_failed": {"boxed_in": bool(boxed_in)}}


class SkipWait:
    """The skip flag's value over time: 0.0 (skip) for SKIP_WAIT_PULSE_S after
    request(), else 1.0. A pulse, not a latch: a later failure of another
    kind must find the wait in place."""

    def __init__(self) -> None:
        self._until = -math.inf
        self.requests = 0

    def request(self, now: float) -> None:
        self._until = now + SKIP_WAIT_PULSE_S
        self.requests += 1

    def cancel(self) -> None:
        """The retry this pulse bought has started, or a new failure came:
        the pulse is spent, and the next wait stands until the bridge asks."""
        self._until = -math.inf

    def value(self, now: float) -> float:
        return 0.0 if now < self._until else 1.0


# How long every condition must have been clear before walking normally again.
# The local costmap arrives every ~0.6 s on rover-jetson (2026-11-24), so 3 s
# is ~5 grids in a row with room to turn: one grid that blinks clear as the
# robot sways beside a box does not flip MPPI back and forth.
RELAX_S = 3.0
# How often the relay decides. The local costmap changes at ~1.7 Hz;
# 5 Hz tracks the robot's own movement through the grid.
DECIDE_HZ = 5.0
# Discovery (ControllerChoice.should_ask): whether controller_server is up is
# looked at once a second (a graph lookup, no traffic); its controllers are
# asked as soon as it is, again every DISCOVERY_EVERY_S until answered, and
# again after it goes and comes back (the nav stack restarted, perhaps with
# other settings). An ask unanswered after DISCOVERY_CALL_S is dropped.
DISCOVERY_CHECK_HZ = 1.0
DISCOVERY_EVERY_S = 10.0
DISCOVERY_CALL_S = 5.0


class LocalGrid:
    """Nav2's local costmap as the decider reads it: a full OccupancyGrid
    (`data`, row 0 = lowest y; `origin` the (x, y, yaw) of cell (0, 0)'s
    lower-left corner in its own frame, odom on the device) with the
    OccupancyGridUpdates since it applied in order."""

    def __init__(self, data, width: int, height: int, resolution: float, origin: Sequence[float]) -> None:
        if width <= 0 or height <= 0 or len(data) != width * height or not resolution > 0:
            raise ValueError(f"costmap {width} x {height} with {len(data)} cells")
        self.cells = array("b", data)
        self.width, self.height = int(width), int(height)
        self.resolution = float(resolution)
        self.origin = tuple(float(v) for v in origin)

    def apply_update(self, x: int, y: int, width: int, height: int, data) -> bool:
        """Overwrite the rectangle an update carries; False (and nothing
        changed) when it does not fit."""
        if (x < 0 or y < 0 or width <= 0 or height <= 0 or x + width > self.width
                or y + height > self.height or len(data) != width * height):
            return False
        rows = array("b", data)
        for r in range(height):
            start = (y + r) * self.width + x
            self.cells[start:start + width] = rows[r * width:(r + 1) * width]
        return True

    def lethal_in_box(self, x: float, y: float, yaw: float, box: Sequence[float]) -> bool:
        """Whether any LETHAL cell's centre lies in `box` (x_min, x_max,
        y_min, y_max), a rectangle in the frame of a body at (x, y, yaw) --
        all in the grid's frame. Only the cells under the box's bounding
        square are looked at."""
        bx0, bx1, by0, by1 = box
        cb, sb = math.cos(yaw), math.sin(yaw)
        corners = [(x + px * cb - py * sb, y + px * sb + py * cb)
                   for px in (bx0, bx1) for py in (by0, by1)]
        ox, oy, oyaw = self.origin
        c, s = math.cos(oyaw), math.sin(oyaw)
        res = self.resolution
        gxs = [(cx - ox) * c + (cy - oy) * s for cx, cy in corners]
        gys = [-(cx - ox) * s + (cy - oy) * c for cx, cy in corners]
        col0 = max(0, int(math.floor(min(gxs) / res)))
        col1 = min(self.width - 1, int(math.floor(max(gxs) / res)))
        row0 = max(0, int(math.floor(min(gys) / res)))
        row1 = min(self.height - 1, int(math.floor(max(gys) / res)))
        cells, width = self.cells, self.width
        for row in range(row0, row1 + 1):
            base = row * width
            for col in range(col0, col1 + 1):
                if cells[base + col] != LETHAL:
                    continue
                # The cell's centre, grid frame -> the grid's parent frame -> body.
                gx, gy = (col + 0.5) * res, (row + 0.5) * res
                wx, wy = ox + gx * c - gy * s, oy + gx * s + gy * c
                dx, dy = wx - x, wy - y
                px, py = dx * cb + dy * sb, -dx * sb + dy * cb
                if bx0 <= px <= bx1 and by0 <= py <= by1:
                    return True
        return False

    def nearest_lethal(self, x: float, y: float, radius_m: float) -> Optional[float]:
        """The distance from (x, y) -- in the grid's frame -- to the centre of
        the nearest LETHAL cell within `radius_m`, or None when there is none.
        Only the cells of the square round the circle are looked at: ~19 x 19
        at 0.05 m for TURN_RADIUS_M, not the 120 x 120 grid."""
        ox, oy, oyaw = self.origin
        c, s = math.cos(oyaw), math.sin(oyaw)
        # (x, y) in the grid's own axes, metres from cell (0, 0)'s corner.
        gx = (x - ox) * c + (y - oy) * s
        gy = -(x - ox) * s + (y - oy) * c
        res = self.resolution
        col0 = max(0, int(math.floor((gx - radius_m) / res)))
        col1 = min(self.width - 1, int(math.floor((gx + radius_m) / res)))
        row0 = max(0, int(math.floor((gy - radius_m) / res)))
        row1 = min(self.height - 1, int(math.floor((gy + radius_m) / res)))
        best_sq = radius_m * radius_m
        found = False
        cells, width = self.cells, self.width
        for row in range(row0, row1 + 1):
            dy = (row + 0.5) * res - gy
            base = row * width
            for col in range(col0, col1 + 1):
                if cells[base + col] != LETHAL:
                    continue
                dx = (col + 0.5) * res - gx
                d_sq = dx * dx + dy * dy
                if d_sq <= best_sq:
                    best_sq, found = d_sq, True
        return math.sqrt(best_sq) if found else None


def plugin_names(values) -> list:
    """The controller names from a GetParameters answer for
    CONTROLLER_PLUGINS_PARAM: the string array, or [] for a parameter that is
    not set or not a string array."""
    if not values:
        return []
    value = values[0]
    if getattr(value, "type", None) != PARAMETER_STRING_ARRAY:
        return []
    return [str(name) for name in value.string_array_value]


class TightSpot:
    """THE RULE in the module doc. update() takes this tick's evidence and
    returns the new controller's name and why when the choice changes, else
    None."""

    def __init__(self, turn_radius_m: float = TURN_RADIUS_M, relax_s: float = RELAX_S,
                 enter_s: float = TIGHT_ENTER_S, walking_mps: float = TIGHT_WALKING_MPS,
                 exit_margin_m: float = TIGHT_EXIT_MARGIN_M) -> None:
        self._turn_radius_m = turn_radius_m
        self._relax_s = relax_s
        self._enter_s = enter_s
        self._walking_mps = walking_mps
        self._exit_margin_m = exit_margin_m
        self.reset()

    def reset(self) -> None:
        self.tight = False
        self.reason: Optional[str] = None
        self._clear_since: Optional[float] = None
        self._boxed_since: Optional[float] = None

    @property
    def name(self) -> str:
        return FOLLOW_PATH_TIGHT if self.tight else FOLLOW_PATH

    def why_tight(self, clearance_m: Optional[float], stuck: bool,
                  forward_mps: Optional[float] = None) -> Optional[str]:
        """Why this tick is evidence of a tight spot, or None. No room to turn
        counts only while the robot is not walking (TIGHT_WALKING_MPS);
        TightSpot.update() also wants it held for TIGHT_ENTER_S."""
        if stuck:
            return "stuck-recovery walk"
        if clearance_m is not None and clearance_m < self._turn_radius_m:
            if forward_mps is not None and forward_mps >= self._walking_mps:
                return None
            return f"no room to turn: {clearance_m:.2f} m"
        return None

    def _clear(self, clearance_m: Optional[float]) -> bool:
        return clearance_m is None or clearance_m >= self._turn_radius_m + self._exit_margin_m

    def update(self, now: float, clearance_m: Optional[float],
               stuck: bool, forward_mps: Optional[float] = None) -> "tuple[str, str] | None":
        """`clearance_m`: the nearest lethal cell's distance from base_link
        when one lies within the turn circle, else None (none there, or no
        fresh costmap: unknown walks normally, as before this existed).
        `stuck`: a stuck-recovery walk holds. `forward_mps`: the robot's
        measured forward speed, None when unknown (counts as not walking)."""
        why = self.why_tight(clearance_m, stuck, forward_mps)
        if self.tight:
            if why is not None or not self._clear(clearance_m):
                self._clear_since = None
                return None
        else:
            if why is None:
                self._boxed_since = None
                return None
            if not stuck:
                if self._boxed_since is None:
                    self._boxed_since = now
                if now - self._boxed_since < self._enter_s - 1e-6:  # float slack
                    return None
            self._boxed_since = None
            self._clear_since = None
            self.tight, self.reason = True, why
            return FOLLOW_PATH_TIGHT, why
        if self._clear_since is None:
            self._clear_since = now
        if now - self._clear_since < self._relax_s:
            return None
        self.tight, self.reason = False, f"clear for {self._relax_s:g} s"
        self._clear_since = None
        return FOLLOW_PATH, self.reason


def controller_line(name: str, available: bool, why: Optional[str]) -> dict:
    """The relay's `controller` line: the controller the tree is told to use,
    whether FOLLOW_PATH_TIGHT exists, and why."""
    return {"controller": {"name": name, "available": bool(available), "why": why}}


class ControllerChoice:
    """The relay's side of THE CONTRACT: what controller_server offers, what
    the tree is told, and what is reported. `publish(name)` sends one
    CONTROLLER_SELECTOR_TOPIC message, `emit(obj)` writes a stdout line,
    `note(text)` a journal line. Thread-safe: discovery answers, the decide
    tick and the stdin thread (follow_controller_id) all call in.

    Nothing is ever published until FOLLOW_PATH_TIGHT has been seen: with it
    absent the tree's default is FOLLOW_PATH already. Once something has been
    published, the selector is latched (transient local), so whenever the
    tight controller stops being known -- controller_server gone, or back
    without it -- FOLLOW_PATH is published first: a navigator started later
    must never be handed a controller that does not exist."""

    def __init__(self, publish: Callable[[str], None], emit: Callable[[dict], None],
                 note: Callable[[str], None], decider: Optional[TightSpot] = None) -> None:
        self._publish = publish
        self._emit = emit
        self._note = note
        self._decider = decider if decider is not None else TightSpot()
        self._lock = threading.RLock()
        # None until controller_server has answered; then whether it has
        # FOLLOW_PATH_TIGHT, until it goes.
        self.available: Optional[bool] = None
        self._answered = False
        self._asked_at: Optional[float] = None
        # The last name published, None before the first.
        self.published: Optional[str] = None

    @property
    def current(self) -> str:
        """The controller the tree is using as far as this side knows."""
        with self._lock:
            return self.published or FOLLOW_PATH

    def follow_controller_id(self) -> str:
        """The controller a stuck-recovery walk (a FollowPath action goal,
        not through the tree) asks for."""
        with self._lock:
            return FOLLOW_PATH_TIGHT if self.available else FOLLOW_PATH

    def should_ask(self, now: float, server_ready: bool) -> bool:
        """Whether to ask controller_server for its controllers now (the
        discovery tick, DISCOVERY_CHECK_HZ). A server that has gone since it
        answered is handled here (server_gone)."""
        with self._lock:
            if not server_ready:
                if self._answered:
                    self.server_gone()
                return False
            if self._answered:
                return False
            if self._asked_at is not None and now - self._asked_at < DISCOVERY_EVERY_S:
                return False
            self._asked_at = now
            return True

    def _send(self, name: str, why: Optional[str]) -> None:
        try:
            self._publish(name)
        except Exception as exc:  # noqa: BLE001 -- the parent must hear about it
            self._emit({"error": f"controller selector publish failed: {exc!r}"})
            return
        self.published = name
        self._emit(controller_line(name, bool(self.available), why))
        self._note(f"controller {name} ({why})" if why else f"controller {name}")

    def _make_safe(self, why: str) -> None:
        """Latch FOLLOW_PATH if anything else is latched."""
        if self.published is not None and self.published != FOLLOW_PATH:
            self._send(FOLLOW_PATH, why)

    def plugins(self, names: Sequence[str]) -> None:
        """controller_server's answer: the names in controller_plugins."""
        with self._lock:
            had = self.available
            self._answered = True
            self.available = FOLLOW_PATH_TIGHT in names
            if self.available:
                # (Re)discovered: say once what the tree is to use now.
                self._send(self._decider.name, "found " + ", ".join(names))
                return
            self._decider.reset()
            self._make_safe(f"no {FOLLOW_PATH_TIGHT} any more")
            if had is not False:
                self._emit(controller_line(FOLLOW_PATH, False, f"controller_server has {', '.join(names) or 'none'}"))
                self._note(f"no {FOLLOW_PATH_TIGHT} (controller_server has {', '.join(names) or 'none'}): "
                           f"always {FOLLOW_PATH}")

    def server_gone(self) -> None:
        """controller_server has gone (the nav stack stopped or restarts)."""
        with self._lock:
            was = self.available
            self._answered = False
            self._asked_at = None
            self.available = None
            self._decider.reset()
            self._make_safe("controller_server gone")
            if was:
                self._emit(controller_line(FOLLOW_PATH, False, "controller_server gone"))
                self._note("controller_server gone; controllers asked again when it is back")

    def decide(self, now: float, clearance_m: Optional[float], stuck: bool,
               forward_mps: Optional[float] = None) -> None:
        """One decide tick (DECIDE_HZ). Does nothing while the tight
        controller is not known to exist."""
        with self._lock:
            if not self.available:
                return
            change = self._decider.update(now, clearance_m, stuck, forward_mps)
            if change is not None:
                self._send(*change)

    def release(self) -> None:
        """The relay is ending: leave FOLLOW_PATH latched for the tree."""
        with self._lock:
            self._make_safe("relay ending")
