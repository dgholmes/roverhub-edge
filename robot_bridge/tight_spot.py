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

THE RULE (TightSpot; rewritten 2026-11-25). Tight when either:
  * a stuck-recovery walk holds (a `follow` line: going through an opening or
    backing out, the tight case by definition) -- at once; or
  * there is NO ROOM TO TURN -- a LETHAL cell of the local costmap inside the
    circle the body sweeps turning on the spot, TURN_RADIUS_M from base_link
    (the footprint's circumscribed radius hypot(0.38, 0.186) = 0.423 m plus
    TURN_PADDING_M) -- AND the robot either
      - NEEDS TO TURN: the route point TURN_LOOK_M along the path (from the
        path point nearest the robot) is more than NEED_TURN_RAD (~34 deg)
        off its heading, in the map frame; or
      - IS NOT GETTING ANYWHERE: it moved less than PROGRESS_MIN_M in a
        straight line (odom) over the last PROGRESS_WINDOW_S with a goal
        active.
    That must hold HOLD_S without a break before the switch (a tick without
    it restarts the timer).
Back to normal only once nothing has triggered for RELAX_S; any trigger
restarts that.

Why the second rule changed (2026-11-25, Pictlab 11:15, edge a14690b). The
tight controller was on for 65-90 % of legs 3-8 and the robot went sideways
on 33 % of its /cmd_vel and backwards on 20 % (~43 s). The main trigger was
the old "creeping" rule -- speed_cap's x0.4 held 2 s -- and speed_cap caps
whenever anything lies in the body's path within 1.5 m ahead, which in an
office is almost always. "No room to turn" alone is not tight either:
walking forward down an aisle narrower than the turning circle is exactly
what the forward-only controller does well. It needs the sideways and
backward moves only when it must turn and cannot, or when it is stuck where
it stands. So the speed-cap trigger is gone (and the relay no longer reads
/speed_limit), and no room to turn counts only with a need to turn or a
stall. Unknown evidence walks normally, as before: no path or no map pose is
no need to turn, no odom history is no stall.

Pure Python, no ROS and no numpy: the relay child (nav_relay_process.py)
feeds it, and the bridge imports the names.
"""
from __future__ import annotations

import math
import threading
from array import array
from collections import deque
from typing import Callable, Iterator, Optional, Sequence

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

# THE RULE's "needs to turn" (2026-11-25). The route point TURN_LOOK_M along
# the path is where the body is about to be: ~1.5 body lengths, past the
# corner the robot stands at but not round the next one. More than
# NEED_TURN_RAD (0.6 rad, ~34 deg) off the heading is a turn the forward-only
# controller has to make on the spot, which it cannot with something inside
# the turn circle. Less than that it walks the bend.
TURN_LOOK_M = 0.6
NEED_TURN_RAD = 0.6
# Closer to the robot than this, the route point gives no direction (the robot
# is on it -- the end of the path, all but arrived): no need to turn.
TURN_LOOK_MIN_M = 0.05
# THE RULE's "not getting anywhere": under PROGRESS_MIN_M in a straight line
# over PROGRESS_WINDOW_S. The slowest walk is the 0.09 m/s joy floor, 0.18 m
# in 2 s, so anything walking clears it; a robot jerking left-right on the
# spot or held behind a box does not.
PROGRESS_MIN_M = 0.10
PROGRESS_WINDOW_S = 2.0
# How long "no room to turn" with a need to turn or a stall must hold before
# the switch: ~2-3 decide ticks, so one grid in which the robot sways next to
# a box does not swap controllers, while a real tight spot still switches
# within half a second.
HOLD_S = 0.5
# How long every condition must have been clear before walking normally again.
# The local costmap arrives every ~0.6 s on rover-jetson (2026-11-24), so 3 s
# is ~5 grids in a row with room to turn: one grid that blinks clear as the
# robot sways beside a box does not flip MPPI back and forth.
RELAX_S = 3.0
# How often the relay decides. The local costmap changes at ~1.7 Hz; 5 Hz
# tracks the robot's own movement through the grid and along the path.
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
    """A Nav2 costmap as the decider reads it: a full OccupancyGrid (`data`,
    row 0 = lowest y; `origin` the (x, y, yaw) of cell (0, 0)'s lower-left
    corner in its own frame) with the OccupancyGridUpdates since it applied in
    order. The local costmap here (odom frame on the device); since
    2026-11-25 the global one too, for route_check.py (map frame, ~580k
    cells: updated in place, never rebuilt per tick)."""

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


# --- the route ahead (needs to turn; route_check.py walks it too) -------------


def _segments_from_nearest(path: Sequence[Sequence[float]], x: float,
                           y: float) -> "Iterator[tuple[float, tuple, tuple]]":
    """The path from its point nearest (x, y) onward, as segments (s0, a, b):
    a -> b, starting s0 metres of arc along from that nearest point (the
    first segment starts AT it). Nearest is over the segments, not just the
    vertices; a tie goes to the earlier one. A one-point path is one segment
    of length 0; an empty one yields nothing."""
    n = len(path)
    if n == 0:
        return
    if n == 1:
        p = (float(path[0][0]), float(path[0][1]))
        yield 0.0, p, p
        return
    best_d, best_i, best_p = math.inf, 0, (float(path[0][0]), float(path[0][1]))
    for i in range(n - 1):
        ax, ay = path[i][0], path[i][1]
        dx, dy = path[i + 1][0] - ax, path[i + 1][1] - ay
        seg = dx * dx + dy * dy
        t = 0.0 if seg == 0.0 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / seg))
        px, py = ax + t * dx, ay + t * dy
        d = (px - x) ** 2 + (py - y) ** 2
        if d < best_d:
            best_d, best_i, best_p = d, i, (px, py)
    s, a = 0.0, best_p
    for j in range(best_i + 1, n):
        b = (float(path[j][0]), float(path[j][1]))
        yield s, a, b
        s += math.dist(a, b)
        a = b


def points_along(path: Sequence[Sequence[float]], x: float, y: float, from_m: float, to_m: float,
                 step_m: float) -> "Iterator[tuple[float, tuple[float, float]]]":
    """(arc, (x, y)) every `step_m` of arc length along `path` from its point
    nearest (x, y), for arcs from `from_m` to `to_m` inclusive, in order. A
    path that ends inside that window ends with its last point."""
    if not step_m > 0:
        raise ValueError(f"step {step_m}")
    k, target = 0, from_m
    last_s = None
    end = None
    for s0, a, b in _segments_from_nearest(path, x, y):
        length = math.dist(a, b)
        s1 = s0 + length
        while target <= s1 + 1e-9 and target <= to_m + 1e-9:
            f = 0.0 if length == 0.0 else min(1.0, max(0.0, (target - s0) / length))
            yield target, (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]))
            last_s = target
            k += 1
            target = from_m + k * step_m
        if target > to_m + 1e-9:
            return
        end = (s1, b)
    if end is not None and end[0] >= from_m - 1e-9 and (last_s is None or end[0] > last_s + 1e-9):
        yield end


def point_ahead(path: Sequence[Sequence[float]], x: float, y: float,
                ahead_m: float) -> "tuple[float, float] | None":
    """The path point `ahead_m` of arc along from its point nearest (x, y);
    the path's end when less is left; None for an empty path."""
    last = None
    for s0, a, b in _segments_from_nearest(path, x, y):
        length = math.dist(a, b)
        if s0 + length >= ahead_m:
            f = 0.0 if length == 0.0 else max(0.0, (ahead_m - s0) / length)
            return a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])
        last = b
    return last


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def heading_error(path: "Sequence[Sequence[float]] | None", x: float, y: float, yaw: float,
                  look_m: float = TURN_LOOK_M) -> Optional[float]:
    """|angle| in radians between the robot's heading `yaw` and the bearing
    from (x, y) to the route point `look_m` ahead (point_ahead), all in the
    path's frame (map). None -- no need to turn known -- with no path, or with
    that point under TURN_LOOK_MIN_M away."""
    if not path:
        return None
    target = point_ahead(path, x, y, look_m)
    if target is None:
        return None
    dx, dy = target[0] - x, target[1] - y
    if math.hypot(dx, dy) < TURN_LOOK_MIN_M:
        return None
    return abs(_wrap(math.atan2(dy, dx) - yaw))


class Progress:
    """How far the robot got over the last PROGRESS_WINDOW_S, from odom
    positions fed each decide tick. Not thread-safe: the decide tick alone
    feeds and reads it."""

    def __init__(self, window_s: float = PROGRESS_WINDOW_S) -> None:
        self._window_s = window_s
        self._samples: deque = deque()

    def reset(self) -> None:
        """A goal began or ended: nothing before it says how this one goes."""
        self._samples.clear()

    def add(self, now: float, x: float, y: float) -> None:
        samples = self._samples
        samples.append((now, x, y))
        # Keep the newest sample at or before the window's start, and after.
        while len(samples) >= 2 and samples[1][0] <= now - self._window_s:
            samples.popleft()

    def moved(self, now: float) -> Optional[float]:
        """The straight-line distance between the position at the window's
        start and the newest, or None when unknown: no samples spanning the
        window yet (a goal younger than it, or odom just back), or none
        within the window's length of `now`."""
        samples = self._samples
        if not samples:
            return None
        t0, x0, y0 = samples[0]
        tn, xn, yn = samples[-1]
        if now - t0 < self._window_s - 1e-9 or now - tn > self._window_s:
            return None
        return math.hypot(xn - x0, yn - y0)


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

    def __init__(self, turn_radius_m: float = TURN_RADIUS_M, need_turn_rad: float = NEED_TURN_RAD,
                 progress_min_m: float = PROGRESS_MIN_M, hold_s: float = HOLD_S,
                 relax_s: float = RELAX_S) -> None:
        self._turn_radius_m = turn_radius_m
        self._need_turn_rad = need_turn_rad
        self._progress_min_m = progress_min_m
        self._hold_s = hold_s
        self._relax_s = relax_s
        self.reset()

    def reset(self) -> None:
        self.tight = False
        self.reason: Optional[str] = None
        self._hold_since: Optional[float] = None
        self._clear_since: Optional[float] = None

    @property
    def name(self) -> str:
        return FOLLOW_PATH_TIGHT if self.tight else FOLLOW_PATH

    def _no_room(self, clearance_m: Optional[float], heading_err_rad: Optional[float],
                 moved_m: Optional[float]) -> Optional[str]:
        """Why this tick has no room to turn AND a need to turn or a stall,
        or None."""
        if clearance_m is None or not clearance_m < self._turn_radius_m:
            return None
        needs = []
        if heading_err_rad is not None and heading_err_rad > self._need_turn_rad:
            needs.append(f"needs to turn {math.degrees(heading_err_rad):.0f} deg")
        if moved_m is not None and moved_m < self._progress_min_m:
            needs.append(f"not getting anywhere ({moved_m:.2f} m in {PROGRESS_WINDOW_S:g} s)")
        if not needs:
            return None
        return f"no room to turn: {clearance_m:.2f} m, " + ", ".join(needs)

    def why_tight(self, now: float, clearance_m: Optional[float], heading_err_rad: Optional[float],
                  moved_m: Optional[float], stuck: bool) -> Optional[str]:
        """Why this tick is a tight spot, or None. Feeds the hold timer, so
        call it once per tick (update() does)."""
        no_room = self._no_room(clearance_m, heading_err_rad, moved_m)
        if no_room is None:
            self._hold_since = None
        elif self._hold_since is None:
            self._hold_since = now
        if stuck:
            return "stuck-recovery walk"
        if no_room is not None and now - self._hold_since >= self._hold_s - 1e-9:
            return no_room
        return None

    def update(self, now: float, clearance_m: Optional[float], heading_err_rad: Optional[float],
               moved_m: Optional[float], stuck: bool) -> "tuple[str, str] | None":
        """`clearance_m`: the nearest lethal cell's distance from base_link
        when one lies within the turn circle, else None (none there, or no
        fresh costmap: unknown walks normally, as before this existed).
        `heading_err_rad`: heading_error() now, None when unknown (no path, no
        map pose). `moved_m`: Progress.moved() now, None when unknown (no goal,
        no odom history). `stuck`: a stuck-recovery walk holds."""
        why = self.why_tight(now, clearance_m, heading_err_rad, moved_m, stuck)
        if why is not None:
            self._clear_since = None
            if self.tight:
                return None
            self.tight, self.reason = True, why
            return FOLLOW_PATH_TIGHT, why
        if not self.tight:
            return None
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

    def decide(self, now: float, clearance_m: Optional[float], heading_err_rad: Optional[float],
               moved_m: Optional[float], stuck: bool) -> None:
        """One decide tick (DECIDE_HZ); the evidence is TightSpot.update's.
        Does nothing while the tight controller is not known to exist."""
        with self._lock:
            if not self.available:
                return
            change = self._decider.update(now, clearance_m, heading_err_rad, moved_m, stuck)
            if change is not None:
                self._send(*change)

    def release(self) -> None:
        """The relay is ending: leave FOLLOW_PATH latched for the tree."""
        with self._lock:
            self._make_safe("relay ending")
