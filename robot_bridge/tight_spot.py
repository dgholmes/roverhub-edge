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

THE RULE (TightSpot). Tight at once when any of:
  * no room to turn: a LETHAL cell of the local costmap lies inside the circle
    the body sweeps turning on the spot -- TURN_RADIUS_M from base_link, the
    footprint's circumscribed radius hypot(0.38, 0.186) = 0.423 m plus
    TURN_PADDING_M. The robot cannot turn where it stands, so a forward-only
    controller can only jerk.
  * creeping: speed_cap has held /speed_limit at CAP_TIGHT_PERCENT (something
    in the body's path within 1.5 m) for CAP_TIGHT_S.
  * a stuck-recovery walk (a `follow` line: going through an opening or
    backing out, the tight case by definition).
Back to normal only once none has held for RELAX_S; any return restarts that.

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

# speed_cap's x0.4 (nav2_quad.yaml speed_cap.speed_limit_percent). A cap at or
# under this, held CAP_TIGHT_S, is creeping past something. speed_cap repeats
# its answer every second, so one older than SPEED_LIMIT_MAX_AGE_S is a
# speed_cap that has gone, not a cap still on.
CAP_TIGHT_PERCENT = 40.0
CAP_TIGHT_S = 2.0
SPEED_LIMIT_MAX_AGE_S = 3.0
# How long every condition must have been clear before walking normally again.
# The local costmap arrives every ~0.6 s on rover-jetson (2026-11-24), so 3 s
# is ~5 grids in a row with room to turn: one grid that blinks clear as the
# robot sways beside a box does not flip MPPI back and forth.
RELAX_S = 3.0
# How often the relay decides. The local costmap changes at ~1.7 Hz and
# speed_cap at 1 Hz; 5 Hz tracks the robot's own movement through the grid.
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


def speed_cap_tight(limit: "tuple[bool, float, float] | None", now: float) -> bool:
    """Whether the newest /speed_limit -- (percentage, speed_limit, arrival
    time) or None -- is speed_cap's creeping cap, and recent enough to be on.
    0 is "no limit" (nav2_msgs/SpeedLimit), and an absolute cap is not
    speed_cap's."""
    if limit is None:
        return False
    percentage, value, arrived = limit
    if now - arrived > SPEED_LIMIT_MAX_AGE_S:
        return False
    return bool(percentage) and 0.0 < value <= CAP_TIGHT_PERCENT + 1e-6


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

    def __init__(self, turn_radius_m: float = TURN_RADIUS_M, cap_tight_s: float = CAP_TIGHT_S,
                 relax_s: float = RELAX_S) -> None:
        self._turn_radius_m = turn_radius_m
        self._cap_tight_s = cap_tight_s
        self._relax_s = relax_s
        self.reset()

    def reset(self) -> None:
        self.tight = False
        self.reason: Optional[str] = None
        self._cap_since: Optional[float] = None
        self._clear_since: Optional[float] = None

    @property
    def name(self) -> str:
        return FOLLOW_PATH_TIGHT if self.tight else FOLLOW_PATH

    def why_tight(self, now: float, clearance_m: Optional[float], capped: bool, stuck: bool) -> Optional[str]:
        """Why this tick is a tight spot, or None. Feeds the cap's timer, so
        call it once per tick (update() does)."""
        if capped:
            if self._cap_since is None:
                self._cap_since = now
        else:
            self._cap_since = None
        if stuck:
            return "stuck-recovery walk"
        if clearance_m is not None and clearance_m < self._turn_radius_m:
            return f"no room to turn: {clearance_m:.2f} m"
        if self._cap_since is not None and now - self._cap_since >= self._cap_tight_s:
            return f"creeping: speed cap {CAP_TIGHT_PERCENT:g} % for {now - self._cap_since:.1f} s"
        return None

    def update(self, now: float, clearance_m: Optional[float], capped: bool,
               stuck: bool) -> "tuple[str, str] | None":
        """`clearance_m`: the nearest lethal cell's distance from base_link
        when one lies within the turn circle, else None (none there, or no
        fresh costmap: unknown walks normally, as before this existed).
        `capped`: speed_cap_tight now. `stuck`: a stuck-recovery walk holds."""
        why = self.why_tight(now, clearance_m, capped, stuck)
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

    def decide(self, now: float, clearance_m: Optional[float], capped: bool, stuck: bool) -> None:
        """One decide tick (DECIDE_HZ). Does nothing while the tight
        controller is not known to exist."""
        with self._lock:
            if not self.available:
                return
            change = self._decider.update(now, clearance_m, capped, stuck)
            if change is not None:
                self._send(*change)

    def release(self) -> None:
        """The relay is ending: leave FOLLOW_PATH latched for the tree."""
        with self._lock:
            self._make_safe("relay ending")
