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
  * a stuck-recovery walk (a `follow` line: going through an opening or
    backing out, the tight case by definition).
Back to normal only once none has held for RELAX_S; any return restarts that.

NOT "creeping" any more (removed 2026-11-25). Until then speed_cap's x0.4
held 2 s also counted as tight. But speed_cap slows the robot whenever
anything is in the body's path within 1.5 m -- nearly always in an office --
so on the 2026-11-25 11:15 Pictlab run (rover-jetson, edge a14690b) it held
FollowPathTight on 65-90 % of most legs, and the run was 33 % sideways and
20 % reverse. Something ahead is the forward controller's job, slowed by the
cap: it is not a reason to step sideways.

HANDING BACK (2026-11-25). Since 2026-11-25 FOLLOW_PATH is Nav2's rotation
shim in front of MPPI: it turns on the spot to face a route before walking
it. Switching controllers makes the tree hand FOLLOW_PATH the SAME route it
was following, and the shim (Humble 1.1.20) aims at the route point
SHIM_SAMPLE_M from the route's START -- which, after the robot has walked
past it in tight mode, lies behind the robot. On the 2026-11-25 18:51
Pictlab run that turned the robot ~180 deg away from its route and MPPI
turned it back: twice, ~30 s, one leg stuck ("no progress") and one
refused. So when RELAX_S has passed, the decider asks the relay which way
the shim would turn on the route it would hand over (shim_turn); a turn
holds FOLLOW_PATH_TIGHT until a route that starts ahead arrives (the next
plan) or the goal ends. Asked only then, so it costs one transform lookup
per tick only while a hand-back is due.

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

# How long every condition must have been clear before walking normally again.
# The local costmap arrives every ~0.6 s on rover-jetson (2026-11-24), so 3 s
# is ~5 grids in a row with room to turn: one grid that blinks clear as the
# robot sways beside a box does not flip MPPI back and forth.
RELAX_S = 3.0
# How often the relay decides. The local costmap changes at ~1.7 Hz;
# 5 Hz tracks the robot's own movement through the grid.
DECIDE_HZ = 5.0
# FOLLOW_PATH's rotation shim (nav_stack/config/controller_mppi.yaml,
# forward_sampling_distance and angular_dist_threshold; HANDING BACK).
# tests/test_tight_spot.py pins them to the yaml.
SHIM_SAMPLE_M = 0.5
SHIM_ENGAGE_RAD = 0.6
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


def shim_turn(path_xy: Sequence[Sequence[float]], robot: Sequence[float],
              sample_m: float = SHIM_SAMPLE_M, engage_rad: float = SHIM_ENGAGE_RAD
              ) -> Optional[float]:
    """The turn on the spot (rad, + = left) FOLLOW_PATH's rotation shim would
    start if handed `path_xy` now, or None when it would not turn (or there
    is no route to judge). `path_xy` and `robot` (x, y, yaw) in one frame.

    Exactly the shim's own test (Humble 1.1.20, rotation_shim_controller.cpp
    getSampledPathPt): the first route point at least `sample_m` from the
    route's FIRST point -- not from the robot -- and the bearing to it from
    the robot, against the robot's heading. Beyond `engage_rad` the shim
    turns. A route with no point that far: its last point."""
    if len(path_xy) < 2:
        return None
    x0, y0 = path_xy[0][0], path_xy[0][1]
    target = path_xy[-1]
    for p in path_xy[1:]:
        if math.hypot(p[0] - x0, p[1] - y0) >= sample_m:
            target = p
            break
    dx, dy = target[0] - robot[0], target[1] - robot[1]
    if dx == 0.0 and dy == 0.0:
        return None
    angle = math.atan2(dy, dx) - robot[2]
    angle = math.atan2(math.sin(angle), math.cos(angle))
    return angle if abs(angle) > engage_rad else None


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

    def __init__(self, turn_radius_m: float = TURN_RADIUS_M, relax_s: float = RELAX_S) -> None:
        self._turn_radius_m = turn_radius_m
        self._relax_s = relax_s
        self.reset()

    def reset(self) -> None:
        self.tight = False
        self.reason: Optional[str] = None
        self._clear_since: Optional[float] = None
        # Why FOLLOW_PATH_TIGHT is held past RELAX_S (HANDING BACK), or None.
        self.holding: Optional[str] = None

    @property
    def name(self) -> str:
        return FOLLOW_PATH_TIGHT if self.tight else FOLLOW_PATH

    def why_tight(self, clearance_m: Optional[float], stuck: bool) -> Optional[str]:
        """Why this tick is a tight spot, or None."""
        if stuck:
            return "stuck-recovery walk"
        if clearance_m is not None and clearance_m < self._turn_radius_m:
            return f"no room to turn: {clearance_m:.2f} m"
        return None

    def update(self, now: float, clearance_m: Optional[float], stuck: bool,
               handback_turn: Optional[Callable[[], Optional[float]]] = None
               ) -> "tuple[str, str] | None":
        """`clearance_m`: the nearest lethal cell's distance from base_link
        when one lies within the turn circle, else None (none there, or no
        fresh costmap: unknown walks normally, as before this existed).
        `stuck`: a stuck-recovery walk holds.
        `handback_turn`: asked only when it is time to go back to FOLLOW_PATH
        -- the turn FOLLOW_PATH's rotation shim would make on the route it
        would be handed (shim_turn), or None. A turn holds FOLLOW_PATH_TIGHT
        (HANDING BACK in the module doc); `holding` says why, until it ends."""
        why = self.why_tight(clearance_m, stuck)
        if why is not None:
            self._clear_since = None
            self.holding = None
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
        turn = handback_turn() if handback_turn is not None else None
        if turn is not None:
            # Keep _clear_since: the moment a route that starts ahead arrives,
            # the hand-back goes at once.
            self.holding = (f"the route starts {math.degrees(abs(turn)):.0f} deg off the "
                            f"robot's heading")
            return None
        self.holding = None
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
               handback_turn: Optional[Callable[[], Optional[float]]] = None) -> None:
        """One decide tick (DECIDE_HZ). Does nothing while the tight
        controller is not known to exist. `handback_turn`: TightSpot.update's;
        a hold is noted once when it starts."""
        with self._lock:
            if not self.available:
                return
            was_holding = self._decider.holding
            change = self._decider.update(now, clearance_m, stuck, handback_turn)
            if change is not None:
                self._send(*change)
            elif self._decider.holding is not None and was_holding is None:
                self._note(f"controller {FOLLOW_PATH_TIGHT} kept: {self._decider.holding}, "
                           f"and {FOLLOW_PATH}'s turn-first would turn the robot round to it")

    def release(self) -> None:
        """The relay is ending: leave FOLLOW_PATH latched for the tree."""
        with self._lock:
            self._make_safe("relay ending")
