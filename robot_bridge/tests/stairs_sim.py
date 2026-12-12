"""A deterministic stairs simulator (2026-12-12, task 4): a robot walking
PICT's 2F-3F staircase, for every STAIRS_MODE, on fakes only.

GEOMETRY (the lower floor's frame, as measured): flight 1 (-5.57, -1.33, 0)
-> (-5.04, -4.62, 1.97), 12 risers; a landing to (-3.76, -4.42); flight 2 ->
(-4.16, -1.0, 3.99). The upper floor's map frame is another frame: the top of
flight 2 facing up it is EXIT there.

THE ROBOT. A true pose (lower frame) and a level: 0 (2F), 1.97 (the landing)
or 3.99 (3F). Body pitch comes from the ground height under its nose and tail
(+-0.38 m), so it ramps on and off each flight as a real body does; "on a
flight" is a nose or a tail over a flight's footprint (ground truth, not what
any walker believes). Odometry integrates the commanded motion with a 3 %
distance error and a slow yaw drift; the localised position is the truth in
the active floor's frame.

DRIVES. The controller's drive (`SimDrive`) moves the truth by its body
velocity each tick (0.64 forward -> 0.2 m/s ground speed, as on 11-29); it
can be made to refuse (raise) or to send and not move the robot. Nav2's
(`SimNav2`, the host's leg path) walks to each goal at 0.2 m/s and arrives
within its tolerance (0.25 m) with a small, fixed error; given labels it
refuses. Stops go through the real CommandSender's nav.stop.

THE DETECTOR (`SimLink.detect_stairs`): the true flight edge in the active
floor's frame, compared with the prior it was given.
"""
from __future__ import annotations

import asyncio
import dataclasses
import math
from types import SimpleNamespace
from typing import List, Optional, Tuple

import numpy as np

from command_sender import CommandSender
from program_runner import LegResult
from safety_manager import SafetyManager
from shared.schemas.commands import Command
from stairs_alignment import Grid, StairsAligner, carry, free_space_from_grid
from stairs_controller import StairsConfig, StairsController
from stairs_hybrid import HybridStairsTraversal
from stairs_level import Odometry
from stairs_nav2 import Nav2StairsTraversal
from stairs_step import plan_for_staircase
from test_command_sender import _StubAdapter

OWNER = "mission:run-sim"
FLIGHT_W = 1.1
PATH = (("flight", (-5.57, -1.33, 0.0), (-5.04, -4.62, 1.97)),
        ("landing", (-5.04, -4.62, 1.97), (-3.76, -4.42, 1.97)),
        ("flight", (-3.76, -4.42, 1.97), (-4.16, -1.0, 3.99)))
META = ((FLIGHT_W, 12), (1.4, None), (FLIGHT_W, 12))
# The landing's depth along flight 1 is unmeasured. Detector replay r2 (2026-12-12): standing on it
# facing along flight 1, the wall was 0.97 m ahead of base_link, and base_link was at least half a body
# (0.38 m) past the last riser -- so >= ~1.35 m deep. 1.4 m here.
EXIT = (10.0, 20.0, math.pi / 2)            # the top of flight 2, facing up it, in 3F's frame
LOWER, UPPER = 2, 3
LEVELS = (0.0, 1.97, 3.99)
HALF_BODY = 0.38
FORBIDDEN_ON_FLIGHT = ("emergency", "passive", "ready", "stand_down", "sit", "sit_down")


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def _h(s, e):
    return math.atan2(e[1] - s[1], e[0] - s[0])


# The staircase's exit_pose stands EXIT_GAP_M past the top riser on 3F
# ("level, past the last riser"); 3F's EXIT in the lower frame:
EXIT_GAP_M = 0.6
_H2 = _h(PATH[2][1], PATH[2][2])
TOP_ANCHOR = (PATH[2][2][0] + EXIT_GAP_M * math.cos(_H2), PATH[2][2][1] + EXIT_GAP_M * math.sin(_H2), _H2)
BOTTOM = (PATH[0][1][0], PATH[0][1][1], _h(PATH[0][1], PATH[0][2]))


def shifted_path(dx=0.0, dy=0.0):
    return tuple((k, (s[0] + dx, s[1] + dy, s[2]), (e[0] + dx, e[1] + dy, e[2])) for k, s, e in PATH)


def placements(gap=EXIT_GAP_M):
    """The building's placements ({floor: Placement}) that make the upper
    floor's frame the sim's: the lower floor's pose `gap` past the top of
    flight 2 is EXIT on the upper floor. A rotated, shifted frame, so an
    inverted transform cannot pass."""
    from floors import Placement
    h = _H2
    top = (PATH[2][2][0] + gap * math.cos(h), PATH[2][2][1] + gap * math.sin(h), h)
    b = top[2] - EXIT[2]
    dx = top[0] - (math.cos(b) * EXIT[0] - math.sin(b) * EXIT[1])
    dy = top[1] - (math.sin(b) * EXIT[0] + math.cos(b) * EXIT[1])
    return {LOWER: Placement(0.0, 0.0, 0.0, 0.0, "confirmed", "identity"),
            UPPER: Placement(dx, dy, math.degrees(b), 4.0, "confirmed", "same_source")}


def staircase(path=PATH, meta=META, exit_pose=EXIT):
    """PICT's 2F-3F as the bridge's staircases.json holds it (bottom -> top,
    lower floor's frame; exit_pose in the upper floor's)."""
    segs = [SimpleNamespace(kind=k, start_xyz=s, end_xyz=e, width_m=m[0], steps=m[1])
            for (k, s, e), m in zip(path, meta, strict=True)]
    x, y, h = path[0][1][0], path[0][1][1], _h(path[0][1], path[0][2])
    return SimpleNamespace(staircase_id="pict", label="PICT stairs", lower_floor=LOWER, upper_floor=UPPER,
                           path=segs, entry_pose=SimpleNamespace(x_m=x - 0.6 * math.cos(h), y_m=y - 0.6 * math.sin(h),
                                                                 yaw_rad=h),
                           exit_pose=SimpleNamespace(x_m=exit_pose[0], y_m=exit_pose[1], yaw_rad=exit_pose[2]))


def _built(direction, path, meta, anchor):
    known = {"placement": placements(), "none": None,
             "stale": {**placements(), UPPER: dataclasses.replace(placements()[UPPER], status="stale")}}[anchor]
    plan = plan_for_staircase(SimpleNamespace(direction=direction, speedRatio=10), staircase(path, meta), known)
    return dataclasses.replace(plan, zone_name="PICT stairs")


def plan_up(path=PATH, meta=META, anchor="placement"):
    """Through the bridge's own builder (stairs_step.plan_for_staircase)."""
    return _built("up", path, meta, anchor)


def plan_down(path=PATH, meta=META, anchor="placement"):
    """The descent through stairs_step.plan_for_staircase. `anchor`:
    "placement" (usable placements: exit_pose carried exactly, EXIT_GAP_M
    past the top riser), "none" / "stale" (no usable placement: the top
    riser is ASSUMED until the detector confirms the drop edge)."""
    return _built("down", path, meta, anchor)


class World:
    """Truth, a manual clock, odometry with errors."""

    def __init__(self, pose, level=0.0, floor=LOWER):
        self.t = 0.0
        self.x, self.y, self.yaw = pose
        self.level = level
        self.cur: Optional[int] = None       # the flight under the body, if any
        self.was_on_flight = False           # ever a foot on a step
        self.floor = floor
        self.body = (0.0, 0.0, 0.0)          # commanded body velocity, for the SimDrive
        self.moves = True                    # False: the drive sends, the robot does not move
        self.ox, self.oy, self.oyaw = 0.0, 0.0, 0.3   # odometry's own frame
        self.max_pitch_deg = 0.0
        self.paused = False
        self.trace: List[tuple] = []

    # --- ground ---------------------------------------------------------------
    @staticmethod
    def _along(p, s, e):
        dx, dy = e[0] - s[0], e[1] - s[1]
        run = math.hypot(dx, dy)
        along = ((p[0] - s[0]) * dx + (p[1] - s[1]) * dy) / run
        across = ((p[1] - s[1]) * dx - (p[0] - s[0]) * dy) / run
        return along, across, run

    def _connected(self):
        """The flights that touch the robot's level (both, on the landing)."""
        out = []
        for idx, (_k, s, e) in enumerate((PATH[0], PATH[2])):
            if self.cur == idx or abs(self.level - s[2]) < 0.01 or abs(self.level - e[2]) < 0.01:
                out.append((idx, s, e))
        return out

    def flight_at(self, p) -> Optional[Tuple[int, float]]:
        """(flight 0/1, fraction up it) of a ground point over a flight that
        touches the robot's level."""
        for idx, s, e in self._connected():
            along, across, run = self._along(p, s, e)
            if 0.0 <= along <= run and abs(across) <= FLIGHT_W / 2:
                return idx, along / run
        return None

    def z_at(self, p) -> float:
        f = self.flight_at(p)
        if f is not None:
            idx, frac = f
            _k, s, e = (PATH[0], PATH[2])[idx]
            n = 12
            return s[2] + (e[2] - s[2]) * min(1.0, math.ceil(frac * n - 1e-9) / n)
        if self.cur is not None:
            # Off the end of the flight the robot is on: that end's ground.
            _k, s, e = (PATH[0], PATH[2])[self.cur]
            along, _across, run = self._along(p, s, e)
            return e[2] if along > run else s[2]
        return self.level

    def ends(self):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return ((self.x + HALF_BODY * c, self.y + HALF_BODY * s), (self.x - HALF_BODY * c, self.y - HALF_BODY * s))

    def pitch_deg(self) -> float:
        nose, tail = self.ends()
        return math.degrees(math.atan2(self.z_at(nose) - self.z_at(tail), 2 * HALF_BODY))

    def on_flight(self) -> bool:
        """Ground truth: a nose or a tail on a step -- a tread between a
        flight's two ends, or the two at different heights. (The last 1/12 of
        a run is the floor it leads to: level ground.)"""
        zs = [self.z_at(p) for p in self.ends()]
        if abs(zs[0] - zs[1]) > 0.01:
            return True
        return any(all(abs(z - lv) > 0.01 for lv in LEVELS) for z in zs)

    def _update_level(self) -> None:
        self.was_on_flight = getattr(self, "was_on_flight", False) or self.on_flight()
        hits = [self.flight_at(p) for p in self.ends()]
        on = next((h[0] for h in hits if h is not None), None)
        if self.on_flight():
            if on is not None:
                self.cur = on
            return
        zs = [self.z_at(p) for p in self.ends()]
        self.level = min(LEVELS, key=lambda lv: abs(lv - zs[0]))
        self.cur = None

    # --- motion ---------------------------------------------------------------
    def move(self, dx_body, dyaw):
        """Truth moves; odometry sees 97 % of the distance and 0.5 deg/m extra yaw."""
        self.x += dx_body * math.cos(self.yaw)
        self.y += dx_body * math.sin(self.yaw)
        self.yaw = _wrap(self.yaw + dyaw)
        d = dx_body * 0.97
        self.oyaw = _wrap(self.oyaw + dyaw + math.radians(0.5) * abs(dx_body))
        self.ox += d * math.cos(self.oyaw)
        self.oy += d * math.sin(self.oyaw)
        self._update_level()
        self.max_pitch_deg = max(self.max_pitch_deg, abs(self.pitch_deg()))

    def clock(self):
        return self.t

    async def sleep(self, dt):
        if not self.paused:
            self.t += dt
            vx, _vy, vyaw = self.body
            if self.moves and (vx or vyaw):
                self.move(vx * 0.3125 * dt, vyaw * dt)
        await asyncio.sleep(0)

    def odometry(self):
        return Odometry(x=self.ox, y=self.oy, z=0.0, pitch=math.radians(self.pitch_deg()), yaw=self.oyaw,
                        age_s=0.05)

    # --- localisation ---------------------------------------------------------
    def map_pose(self):
        """The truth in the active floor's map frame."""
        p = (self.x, self.y, self.yaw)
        return p if self.floor == LOWER else carry(p, TOP_ANCHOR, EXIT)

    def position(self):
        x, y, yaw = self.map_pose()
        return SimpleNamespace(x_m=x, y_m=y, heading_deg=math.degrees(yaw), quality="localized", freshness="live")

    def set_map_pose(self, x, y, yaw):
        """Nav2's walk moved the robot here (map frame); odometry follows
        the same displacement, in its own frame."""
        p = (x, y, yaw) if self.floor == LOWER else carry((x, y, yaw), EXIT, TOP_ANCHOR)
        dx, dy = p[0] - self.x, p[1] - self.y
        c, s_ = math.cos(self.oyaw - self.yaw), math.sin(self.oyaw - self.yaw)
        self.ox += c * dx - s_ * dy
        self.oy += s_ * dx + c * dy
        self.oyaw = _wrap(self.oyaw + _wrap(p[2] - self.yaw))
        self.x, self.y, self.yaw = p
        self._update_level()
        self.max_pitch_deg = max(self.max_pitch_deg, abs(self.pitch_deg()))




class SimDrive:
    """The controller's drive channel: body velocity into the World."""

    def __init__(self, world, refuse=False):
        self.world = world
        self.refuse = refuse
        self.sent = []
        self.after_cut = []        # velocity commands sent after `emergency`

    async def set_velocity(self, velocity, gait):
        if self.refuse:
            raise RuntimeError("the drive channel refused the climb (sim)")
        if getattr(self.world, "cut", False):
            self.after_cut.append((tuple(velocity), gait))
        self.sent.append(velocity)
        self.world.body = tuple(velocity)
        return True

    async def top_up(self):
        return True

    async def stop(self):
        self.world.body = (0.0, 0.0, 0.0)

    def lost(self):
        return None


class SimNav:
    """NavGoalController's surface the walks and the sender use."""

    def __init__(self):
        self.calls = []
        self._supervisor = SimpleNamespace(flight_lock=None, walk_gate=None)
        self.stuck_policy_override = None
        self.active = False

    def stops(self):
        return sum(1 for c in self.calls if c[0] in ("stop", "halt"))

    def halt(self, state, reason, *, cancel=True):
        self.calls.append(("halt", reason))

        async def tail():
            return None
        return asyncio.ensure_future(tail())

    async def stop(self, state, reason):
        self.calls.append(("stop", reason))

    async def cancel_nav2_goal(self):
        self.calls.append(("cancel_nav2_goal",))


class SimNav2:
    """The host's leg path. Nav2's goal checker: a goal succeeds once within
    XY_TOL of it (so the walk stops that far short of a longer goal, which is
    what stairs_nav2 places its goals for) and within `yaw_tol` of its yaw (a
    smaller turn is not made at all; a larger one stops `yaw_tol` * 0.7
    short). `yaw_tol`: 0.35 (nav2_quad.yaml's yaw_goal_tolerance, the
    default) or 0.02 (an ideal Nav2). Goals whose label starts with one of
    `refuse` are refused."""

    SPEED = 0.2
    XY_TOL = 0.25

    def __init__(self, world, nav, refuse=(), yaw_tol=0.35):
        self.world, self.nav, self.refuse = world, nav, tuple(refuse)
        self.yaw_tol = yaw_tol
        self.goals = []
        self.on_goal = None

    async def __call__(self, goal):
        w = self.world
        self.goals.append(goal)
        if self.on_goal is not None:
            self.on_goal(len(self.goals) - 1, goal)
        if any(goal.label.startswith(r) for r in self.refuse):
            return LegResult("failed", "nav2_rejected", w.position())
        stops = self.nav.stops()
        x0, y0, yaw0 = w.map_pose()
        dist = math.hypot(goal.x - x0, goal.y - y0)
        travel = max(0.0, dist - self.XY_TOL)
        heading = math.atan2(goal.y - y0, goal.x - x0) if dist > 1e-6 else yaw0
        backwards = abs(_wrap(heading - yaw0)) > math.pi / 2 and abs(_wrap(goal.yaw - yaw0)) < math.pi / 2
        face = _wrap(heading + math.pi) if backwards else heading
        ex, ey = x0 + travel * math.cos(heading), y0 + travel * math.sin(heading)
        turn = _wrap(goal.yaw - (face if travel > 0 else yaw0))
        final = goal.yaw if abs(turn) > self.yaw_tol else (face if travel > 0 else yaw0)
        if abs(turn) > self.yaw_tol and self.yaw_tol > 0.05:
            final = _wrap(goal.yaw - math.copysign(self.yaw_tol * 0.7, turn))
        steps = max(1, int(travel / self.SPEED / 0.1))
        for k in range(1, steps + 1):
            await w.sleep(0.1)
            while w.paused:
                await w.sleep(0.1)
                if self.nav.stops() != stops:
                    return LegResult("failed", "canceled", w.position())
            if self.nav.stops() != stops:
                return LegResult("failed", "canceled", w.position())
            f = k / steps
            w.set_map_pose(x0 + (ex - x0) * f, y0 + (ey - y0) * f, final if f >= 1.0 else
                           (face if travel > 0 else yaw0))
        return LegResult("arrived", None, w.position())


class SimLink:
    """NavLink: obstacles, costmaps, and the stairs detector over the truth."""

    def __init__(self, world, detect=True, truth_path=PATH):
        self.world = world
        self.detect = detect
        self.truth_path = truth_path
        self.calls = []

    async def stairs_obstacles(self, on):
        self.calls.append(("obstacles", on))
        return None

    async def clear_costmaps(self):
        self.calls.append(("clear",))
        return None

    async def detect_stairs(self, *, prior, floor_z_m, direction, timeout_s):
        self.calls.append(("detect", direction))
        if not self.detect or prior is None:
            return None
        px, py = prior["edge_mid_map"]
        best = None
        for k, s, e in self.truth_path:
            if k != "flight":
                continue
            ascent = _h(s, e)
            for edge in ((s[0], s[1], ascent), (e[0], e[1], ascent)):
                mp = edge if self.world.floor == LOWER else carry(edge, TOP_ANCHOR, EXIT)
                d = math.hypot(mp[0] - px, mp[1] - py)
                if best is None or d < best[0]:
                    best = (d, mp)
        if best is None or best[0] > 2.0:
            return None
        _d, (x, y, h) = best
        dh = math.degrees(_wrap(h - prior["heading_map_rad"]))
        c, s_ = math.cos(prior["heading_map_rad"]), math.sin(prior["heading_map_rad"])
        along = (x - px) * c + (y - py) * s_
        lateral = -(x - px) * s_ + (y - py) * c
        agrees = abs(along) <= 0.3 and abs(lateral) <= 0.2 and abs(dh) <= 10.0
        return {"confirmed": True, "direction": direction, "edge_mid_map": [x, y], "heading_map_rad": h,
                "width_m": FLIGHT_W, "riser_m": 0.164, "tread_m": 0.28, "steps_seen": 4, "confidence": 0.9,
                "source": "lidar", "prior_offset": {"along_m": along, "lateral_m": lateral, "heading_deg": dh,
                                                    "agrees": agrees, "reason": None if agrees else "offset"},
                "age_s": 0.1}


class SimAdapter(_StubAdapter):
    """Enforces the state guard and records the truth at every state."""

    def __init__(self, world, ratio_refuse=False):
        super().__init__(sdk_state="walk")
        self.world = world
        self.state_guard = None
        self.states_on_flight = []
        self.refused = []
        self.ratio_refuse = ratio_refuse

    async def set_speed_ratio(self, ratio):
        if self.ratio_refuse:
            raise RuntimeError("the robot refused the speed ratio (sim)")
        return await super().set_speed_ratio(ratio)

    async def set_state(self, target, **settle):
        guard = self.state_guard
        why = guard(target) if guard is not None else None
        if why is not None:
            self.refused.append((target, why))
            raise RuntimeError(why)
        if self.world.on_flight():
            self.states_on_flight.append(target)
        if target in ("emergency", "passive"):
            self.world.cut = True
        await super().set_state(target, **settle)
        self._sdk_state = target


class Switcher:
    def __init__(self, world):
        self.world = world
        self.calls = []

    async def __call__(self, floor, pose=None, *, internal=True, source_pose=None):
        self.calls.append((floor, round(self.world.t, 1)))
        self.world.floor = floor
        return {"floor_index": floor}


class Voice:
    def __init__(self):
        self.said = []

    async def say(self, key, ignore_estop=False):
        self.said.append(key)
        return True


class SenderDrive:
    def __init__(self):
        self.stops = 0

    async def stop(self):
        self.stops += 1


def open_free_space(floor, centre, masks):
    return free_space_from_grid(Grid(np.ones((400, 400), bool), 0.05, (centre[0] - 10.0, centre[1] - 10.0)), centre,
                                masks)


class Sim:
    """One robot, one mode, the real CommandSender + SafetyManager."""

    def __init__(self, make_config, mode, *, start, level=0.0, floor=LOWER, drive_refuse=False, moves=True,
                 refuse=(), detect=True, truth_path=PATH, align=True, yaw_tol=0.35, ratio_refuse=False,
                 nav2_mover=True):
        self.mode = mode
        self.world = World(start, level=level, floor=floor)
        self.world.moves = moves
        self.nav = SimNav()
        self.nav2 = SimNav2(self.world, self.nav, refuse=refuse, yaw_tol=yaw_tol)
        self.adapter = SimAdapter(self.world, ratio_refuse=ratio_refuse)
        self.safety = SafetyManager(make_config())
        self.safety.acquire_control(OWNER)
        self.voice = Voice()
        self.link = SimLink(self.world, detect=detect, truth_path=truth_path)
        self.switcher = Switcher(self.world)
        self.sender = CommandSender(self.adapter, self.safety, lambda _c: None,
                                    battery_percent_provider=lambda: 80.0, nav=self.nav,
                                    velocity_driver=SenderDrive())
        self.persisted = []
        w = self.world
        aligner = StairsAligner(link=self.link, free_space=open_free_space, in_thread=False) if align else None
        self.drive = SimDrive(w, refuse=drive_refuse)
        # Every mode has the controller: it walks (controller), walks the
        # flights (hybrid), or only makes the line-up's moves (nav2's mover).
        controller = StairsController(
            self.adapter, StairsConfig(enabled=True, speed_ratio=10, vx=0.64, climb_speed_mps=0.2,
                                       clear_top_m=0.4),
            odometry=w.odometry, position=w.position, posture=lambda: "upright",
            estop_active=lambda: self.safety.estop_active, switch_floor=self.switcher,
            persist=self.persisted.append, voice=self.voice, active_floor=lambda: w.floor,
            driver=self.drive, aligner=aligner if mode == "controller" else None,
            clock=w.clock, sleep=w.sleep)
        kw = dict(position=w.position, switch_floor=self.switcher, active_floor=lambda: w.floor, nav=self.nav,
                  link=self.link, clear_m=0.4, speed_mps=0.2, safety=self.safety, odometry=w.odometry,
                  set_state=self.adapter.set_state, voice=self.voice, clock=w.clock, sleep=w.sleep,
                  aligner=aligner)
        if mode == "controller":
            self.walk_obj = controller
        elif mode == "hybrid":
            self.walk_obj = HybridStairsTraversal(controller=controller, persist=self.persisted.append, **kw)
        else:
            self.walk_obj = Nav2StairsTraversal(mover=controller if nav2_mover else None, **kw)
        self.controller = controller
        self.adapter.state_guard = self.walk_obj.state_refusal
        self.sender.attach_stairs(self.walk_obj)
        self.stopped = False

    def may_continue(self):
        return not self.stopped and not self.safety.estop_active

    def start(self, plan):
        if self.mode == "controller":
            return asyncio.ensure_future(self.walk_obj.traverse(plan))
        return asyncio.ensure_future(self.walk_obj.traverse(plan, walk=self.nav2, may_continue=self.may_continue))

    async def until(self, predicate, limit=200000):
        for _ in range(limit):
            if predicate():
                return
            await asyncio.sleep(0)
        raise AssertionError("never happened")

    async def estop(self, cid="ESTOP-1"):
        return await self.sender.handle_command(Command(command_id=cid, robot_id="robot-dev-01", type="ESTOP",
                                                        label="ESTOP", initiated_by="operator-1"))

    def never_cut_on_a_flight(self):
        bad = [s for s in self.adapter.states_on_flight if s in FORBIDDEN_ON_FLIGHT]
        assert not bad, f"sent {bad} with a foot on a flight"


def foot_of_flight_one(back=1.6, lateral=0.2, yaw_off=0.25):
    """Standing on 2F in front of flight 1, a little off its centre line."""
    x, y, h = BOTTOM
    return (x - back * math.cos(h) - lateral * math.sin(h), y - back * math.sin(h) + lateral * math.cos(h),
            _wrap(h + yaw_off))


def top_of_flight_two(back=1.0, yaw_off=-0.2):
    """Standing on 3F behind the top of flight 2, facing down it (lower frame)."""
    x, y, h = TOP_ANCHOR
    return (x + back * math.cos(h), y + back * math.sin(h), _wrap(h + math.pi + yaw_off))
