"""The stairs controller: the robot climbs and descends a staircase itself, under
the operator's stairs safety rules (spec 2026-12-10 multi-floor and stairs,
sections 7 and 8.3). It is the real `stairs_step.StairsTraversal` for a
point-foot quad, used only when STAIRS_ENABLED=true (default false, so no
device climbs until the operator turns it on). Wheel robots stay refused: the
SDK's wheel `climb` state is unmeasured.

WHAT A CLIMB IS (what the operator did by hand on 2026-11-29)
-------------------------------------------------------------
Plain `walk`, speed ratio 10, a forward stick of 0.64 held up the flight while
the heading was corrected by eye (~170 yaw corrections over 4 minutes). So:

  * gait `walk`, speed ratio STAIRS_SPEED_RATIO (10), forward command
    STAIRS_VX (0.64) -- the same numbers. Restored afterwards.
  * a FLIGHT is ONE held velocity sequence along the flight's axis (a
    `VelocityDriver` of its own -- velocity_driver.py's reasoning: every RPC
    boundary costs a settle, so the sequence is re-issued only when the
    command changes, never per tick). Since 2026-12-13 (FLIGHT DRIVE) the
    forward command is steady and the heading is put back with firm turn
    bursts only -- the operator's own remote drive -- towards the segment
    heading, bent towards the axis when far off it (no crab: vy stays 0).
    Progress is the
    horizontal distance along the axis from odometry (pos_body), through the
    map<-odom transform taken at the entry, where the step has just checked a
    live, localised fix. On the way up a fresh localised fix re-anchors it
    (lateral correction); on the way down the robot is localised on the upper
    floor, a different frame, so it steers on odometry alone until the end.
  * LEVEL is relative, never absolute 0: standing still at the entry (the
    bottom going up, the top going down) the controller takes the median
    pitch over BASELINE_S (1 s) as the BASELINE, and "level" is
    |pitch - baseline| <= STAIRS_LEVEL_PITCH_DEG (4 deg). On 2026-11-29 level
    floor read -2.5 deg and the landing going down -3 to -4.5 deg: an absolute
    4 deg flickered there. No baseline (too few fresh pitch readings, or one
    that is not level ground) -> the climb is refused before anything moves:
    it never climbs blind.
  * a flight ENDS when pitch is level for STAIRS_LEVEL_HOLD_S (0.5 s,
    continuously: any reading out of level restarts the hold) AND the robot
    has covered FLIGHT_DONE_FRACTION (80 %) of its run, and then walks on
    STAIRS_CLEAR_TOP_M (0.4 m) further at flight speed, still level throughout
    (a reading out of level restarts the whole rule). Onto a TURNING landing
    (WALK-ON, 2026-12-12) the walk-on is cut so the body's centre stops at
    most free depth - 0.53 m past the edge (the front 0.15 m off the far
    side) and at least 0.43 m past it; level not confirmed by then: hold
    standing there. A landing whose window ends before the hind-clear
    minimum or before where level is confirmed (StairsConfig.level_at_m,
    STAIRS_LEVEL_AT_M) is refused at the entry -- the same rule as every
    mode (stairs_alignment.walk_on_problem). On 11-29 the body read
    +13 deg for ~45 s straddling the top and level only ~10 s after the height
    stopped rising, hind legs still on the stairs: the walk-on gets them off
    the last step before a landing's turn in place, the floor swap or a
    deferred E-Stop's motor cut. The robot counts as on the flight (E-Stop
    deferred, state guard up) until the walk-on is done.
  * a LANDING: walk straight to the turn point (APPROACH_M before the next
    flight's first riser, on its axis), turn in place to the next flight's
    heading, re-align (one correction if the lateral offset is still over
    REALIGN_TOL_M). Turning happens only here: never on a flight.
  * descent is the path reversed (stairs_step.plan_for_staircase).
  * at the end `switch_floor(end_floor)` (SET_FLOOR's internal path, owned by
    the multi-floor map work), then the step is handed back.

Every motion is cancellable: the flight's held command by its driver's
`stop()` -- since 2026-12-12 the bridge's own drive channel (stairs_drive.py:
/joy or gRPC, whichever DRIVE_CHANNEL this bridge drives with), or a private
`VelocityDriver` where nothing else is wired. The only state commands are
`walk` before the first flight, `balance_stand` to hold standing ON A FLIGHT,
and -- ON LEVEL GROUND only -- the robot type's safe-stop state (`ready`) when
it gives up, and `emergency` for a deferred E-Stop.

NEVER CUT ON A FLIGHT (operator, 2026-12-12, after the fall of 2026-12-11)
-------------------------------------------------------------------------
Nothing this controller sends may cut the motors, lie the robot down or sit
it while it is on a flight: no `emergency`/`passive`, no `ready`, no sit
target -- not for an E-Stop, a second E-Stop, a give-up, a deadline, a fault
or a restart. On a flight a stop is a HOLD: the walk is stopped and the robot
stands (`balance_stand`), motors on, and calls for help. The handheld
remote's own E-Stop is the robot's and still cuts instantly.

THE SAFETY RULES (section 7, the operator's)
--------------------------------------------
`request_stop(trigger)`; triggers in TRIGGERS. Strictest wins (TRIGGER_RANK),
the call is idempotent, and a finishing deadline is never restarted.

  * Level ground = a landing, or the floor at either end. Within ENTRY_LEVEL_M
    (0.3 m) of a flight's start the robot is still on level ground where it
    stands. On a flight the robot never turns or reverses: "level ground" is
    the next one AHEAD.
  * On level ground a stop is immediate: the stream is cut and the trigger's
    normal behaviour applies (the caller's: passive for an E-Stop, the hand-over
    for a take-over, the lie-down for a low battery).
  * On a flight: FINISHING. Carry on STRAIGHT to the next level point with a
    hard deadline of remaining / STAIRS_CLIMB_SPEED_MPS x 2 + 5 s, then apply
    the trigger there. For an E-Stop the controller itself sends `emergency` on
    arrival -- if the latch is still set (Release E-Stop meanwhile: nothing).
  * A SECOND E-Stop while the first is deferred (spec 2026-12-12 section 1;
    it cut the motors from 2026-12-10 until the fall of 2026-12-11) STOPS the
    walk and HOLDS the robot standing on the flight, motors on:
    command_sender reads `estop_deferred` before the new press latches and
    calls `hold_now`, which stops the climb's drive and sends `balance_stand`.
    The latch stays; the ack says `held_on_flight`; the controller calls for
    help as after any hold. A third press sends nothing either.
  * Past the deadline, a motion failure, the robot falling, attitude or
    odometry going stale, overrunning the flight, no progress (on the stairs
    proper: no height change), or a heading far off: on a flight, HOLD STANDING where it is (stop the drive,
    `balance_stand`, motors on); on level ground (a landing) the robot type's
    safe-stop state (`ready`) as before -- then call for help, Korean then
    English, every HELP_EVERY_S (30 s), until someone takes control or the
    run is stopped. LiveOps raises an alarm from StairsState's `safe_stopped`
    (the phase name is the schema's; on a flight it now means held standing).
    An E-Stop during a hold on a flight is latched and sends nothing.
  * An obstacle ahead on a flight (the injected `obstacle_ahead()`): stop,
    stand, say the door prompts' "excuse me", go on after two clear readings in
    a row, safe stop + help after OBSTACLE_WAIT_S (60 s).
  * While engaged, the nav monitors are suspended (injected suspend_nav, its
    restore in a finally), and the adapter refuses any state but `walk` /
    `balance_stand` while the robot is on a flight (`state_refusal`), so no
    automatic `ready`/`passive` -- idle power-down, cloud loss, a run's
    lie-down -- can reach a robot walking mid-stairs. The controller's own
    sends pass it (on a flight it only ever sends `balance_stand`). The guard
    stays up through a hold, a second E-Stop included, and after a hold is
    released while the robot still stands on the flight (`left_on_flight`).

Persisted (bridge_state.py `stairs_state`) on every phase change; a bridge that
starts with one there does not resume: on a flight (or anywhere it cannot
tell) it holds standing, on level ground it safe-stops (`ready`), and it calls
for help (`recover_after_restart`) until someone takes control.

LINE-UP AND HYBRID (2026-12-12). With an `aligner` (stairs_alignment) a full
walk lines up with the first flight before its baseline (going down, after
backing to where the detector sees the drop) and with each next flight on its
landing, with this controller's own level-ground moves (`run_primitives`:
turn in place by odometry yaw, straight forward or back, never a crab); a
refusal fails the step before anything goes onto the flight. For
STAIRS_MODE=hybrid, `traverse(plan, only_segment=i, fallback_ok=True,
start_pose=...)` walks ONE flight and stops on the level ground past it (no
floor checks or switch, no line-up: the hybrid does those); a failure to
start, with no stop pending and the robot still on level ground, is raised as
CannotStartFlight for the hybrid's Nav2 fallback.

THE FLIGHT DRIVE IS THE OPERATOR'S (2026-12-13, PICT 2F-3F; FLIGHT DRIVE
below). Forward steady -- the climb at full stick, the descent at a slower
constant -- and the heading put back only with short firm turn BURSTS,
nothing in between: no trims, no duty cycle, no slowing, no straightening.
Stuck on a flight = the height not changing; a stop at 40 deg off the line.

UNVERIFIED ON HARDWARE (2026-12-12): all of it. In particular the yaw sign of
the drive (STAIRS_YAW_SIGN) on whichever channel drives, the climb ground
speed, the pitch signal on a flight (gRPC ori_body at 10 Hz), and what
`balance_stand` from `walk` does on a 30 deg flight. See
roverhub-edge/docs/guides/23-stairs-missions.md.
"""
from __future__ import annotations

import asyncio
import inspect
import logging
import math
import time
from dataclasses import dataclass, replace
from typing import Any, Awaitable, Callable, Dict, List, Optional, Tuple

import stairs_level
from shared.schemas.robot_capabilities import capabilities_for
from stairs_alignment import (DETECT_DOWN_FROM_M, HALF_LENGTH_M, HIND_CLEAR_M, LEVEL_AT_M, WALK_ON_MARGIN_M, AlignmentRefused, AlignmentStopped,
                               FlightPrior, LineUpBlocked, LineUpMoveFailed, WalkOn, carry, carry_polygon, carry_prior,
                               descent_anchor, landing_depth_cut, landing_far_side,
                               landing_fit_problem, landing_space, plan_flights, plan_masks, reanchor_descent,
                               plan_segments, walk_on_problem, walk_on_windows)
from stairs_level import LevelWatch, NoLevelBaseline, Odometry, fresh_odometry, level_baseline
from stairs_step import STAIRS_NOT_SUPPORTED_BY_SDK, StairsLandingStop, StairsPlan, StairsResume, StairsStopped
from velocity_driver import STOPPED, VelocityDriver

logger = logging.getLogger("robot_bridge.stairs_controller")

TRIGGERS = ("estop", "take_control", "pause", "stop_mission", "low_battery", "battery_unknown",
            "obstacle", "lost_attitude", "fault")
# Strictest first wins when two arrive.
TRIGGER_RANK = {"estop": 0, "low_battery": 1, "battery_unknown": 1, "fault": 2, "lost_attitude": 2,
                "stop_mission": 3, "take_control": 4, "pause": 4, "obstacle": 5}
# What ends a safe-stop hold: someone takes control, or the run is stopped.
# Not a pause from cloud loss: nobody has come.
RELEASES_HOLD = ("take_control", "stop_mission")

PHASES = ("entering", "flight", "landing", "exiting", "finishing", "holding", "safe_stopped")

# --- the operator's numbers and the calls (section 7, section 12) -----------------
ENTRY_LEVEL_M = 0.3              # (op) still within 0.3 m of the entry = level already
# ENTRY_LEVEL_M and CLIMB_CHECK_M are counted from a line-up at this standoff
# (stair_align.DEFAULT_STANDOFF_M, body centre to the first riser / top edge).
# A line-up further back (up to 0.90 m, when 0.55 does not fit) adds the
# difference to both, and to the flight's watchdog: the robot walks that much
# more level floor before the riser (`_lead_m`).
LINE_UP_STANDOFF_M = 0.55
# Level ground is stairs_level's rule (shared with the Nav2 walk): pitch within
# LEVEL_PITCH_DEG of the entry's baseline for LEVEL_HOLD_S, continuously, while
# moving ...
LEVEL_PITCH_DEG = stairs_level.LEVEL_PITCH_DEG
LEVEL_HOLD_S = stairs_level.LEVEL_HOLD_S
FLIGHT_DONE_FRACTION = 0.8       # ... and >= 80 % of the run covered ...
CLEAR_TOP_M = 0.4                # ... then this far on, still level (hind legs off the step)
# The level baseline (stairs_level.level_baseline): the median pitch over
# BASELINE_S standing at the entry, or the climb is refused.
BASELINE_S = stairs_level.BASELINE_S
BASELINE_MIN_SAMPLES = stairs_level.BASELINE_MIN_SAMPLES
BASELINE_MAX_DEG = stairs_level.BASELINE_MAX_DEG
# The robot must be seen to climb: pitch past CLIMB_PITCH_DEG within the first
# CLIMB_CHECK_M of a flight (or CLIMB_CHECK_FRACTION of a short one), or it is
# not on these stairs (wrong floor, misplaced entry) and stops on level ground.
CLIMB_PITCH_DEG = 10.0
# SHORT FLIGHTS (2026-12-16, spec short flights in nav): a flight of 2-3 steps
# that the RL gait walks with the body nearly flat may never pitch
# CLIMB_PITCH_DEG. Odometry height changed by this much since the flight began
# (half a riser) also counts as climbed -- and as the level watch's deep
# excursion -- so such a flight ends on level ground and 80 % of the run
# instead of "no climb". A floor that is really level never moves the height.
CLIMB_DZ_M = 0.08
CLIMB_CHECK_M = 1.0
CLIMB_CHECK_FRACTION = 0.6
# A robot left on a flight after a hold is off it once level for LEVEL_HOLD_S
# and this far from where it was held.
LEFT_MOVED_M = 0.5
DEADLINE_FACTOR = 2.0            # remaining / climb speed x 2 + 5 s
DEADLINE_MARGIN_S = 5.0
HELP_EVERY_S = 30.0
OBSTACLE_WAIT_S = 60.0
OBSTACLE_CLEAR_READINGS = 2
# (call) bounds the controller checks for itself on a flight.
ODOM_STALE_S = stairs_level.ODOM_STALE_S   # attitude / odometry older than this: lost_attitude
FLIGHT_OVERRUN_M = 1.0           # past the run by this much and still not level
NO_PROGRESS_S = 8.0              # no 0.1 m of progress for this long (off the stairs proper)
NO_PROGRESS_M = 0.1
# OFF THE TOP (2026-12-13, PICT 2F-3F): the climb at full stick carried the
# robot onto the landing at full stick; the body bobbed 2-7 deg there, the
# 4 deg level hold never held, and it walked 1 m on into the landing's glass
# wall for 8 s. Once off the flight's end and below CLIMB_PITCH_DEG it walks
# at the landing's speed; past the end by HIND_CLEAR_M (the tail off the
# last step) and under CLIMB_PITCH_DEG for LEVEL_HOLD_S it is on the landing;
# and no LANDING_NO_PROGRESS_M in LANDING_NO_PROGRESS_S there is a wall.
LANDING_NO_PROGRESS_S = 2.0
LANDING_NO_PROGRESS_M = 0.05
# BLOCKED, LEVEL AND CLEAR (2026-12-14 16:32, PICT 2F-3F, flight 2 in RL): the
# body read 0.0-0.7 deg and a flat height walking 0.02 -> 0.42 m past the top
# -- seen settled -- then stopped against something ahead, and was held
# standing ON THE FLIGHT because 0.42 m is 1 cm short of HIND_CLEAR_M. Blocked
# with the body SEEN SETTLED (TopOutWatch: a window of level pitch and flat
# height while walking) and its centre at least half its length + 2 cm past
# the edge, the hind feet are off the step: it counts as off the flight,
# stopped there. Not seen settled, or nearer the edge: held standing as before.
BLOCKED_CLEAR_M = HALF_LENGTH_M + 0.02
# TOP-OUT STOP (2026-12-13, PICT 2F-3F, the run after OFF THE TOP): level
# settled 0.0-0.2 m past the end, then the walk-on of STAIRS_CLEAR_TOP_M took
# the robot on until the glass stopped it 0.61 m past -- its nose against the
# far side, where the landing's turn then had no room. A flight now ends as
# soon as level is confirmed AND the centre is HIND_CLEAR_M +
# TOP_OUT_MARGIN_M past the run's end (the hind feet off the last step,
# whichever way it walks): the walk-on is only the upper bound. The blocked
# and no-progress stops stay as the safety net.
TOP_OUT_MARGIN_M = 0.05
# TOP-OUT SETTLED (2026-12-14, review of the 2026-12-13 PICT runs): the
# odometry distance above is NECESSARY, never enough. One pitch sample under
# CLIMB_PITCH_DEG counted the robot level: on the 23:13 RL climb the body
# read 2.0 deg at 0.04 m past the end and 0.8 deg at 0.09 m (the RL policy
# holds the body level with the hind feet still a riser down) while its
# height was still rising (z 1.32 -> 1.36 -> 1.38 m, then flat). So the
# flight counts done -- off the flight, level-ground rules from then on --
# only once the body is SEEN settled walking off the end (TopOutWatch): over
# the last TOP_OUT_PLATEAU_S (a gait cycle or more: a bob of 5 +- 6 deg
# settles in its low half of a shorter window), moving at least stairs_level.MIN_MOVE_M, the
# median |pitch - baseline| within TOP_OUT_LEVEL_DEG, every reading under
# CLIMB_PITCH_DEG, and the odometry height within TOP_OUT_Z_RANGE_M. Standing
# still it keeps what it last saw walking, unless a reading breaks it (pitch
# at CLIMB_PITCH_DEG or more, or the height off by TOP_OUT_Z_RANGE_M), so a
# stop against the glass after it keeps it. Thresholds from the real trace
# (tests/fixtures/stairs_topout_rl_20261213.csv, 2 Hz log lines): off the end
# the RL body read 0.1-0.8 deg and its height rose 2 cm in the first 0.23 m,
# then stayed at 1.38 m -- settled from 0.31 m past, before the 0.48 m bound;
# the walk gait's bob off the top was 2-7 deg (median ~4.5: inside 5); a
# straddle (the hind feet on the step) reads +8..+13 deg (11-29) -- outside.
# At the bound reading under CLIMB_PITCH_DEG but not settled, the robot walks
# on to see it settle -- at most TOP_OUT_EXTRA_M (a window and more at the
# landing's 0.12 m/s) past the bound or past StairsConfig.level_at_m (where
# level is expected, which every turning landing was checked for at the
# entry), whichever is further; the landing's window still bounds it. Not
# settled there -- or wherever else the flight would end (the
# walk-on, the window, blocked) -- it stops and HOLDS STANDING ON THE FLIGHT
# (never `ready`, a sit or passive with the hind feet perhaps on the last
# step) and calls for help.
TOP_OUT_PLATEAU_S = 1.0
TOP_OUT_LEVEL_DEG = 5.0
TOP_OUT_Z_RANGE_M = 0.025
TOP_OUT_EXTRA_M = 0.15
# DOWN AT THE BOTTOM (2026-12-14 18:32, PICT 3F -> 2F in RL): going DOWN,
# odometry read the flight ~15 % short. The height was at the landing's
# level from "along 3.14/3.41 m" (and pitched 14-16 deg on the last steps
# from 2.97, level from 3.20), but the stop waited for odometry to say
# HIND_CLEAR_M + TOP_OUT_MARGIN_M past the end (3.84): ~1.07 m past in
# truth, the nose at the landing's glass, and the landing's line-up --
# planned on that odometry while lost -- laid the live scan's glass ~0.6 m
# too near and was refused. The height is the better witness here: it
# closed at 2.00 m against the map's 2.015 m. While any foot is still on a
# step the body's height is at least about half a riser above the level it
# walks down to (its feet's mean, the RL gait's level hold included), and
# the body's height reaches that level no sooner than its centre reaches
# the flight's end on a straight slope. So once the odometry height has
# been down by the flight's drop less DESCENT_LOW_TOL_M (at most
# DESCENT_LOW_RISER_SHARE of a riser: under half of one) for
# DESCENT_LOW_HOLD_S, at least FLIGHT_DONE_FRACTION along and pitched
# under CLIMB_PITCH_DEG (18:32 read 1.96 m down still pitched 14-17 deg on
# the last steps: a centimetre of height is no margin alone), the centre was
# past the slope's end less that tolerance's share of the run when it
# first read so: the geometry pose is moved on along the flight to there,
# if odometry says less (never back). Nothing else changes: the stop still
# needs odometry HIND_CLEAR_M past the end from that point AND the body
# seen settled (TOP-OUT SETTLED), so this only takes out the slip before
# the bottom -- never a step's worth of the hind clearance. Going up nothing
# changes: the height at the top proves nothing about the hind feet.
DESCENT_LOW_TOL_M = 0.05
DESCENT_LOW_RISER_SHARE = 0.3
DESCENT_MIN_DROP_M = 0.3
DESCENT_LOW_HOLD_S = 0.3
# Steering (call; tune on hardware).
K_YAW = 1.2                      # rad/s per rad of heading error (level ground)
MAX_YAW_RATE = 0.4               # rad/s on a landing walk
# FLIGHT DRIVE (2026-12-13, PICT 2F-3F) -- the operator's, from their own
# recorded remote climb: the forward stick held FULL the whole way (0.97
# mean; a flight in 8.6 s); the heading, which swung up to 52 deg, put back
# with short firm turn-stick bursts of 0.8 (the robot answering ~1-1.4
# rad/s) in either direction, and nothing in between; the descent much
# slower (~a quarter stick, pausing). On flat ground the robot has no yaw
# bias; on steps a foot catching a nose twists it either way. The
# controller's own climbs that day failed on the flight: a duty-cycled
# -0.18 rad/s trim let the heading drift +2.7 -> +11.6 deg (15-17 on
# others), the forward command sank 0.64 -> 0.46 with the error, it stalled
# ~0.3 m along at pitch 30 deg, the hind legs shuddered, the "stuck" rule
# safe-stopped it, and an in-place straighten on a step did nothing. So on a
# flight:
#   * forward is STEADY: climbing StairsConfig.vx (STAIRS_VX 0.64) as a SPEED
#     -- /joy stick 1.0 on joy_mapping.FORWARD_CURVE, full stick like the
#     operator -- and descending StairsConfig.descend_vx (STAIRS_DESCEND_VX,
#     DESCEND_VX 0.2 m/s, ~stick 0.45). Never slowed for heading error.
#   * the yaw is 0 or a BURST of +-StairsConfig.flight_burst_wz
#     (STAIRS_FLIGHT_BURST_WZ, FLIGHT_BURST_WZ 0.6 rad/s since NATURAL WALK on /joy):
#     a burst starts at BURST_ON_DEG off the line being steered for and is held
#     until within BURST_OFF_DEG (or past it); nothing smaller ever goes out,
#     so /joy sees one steady stick for the whole burst. Past BURST_LATERAL_ON_M
#     off the flight's axis the line steered for bends BURST_LATERAL_BEND_DEG
#     towards the axis, until back within BURST_LATERAL_OFF_M.
#     StairsConfig no longer carries a yaw-rate CAP for the flight
#     (STAIRS_FLIGHT_YAW_RATE_MAX, "a small trim only", stays stairs_nav2's).
#   * OFF_LINE_STOP_DEG off the flight's own line: stop, hold standing.
#   * STUCK = the height not changing: odometry z within STALL_DZ_M for STALL_S
#     on the stairs proper (on the flight, before its end, not yet level) --
#     slow progress along the line is not stuck. The flight watchdog stays.
# Nothing here assumes STAIRS_SPEED_RATIO 10 (the operator drove at ~60): the
# numbers are sticks/rates the robot scales by its own speed %.
DESCEND_VX = 0.2
FLIGHT_BURST_WZ = 0.6
BURST_ON_DEG = 8.0
BURST_OFF_DEG = 2.0
# NATURAL WALK (2026-12-13, PICT 2F-3F): the raw heading on a flight swings
# +-8 deg with every step, and bursts at 1.0 rad/s triggered off it chased
# the gait's own rock -- a burst left and right every half second, the
# heading -22..+16 deg, a walk that looked forced. The burst rule now reads
# the heading error averaged over HEADING_FILTER_S (a first-order filter),
# so only a real drift turns the robot, and turns at 0.6 rad/s.
HEADING_FILTER_S = 1.0
BURST_LATERAL_ON_M = 0.15
BURST_LATERAL_OFF_M = 0.05
BURST_LATERAL_BEND_DEG = 10.0
OFF_LINE_STOP_DEG = 40.0
STALL_DZ_M = 0.05
STALL_S = 6.0
FLIGHT_LOG_S = 0.5
# CENTRE LINE (2026-12-13, PICT 2F-3F: the operator saw the robot bump the
# side rail about twice; flight 1 ran +0.10..+0.18 m left of its axis the
# whole climb, steered on heading alone). The line steered for leans towards
# the axis by LATERAL_LEAN_DEG_PER_M of the lateral offset, at most
# LATERAL_LEAN_MAX_DEG: never a burst by itself (under BURST_ON_DEG), but a
# drift towards the rail fires one sooner and every burst ends pointing back
# at the centre. Past BURST_LATERAL_ON_M the BURST_LATERAL_BEND_DEG bend
# takes over as before.
LATERAL_LEAN_DEG_PER_M = 30.0
LATERAL_LEAN_MAX_DEG = 5.0
# Each flight's own watchdog: its run at the climb speed x DEADLINE_FACTOR +
# DEADLINE_MARGIN_S, from its first step, finishing or not (a descent's speed
# scaled by descend_vx / vx).
YAW_QUANTUM = 0.05               # rad/s: the held sequence is re-issued only on a change this big
# Alignment's own turns end within this (the line-up wants 3 deg in all).
ALIGN_TURN_DONE_DEG = 1.0
ALIGN_STRAIGHT_DONE_M = 0.02
ALIGN_SPEED_FACTOR = 0.5         # alignment walks at this fraction of STAIRS_VX
# BLOCKED (2026-12-13, PICT 2F-3F landing): a line-up straight walked 1.23 m,
# then stood pressed against the landing's side for ~20 s while forward kept
# being sent, until its deadline. A line-up move that makes under
# ALIGN_NO_PROGRESS_M (straight) or ALIGN_NO_PROGRESS_DEG (turn) in
# ALIGN_NO_PROGRESS_S while commanded stops and raises LineUpBlocked; the
# alignment loop re-plans from there.
ALIGN_NO_PROGRESS_S = 2.0
ALIGN_NO_PROGRESS_M = 0.04
ALIGN_NO_PROGRESS_DEG = 3.0
# A SLOW LAST TURN (2026-12-14): with under ALIGN_NO_PROGRESS_DEG +
# ALIGN_TURN_DONE_DEG left, a correct slow final turn could never make 3 deg
# before it was done, and was called blocked. The progress a turn must make
# in ALIGN_NO_PROGRESS_S is ALIGN_NO_PROGRESS_DEG, or half of what is left
# beyond ALIGN_TURN_DONE_DEG when less -- never under ALIGN_MIN_TURN_PROGRESS_DEG,
# far above the yaw's jitter standing still (under 0.1 deg on 2026-12-13
# 23:14, the 11 s the robot stood short of its last turn). A turn that does
# not move at all, a few degrees left or many, is still blocked in
# ALIGN_NO_PROGRESS_S.
ALIGN_MIN_TURN_PROGRESS_DEG = 0.5
# A WEAK LAST TURN (2026-12-23, PICT 2F flight 1): in RL, asked 0.15-0.2 rad/s
# (/joy's smallest turn stick) the robot stood still with 8 deg to go on open
# floor; that was called blocked, the sliver ahead taken as a wall, and the
# climb refused. A line-up turn not making its progress is asked harder,
# from ALIGN_TURN_PUSH_AFTER_S and up to TURN_RATE over ALIGN_TURN_PUSH_OVER_S,
# before ALIGN_NO_PROGRESS_S calls it blocked. What it took is kept until the
# turn ends or passes its target.
ALIGN_TURN_PUSH_AFTER_S = 0.4
ALIGN_TURN_PUSH_OVER_S = 0.8
TURN_RATE = 0.4                  # rad/s turning in place on a landing
MIN_TURN_RATE = 0.15
TURN_DONE_DEG = 3.0
TURN_TIMEOUT_S = 20.0
HALF_BODY_M = 0.4                # half the body length + the footprint margin (stair_align)
LEVEL_CREEP_M = 0.1              # walked while pitch holds level for STAIRS_LEVEL_HOLD_S
# Where the body's centre stands, past a flight's last edge, when level is
# confirmed coming off it (the body straddles the top -- +13 deg there on
# 2026-11-29 -- then the level hold's creep): stairs_alignment.LEVEL_AT_M,
# StairsConfig.level_at_m (STAIRS_LEVEL_AT_M). Since 2026-12-12 it is ONE
# entry rule for every mode (walk_on_problem); at run time the walk stops on
# the level event (+ the walk-on) whatever this says, and holds standing at
# the window's far end if level never came.
# DEAD RECKONING (2026-12-12). Going DOWN in controller mode nothing re-anchors
# odometry between the top and the bottom (the robot is localised on the
# upper floor, a different frame), so where it believes it stops on a landing
# can be short of the truth by this fraction of the distance walked since the
# line-up at the top (the simulator's odometry reads 3 % short: 0.14 m on
# PICT's flight; on hardware unmeasured). The walk-on window's far end is cut
# by it there, so the front rule holds in TRUTH, and the line-up is planned
# from the worst-case true stop too. Going up a localised fix re-anchors
# before the landing's turn; the hybrid and nav2 plan landings on the
# localiser.
DEAD_RECKON_FRACTION = 0.03
DEAD_RECKON_FROM_M = 0.9         # the line-up at the top: at most this before the first edge
APPROACH_M = 0.3                 # landing, no aligner: stand this far before the next flight's first riser
ARRIVED_M = 0.12
REALIGN_TOL_M = 0.15
LANDING_SPEED_FACTOR = 0.6       # landing walks at this fraction of STAIRS_VX
TICK_S = 0.1
LEVEL_SETTLE_S = 2.0             # a stop on level ground waits at most this for the unwind
FIX_JUMP_LIMIT_M = 0.5           # a localiser fix further than this from dead reckoning is ignored...
# ...or, if larger, this fraction of the odometry walked since the last
# anchor, at most FIX_JUMP_MAX_M (2026-12-14, COEX 30 steps in the sim: a
# sound 0.52 m landing fix after ~10 m of odometry was refused at a flat 0.5 m,
# and the line-up planned on the drift). Dead reckoning's error grows with the
# walk (the sim's 3 % of distance plus 0.5 deg/m of yaw: ~0.45 m after 9 m);
# PICT's 12-step flights (~5 m) stay at the base.
FIX_JUMP_PER_M = 0.07
FIX_WALK_STEP_M = 0.05           # odometry counts as walked only in moves this long (not standing jitter)
FIX_JUMP_MAX_M = 1.0
FIX_HEADING_LIMIT_DEG = 15.0     # a fix this far off dead reckoning's heading is ignored too
HELP_LINE = "stairs_help"
EXCUSE_LINE = "excuse_me"


def dead_reckoning_m(plan: Optional[StairsPlan], window: WalkOn) -> float:
    """How far short of the truth the controller's belief may be where it
    stops on `window`'s landing (DEAD RECKONING): DEAD_RECKON_FRACTION of the
    walk from the top line-up to that flight's end. 0 without a dead-reckoned
    `plan`."""
    if plan is None:
        return 0.0
    segs = plan_segments(plan)
    walked = DEAD_RECKON_FROM_M + sum(math.hypot(e[0] - s[0], e[1] - s[1]) for _k, s, e in segs[:window.flight + 1])
    return DEAD_RECKON_FRACTION * walked
HOLD_STATE = "balance_stand"   # standing: allowed on a flight (a take-over stands the robot up)
WALK_GAIT = "walk"
ESTOP_STATE = "emergency"
# Why the controller stopped when a second E-Stop held the robot on a flight
# (spec 2026-12-12 section 1: never cut the motors on a flight).
HELD_REASON = "estop_hold: E-Stop pressed again on the flight -- stopped, holding standing, motors on"
# What the adapter may still be told while the robot is on a flight.
# Only the stand and RL: every flight is walked in RL, and a gait is never
# switched on the stairs (operator, 2026-12-14) -- not to walk, not by a
# take-over. An operator on a flight drives in RL.
STATES_ALLOWED_ON_FLIGHT = frozenset({HOLD_STATE, "rl"})
# The gait every flight of stairs is walked in (0.0.50; shared
# robot_capabilities quad stairs_gait): RL, always -- the operator's call
# (2026-12-14). No step, run, mission or STAIRS_GAIT chooses another, and a
# staircase is never walked in flying_trot or walk. Only quads climb.
STAIRS_GAIT: str = capabilities_for("quad").stairs_gait or "rl"
# The gaits a manual /joy drive keeps the robot in (joy_driver.JOY_GAITS).
JOY_DRIVEN_GAITS = frozenset({WALK_GAIT, "flying_trot", "rl"})


class FlightEnd:
    """Where the controller's last flight ended (TOP-OUT STOP), for the
    landing's line-up: `past_m` the centre past the run's end; `blocked` it
    stopped against something (the landing is no deeper than the body's front
    there); `odom` the raw odometry pose (x, y, yaw) and `pose` the geometry
    pose it was at, so a landing can be planned on odometry from there when
    the map localiser is lost (`StairsController.pose_from_flight_end`)."""

    def __init__(self, plan: Any, segment: int, past_m: float, blocked: bool,
                 odom: Tuple[float, float, float], pose: Tuple[float, float, float]) -> None:
        self.plan, self.segment, self.past_m, self.blocked = plan, segment, past_m, blocked
        self.odom, self.pose = odom, pose


def descent_low(plan: Any, i: int) -> Optional[Tuple[float, float]]:
    """DOWN AT THE BOTTOM: (how far the odometry height must fall from the
    top for flight `i` of a descent to count as at the bottom, the flight's
    drop by the map), or None -- not a descent, not a flight, or a drop
    under DESCENT_MIN_DROP_M (nothing to tell apart)."""
    if plan is None or getattr(plan, "direction", None) != "down" or not getattr(plan, "path", None):
        return None
    segs = plan_segments(plan)
    if not (0 <= i < len(segs)) or segs[i][0] != "flight":
        return None
    drop = segs[i][1][2] - segs[i][2][2]
    if not math.isfinite(drop) or drop < DESCENT_MIN_DROP_M:
        return None
    meta = tuple(getattr(plan, "segment_meta", ()) or ())
    steps = meta[i][1] if i < len(meta) and meta[i][1] else None
    tol = min(DESCENT_LOW_TOL_M, DESCENT_LOW_RISER_SHARE * drop / steps) if steps else DESCENT_LOW_TOL_M
    return drop - tol, drop


class TopOutWatch:
    """TOP-OUT SETTLED: whether the body has been seen settled walking off a
    flight's end. `update(t, x, y, pitch_deg, z)` takes one reading OFF THE
    END (|pitch - baseline| in degrees; z the odometry height, None or not
    finite: pitch alone); `reset()` when back on the flight. `settled` is the
    last window's verdict while walking; standing still it keeps it, cleared
    only by a reading that breaks it; `why()` says what is missing."""

    def __init__(self, plateau_s: float = TOP_OUT_PLATEAU_S, level_deg: float = TOP_OUT_LEVEL_DEG,
                 max_deg: float = CLIMB_PITCH_DEG, z_range_m: float = TOP_OUT_Z_RANGE_M,
                 min_move_m: float = stairs_level.MIN_MOVE_M) -> None:
        self.plateau_s, self.level_deg, self.max_deg = plateau_s, level_deg, max_deg
        self.z_range_m, self.min_move_m = z_range_m, min_move_m
        self.reset()

    def reset(self) -> None:
        self._samples: List[Tuple[float, float, float, float, Optional[float]]] = []
        self.settled = False
        self._z_at: Optional[float] = None
        self._last = "nothing read off the end yet"

    def update(self, t: float, x: float, y: float, pitch_deg: float, z: Optional[float]) -> bool:
        pitch_deg = abs(pitch_deg)
        z = z if (z is not None and math.isfinite(z)) else None
        if self.settled:
            if pitch_deg >= self.max_deg:
                self.settled = False
                self._last = f"settled, then {pitch_deg:.1f} deg"
            elif z is not None and self._z_at is not None and abs(z - self._z_at) > self.z_range_m:
                self.settled = False
                self._last = f"settled, then the height moved {z - self._z_at:+.2f} m"
            if not self.settled:
                self._samples = []
        self._samples.append((t, x, y, pitch_deg, z))
        while len(self._samples) >= 2 and self._samples[1][0] <= t - self.plateau_s:
            self._samples.pop(0)
        first = self._samples[0]
        if t - first[0] < self.plateau_s - 1e-9:
            if not self.settled:
                self._last = f"{t - first[0]:.1f} of {self.plateau_s:g} s read off the end"
            return self.settled
        moved = math.hypot(x - first[1], y - first[2])
        if moved < self.min_move_m:
            # Standing still proves nothing (balance_stand levels a body on a
            # step): what was seen walking stands, or nothing is.
            if not self.settled:
                self._last = f"moved {moved:.2f} m over the last {self.plateau_s:g} s"
            return self.settled
        pitches = sorted(s[3] for s in self._samples)
        median = pitches[len(pitches) // 2] if len(pitches) % 2 else (
            pitches[len(pitches) // 2 - 1] + pitches[len(pitches) // 2]) / 2
        zs = [s[4] for s in self._samples if s[4] is not None]
        z_range = (max(zs) - min(zs)) if zs else 0.0
        problems = []
        if median > self.level_deg:
            problems.append(f"pitch median {median:.1f} deg")
        if pitches[-1] >= self.max_deg:
            problems.append(f"pitch up to {pitches[-1]:.1f} deg")
        if z_range > self.z_range_m:
            problems.append(f"height moving {z_range:.2f} m")
        if problems:
            self.settled = False
            self._last = ", ".join(problems) + f" over the last {self.plateau_s:g} s"
            return False
        self.settled = True
        self._z_at = sum(zs) / len(zs) if zs else None
        self._last = f"settled (pitch median {median:.1f} deg, height within {z_range:.2f} m)"
        return True

    def why(self) -> str:
        return self._last


@dataclass(frozen=True)
class StairsConfig:
    enabled: bool = False
    speed_ratio: int = 10
    vx: float = 0.64
    # No gait here: every staircase is walked in STAIRS_GAIT (rl, 0.0.50),
    # and the device's STAIRS_GAIT setting is ignored (config.py). The
    # controller puts the robot in the run's level gait when it is done
    # (traverse level_gait / pending_level_gait; walk by default).
    # Ground speed along a flight, for the finishing deadline only -- NOT the
    # stick command. ~0.2 m/s is an estimate from 2026-11-29 (two ~2.7 m
    # flights and a landing in ~32 s of the 67 s climb), not a measurement.
    climb_speed_mps: float = 0.2
    # +1: a positive vyaw turns the robot anticlockwise (yaw increases).
    # Verify standing still on level ground before any climb (guide 23 H2.0).
    yaw_sign: float = 1.0
    # Level = |pitch - baseline| <= level_pitch_deg, held level_hold_s.
    level_pitch_deg: float = LEVEL_PITCH_DEG
    level_hold_s: float = LEVEL_HOLD_S
    # The walk-on past a flight's level point, at flight speed, still level.
    clear_top_m: float = CLEAR_TOP_M
    # FLIGHT DRIVE (2026-12-13, the operator's drive): the descent's steady
    # forward speed (STAIRS_DESCEND_VX), and the yaw rate of a steering burst
    # on a flight (STAIRS_FLIGHT_BURST_WZ) -- a firm turn held briefly, not a
    # cap on a trim.
    descend_vx: float = DESCEND_VX
    flight_burst_wz: float = FLIGHT_BURST_WZ
    # Where level is confirmed coming off a flight (STAIRS_LEVEL_AT_M): the
    # entry check for turning landings and straight-landing arrivals only.
    level_at_m: float = LEVEL_AT_M
    # FLIGHT CENTRING (STAIRS_FLIGHT_CENTRING, stairs_flight_centring.py):
    # steer a flight on the local scan's sides as well as odometry. Off (the
    # default): the flight is steered exactly as before and no scan is read.
    flight_centring: bool = False


@dataclass(frozen=True)
class StopDecision:
    deferred: bool
    deadline_s: Optional[float] = None
    holding: bool = False

    def result(self) -> Dict[str, Any]:
        """ESTOP's ack result when it is deferred."""
        out: Dict[str, Any] = {"deferred_until_level": True,
                               "deadline_s": None if self.deadline_s is None else round(self.deadline_s, 1)}
        if self.holding:
            out["holding_on_flight"] = True
        return out


@dataclass(frozen=True)
class _Seg:
    kind: str
    start: Tuple[float, float]
    end: Tuple[float, float]

    @property
    def heading(self) -> float:
        return math.atan2(self.end[1] - self.start[1], self.end[0] - self.start[0])

    @property
    def run_m(self) -> float:
        return math.hypot(self.end[0] - self.start[0], self.end[1] - self.start[1])


class CannotStartFlight(RuntimeError):
    """The controller could not start a flight and the robot never left level
    ground (STAIRS_MODE=hybrid's fallback, spec 2026-12-12 section 2): no
    fresh odometry, no level baseline, no live pose to anchor on, the speed or
    gait refused, the drive unusable, or a drive that did not move the robot
    at the foot. Raised only with `fallback_ok` (traverse's segment mode), no
    stop pending and the robot not on the flight; the drive is stopped."""


class _SafeStop(Exception):
    def __init__(self, reason: str) -> None:
        super().__init__(reason)
        self.reason = reason


class _LevelStop(Exception):
    """Unwinds to traverse() after stopping on level ground for a request."""


def turn_progress_needed_deg(left_deg: float) -> float:
    """A SLOW LAST TURN: the degrees a line-up turn with `left_deg` still to
    go must make in ALIGN_NO_PROGRESS_S not to be blocked."""
    return max(ALIGN_MIN_TURN_PROGRESS_DEG,
               min(ALIGN_NO_PROGRESS_DEG, 0.5 * (abs(left_deg) - ALIGN_TURN_DONE_DEG)))


def _height_moved(start: Any, odom: Any, dz_m: float) -> bool:
    """Odometry height changed by at least `dz_m` since `start` (SHORT
    FLIGHTS). False whenever either height is missing or not finite."""
    z0, z = getattr(start, "z", None), getattr(odom, "z", None)
    if not isinstance(z0, (int, float)) or not isinstance(z, (int, float)):
        return False
    if not (math.isfinite(z0) and math.isfinite(z)):
        return False
    return abs(z - z0) >= dz_m


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


def segments_of(plan: StairsPlan) -> List[_Seg]:
    """The plan's segments in travel order; a zone's single flight becomes one."""
    if plan.path:
        return [_Seg(kind, (s[0], s[1]), (e[0], e[1])) for kind, s, e in plan.path]
    start = plan.entry_xy
    end = (start[0] + plan.length_m * math.cos(plan.heading_rad),
           start[1] + plan.length_m * math.sin(plan.heading_rad))
    return [_Seg("flight", start, end)]


class StairsController:
    """The real StairsTraversal (module docstring). One per bridge."""

    def __init__(
        self,
        adapter,
        config: StairsConfig,
        *,
        odometry: Callable[[], Optional[Odometry]],
        position: Callable[[], Any] = lambda: None,
        posture: Callable[[], str] = lambda: "unknown",
        estop_active: Callable[[], bool] = lambda: False,
        switch_floor: Optional[Callable[..., Awaitable[Any]]] = None,
        publish: Callable[[], None] = lambda: None,
        persist: Callable[[Optional[dict]], None] = lambda _state: None,
        voice=None,
        obstacle_ahead: Optional[Callable[[], Optional[bool]]] = None,
        suspend_nav: Optional[Callable[[], Optional[Callable[[], None]]]] = None,
        active_floor: Optional[Callable[[], Optional[int]]] = None,
        driver: Optional[VelocityDriver] = None,
        aligner=None,
        clock: Callable[[], float] = time.monotonic,
        sleep: Callable[[float], Awaitable[None]] = asyncio.sleep,
        pending_level_gait: Callable[[], Optional[str]] = lambda: None,
        local_scan: Optional[Callable[[], Any]] = None,
    ) -> None:
        self._adapter = adapter
        self.config = config
        # MISSION GAIT CONTROL (0.0.50). The level gait the run wants NOW, read
        # at each level-ground switch point (the exit): an operator's LiveOps
        # change made while the robot is on the stairs lands there, never on a
        # flight. None: the traverse's own level_gait. The mission host sets
        # it for a run's Stairs step (BridgeExecutorHost.stairs).
        self.pending_level_gait = pending_level_gait
        # The flight gait (always STAIRS_GAIT), the traverse's level gait
        # (traverse(level_gait=...)), and the gait the drive is sent in now.
        self._gait: str = STAIRS_GAIT
        self._level_gait: str = WALK_GAIT
        self._drive_gait: str = STAIRS_GAIT
        self._odometry = odometry
        self._position = position
        self._posture = posture
        self._estop_active = estop_active
        self._switch_floor = switch_floor
        self._publish = publish
        self._persist = persist
        self._voice = voice
        self._obstacle_ahead = obstacle_ahead
        self._suspend_nav = suspend_nav
        # The floor the nav stack runs on now (multi-floor work), or None when
        # unknown: a staircase is refused from any floor but its start floor.
        self._active_floor = active_floor
        self._clock = clock
        self._sleep = sleep
        # The flight's held command. Wired (stairs_wiring): the bridge's own
        # drive channel (stairs_drive.ChannelStairsDrive -- /joy or gRPC, as
        # DRIVE_CHANNEL says), which command_sender leaves running through a
        # deferred E-Stop. Unwired (tests, a bridge with no drive channel): a
        # private VelocityDriver that nothing else holds.
        self._driver = driver if driver is not None else VelocityDriver(adapter, clock=clock)
        # stairs_alignment.StairsAligner (2026-12-12): lines the robot up with
        # each flight before it steps on (controller mode). None: no line-up
        # beyond the landing's turn (tests, an older wiring).
        self.aligner = aligner
        # StairsState.alignment: the last line-up (kept across a walk).
        self.alignment_note: Optional[str] = None
        # Where the last flight walked ended (FlightEnd; kept past the walk,
        # for the hybrid's landing line-up).
        self.flight_end: Optional[FlightEnd] = None
        # The nav relay's newest local scan with its age (NavLink.local_scan),
        # read on a flight only with config.flight_centring (FLIGHT CENTRING).
        self._local_scan = local_scan
        self._reset()

    def _reset(self) -> None:
        self._walk_on: Dict[int, WalkOn] = {}
        # The plan whose landings are dead-reckoned, while the entry checks run.
        self._dr_plan: Optional[StairsPlan] = None
        # {flight segment index: level floor walked before its riser beyond
        # LINE_UP_STANDOFF_M}, from the line-up's chosen standoff.
        self._lead_m: Dict[int, float] = {}
        self._engaged = False
        self._plan: Optional[StairsPlan] = None
        self._segs: List[_Seg] = []
        self._index = 0
        self._phase: Optional[str] = None
        self._on_flight = False        # past ENTRY_LEVEL_M on a flight (or holding there)
        self._request: Optional[str] = None
        self._deferred_estop = False   # the E-Stop this controller owes the robot
        self._deadline: Optional[float] = None
        self._finishing_reason: Optional[str] = None
        self._released: Optional[str] = None
        self._settled = asyncio.Event()
        self._wake = asyncio.Event()
        self._t_odom: Optional[Tuple[float, float, float]] = None  # (dx, dy, dyaw) odom -> geometry
        self._t_start: Optional[Tuple[float, float, float]] = None  # odom -> the start floor's frame
        self._recovery: Optional[asyncio.Task] = None
        # Where a level stop happened ("entry" | "landing"), and whether a
        # request met the last flight's end (the staircase is then complete).
        self._stop_where = "entry"
        self._stop_at_end = False
        self._holding_on_flight_after = False
        self._left_on_flight_carry = getattr(self, "_left_on_flight_carry", False)
        self._left_level_since: Optional[float] = getattr(self, "_left_level_since", None)
        self._left_at: Optional[Tuple[float, float]] = getattr(self, "_left_at", None)
        self._hold_started = asyncio.Event()
        self._release_pending: Optional[str] = None   # a take-over / stop waiting when a hold begins
        self._sent_estop = False                      # this controller sent `emergency`: send nothing after
        # A second E-Stop stopped the walk on the flight (hold_now): the robot
        # holds standing there, the latch stays, the guard stays up and the
        # call for help goes on. Never carried past a climb.
        self._held_by_estop = False
        # The state this controller is sending itself right now: the guard
        # lets it through (the hold's `balance_stand`, a level stop's `ready`
        # or `emergency`).
        self._own_target: Optional[str] = None
        # The level baseline (deg), kept past the climb for left_on_flight;
        # None after a restart (absolute 0 is then all there is).
        self._baseline_deg: Optional[float] = getattr(self, "_baseline_deg", None)
        # StairsState.held_standing: True holding standing, False lay down
        # (`ready`) or cut on level ground, None while walking.
        self._held_standing: Optional[bool] = None
        # traverse(only_segment=...): one flight of a walk someone else owns
        # (stairs_hybrid.py); `fallback_ok`: a failure to start is raised as
        # CannotStartFlight rather than handled here.
        self._segment_mode = False
        self._fallback_ok = False
        self._previous_ratio: Optional[int] = None
        # FLIGHT DRIVE: the burst under way (+1 / -1, the turn's sign before
        # yaw_sign; 0: none) and the lateral bend's side (0: none).
        self._burst = 0.0
        self._lateral_bend = 0.0

    # --- the StairsTraversal hook -----------------------------------------------

    def unsupported_reason(self, robot_type: Optional[str]) -> Optional[str]:
        if not self.config.enabled:
            return STAIRS_NOT_SUPPORTED_BY_SDK
        if robot_type != "quad":
            # Wheel: `climb` is unmeasured. Unknown: cannot tell it is point-foot.
            return STAIRS_NOT_SUPPORTED_BY_SDK
        return self.drive_refusal()

    def drive_refusal(self) -> Optional[str]:
        """Why this controller's drive cannot walk a flight in STAIRS_GAIT, or
        None. RL is driven on /joy only (drive_channel._pick never falls back
        to gRPC for it), so a bridge with no /joy channel (DRIVE_CHANNEL=grpc)
        is refused at the entry, before anything moves -- never discovered
        at the first drive. A driver that cannot say (the controller's own
        gRPC stream, the tests' fakes) is not refused here."""
        why = getattr(self._driver, "refusal_for", None)
        reason = why(STAIRS_GAIT) if callable(why) else None
        if reason is None:
            return None
        return f"{STAIRS_NOT_SUPPORTED_BY_SDK}: stairs are climbed in {STAIRS_GAIT}, and {reason}"

    async def traverse(self, plan: StairsPlan, *, only_segment: Optional[int] = None,
                       fallback_ok: bool = False, start_pose: Optional[Tuple[float, float, float]] = None,
                       standoff_m: Optional[float] = None, level_gait: Optional[str] = None,
                       resume: Optional[StairsResume] = None) -> None:
        """Walk `plan`. `only_segment` (STAIRS_MODE=hybrid, stairs_hybrid.py):
        walk that one flight of the plan and stop on the level ground past it
        -- no floor checks, no floor switch, no alignment (the caller does
        those), and a stop pending at its end is raised as StairsStopped
        (where "landing", or "entry" before the first flight) for the caller
        to decide; the robot must be localised in the plan's frame. With
        `fallback_ok`, a failure to start is raised as CannotStartFlight.
        `start_pose`: where the robot stands now in the plan's frame, as the
        caller's line-up measured it (relative to the flight edge it lined up
        on, so the centre line steered is the one lined up on); None: the
        live localised pose. `standoff_m`: the standoff that line-up chose
        (the flight's entry and climb checks start that much further back
        than LINE_UP_STANDOFF_M); None: LINE_UP_STANDOFF_M.
        Every flight is walked in STAIRS_GAIT (rl, 0.0.50), switched into
        standing on level ground before the first riser. `level_gait`: the
        gait the robot is put in on the level ground past it (None: walk), unless
        pending_level_gait() names another by then. Switched only standing on
        level ground, never on a flight, and not after a stop (the robot then
        stands in its gait; the next walk's own start switches it). `resume`
        (stairs_step RESUME ON A LANDING): go on from the landing a walk of
        this controller stopped on -- the same plan and odometry frame, no
        entry check, no line-up at the entry, no flight walked again."""
        if self._engaged:
            raise RuntimeError("a staircase is already being walked")
        why = self.drive_refusal()
        if why is not None:
            raise RuntimeError(why)
        if resume is not None:
            if only_segment is not None:
                raise RuntimeError("a resume goes on with the whole staircase, not one flight")
            plan = resume.plan
        segs = segments_of(plan)
        if not any(s.kind == "flight" for s in segs):
            raise RuntimeError("the staircase has no flight")
        segment_mode = only_segment is not None
        if not segment_mode and resume is None:
            self.flight_end = None
        if segment_mode and not (0 <= int(only_segment) < len(segs) and segs[only_segment].kind == "flight"):
            raise RuntimeError(f"segment {only_segment} is not a flight of this staircase")
        fallback_ok = bool(fallback_ok and segment_mode)
        needs_switch = (not segment_mode and plan.start_floor is not None and plan.end_floor is not None
                        and plan.start_floor != plan.end_floor and plan.path)
        available = getattr(self._switch_floor, "available", None)
        if needs_switch and (self._switch_floor is None or (callable(available) and not available())):
            raise RuntimeError("this bridge cannot switch floor (SET_FLOOR is not available)")
        floor_now = self._floor_now()
        if (not segment_mode and resume is None and floor_now is not None and plan.start_floor is not None
                and floor_now != plan.start_floor):
            raise RuntimeError(f"the robot is on floor {floor_now}, not this staircase's start floor "
                               f"{plan.start_floor}")
        if (not segment_mode and resume is None and plan.direction == "down"
                and getattr(plan, "anchor_source", "") == "assumed"
                and (self.aligner is None or not self.aligner.can_detect)):
            # stairs_step DESCENT ANCHOR: no usable placement, nothing to see
            # the top edge with -- every landing would be dead-reckoned from
            # a guess. Refused at the top, before anything moves.
            raise RuntimeError("alignment refused: the descent's anchor is unknown -- the floors have no usable "
                               "placement and there is no stairs detector to find the top edge")
        # The walk-on off every flight onto a TURNING landing (WALK-ON): the
        # landing's free depth (the map's landing cut by the planning grid).
        if resume is not None:
            windows = {}    # checked at the entry; the walk-on is the token's
        elif self.aligner is None:
            windows = walk_on_windows(plan, lambda i: self._landing_space(plan, i))
        else:
            windows = await asyncio.to_thread(walk_on_windows, plan, lambda i: self._landing_space(plan, i))
        # DEAD RECKONING: a descent walked by the controller alone.
        dr_plan = plan if (not segment_mode and plan.entry_in_geometry is not None) else None
        self._dr_plan = dr_plan
        try:
            for window in windows.values():
                why = self.landing_arrivals(window)
                if isinstance(why, str):
                    # Refused at the entry (or, a flight of the hybrid's, at its
                    # foot on level ground) -- never discovered on the landing.
                    raise RuntimeError(f"alignment refused: landing_too_small: {why}")
            if not segment_mode and resume is None and self.aligner is not None:
                # Every landing must be big enough to line up on: refused here,
                # at the entry, never on the landing.
                problem = await asyncio.to_thread(landing_fit_problem, plan, self.landing_arrivals,
                                                  lambda i: self._landing_space(plan, i))
                if problem is not None:
                    raise RuntimeError(f"alignment refused: {problem}")
        finally:
            self._dr_plan = None
        odom = self._fresh_odometry()
        if odom is None and resume is not None:
            # Still standing on the landing: go on from it later.
            raise StairsLandingStop("refused", "no fresh odometry/attitude from the robot", resume)
        if odom is None:
            raise (CannotStartFlight if fallback_ok else RuntimeError)("no fresh odometry/attitude from the robot")
        if segment_mode and start_pose is None and self._map_pose() is None:
            raise (CannotStartFlight if fallback_ok else RuntimeError)(
                "no live, localised pose to anchor the flight on")
        self._left_on_flight_carry = False
        self._reset()
        self._gait = STAIRS_GAIT
        self._level_gait = level_gait or WALK_GAIT
        self._drive_gait = self._gait
        self._segment_mode = segment_mode
        self._fallback_ok = fallback_ok
        # {flight segment index: WalkOn} -- the flight before each turning landing.
        self._walk_on = {w.flight: replace(w, max_m=w.max_m - dead_reckoning_m(dr_plan, w))
                         for w in windows.values()}
        self._engaged = True
        self._plan = plan
        self._segs = segs
        self._index = int(only_segment) if segment_mode else 0
        if segment_mode and standoff_m is not None:
            self._note_standoff(int(only_segment), standoff_m)
        if resume is not None:
            # The frame the walk stopped in: odometry is continuous, so a
            # robot moved on the landing since is still placed by it.
            st = resume.state
            self._index = int(st["segment"])
            self._walk_on = dict(st["walk_on"])
            self._lead_m = dict(st["lead_m"])
            self._t_odom, self._t_start = st["t_odom"], st["t_start"]
            self._walked_m = 0.0
            logger.warning("stairs: going on from landing %d of %s", resume.landing, plan.zone_name)
        else:
            self._anchor(plan, odom)
        if start_pose is not None and segment_mode:
            self._set_transform(tuple(start_pose), odom)
        restore_nav = None
        cancelled = False
        ended_ok = False   # walked to its end: the exit's level gait is owed
        try:
            if self._suspend_nav is not None:
                restore_nav = self._suspend_nav()
            self._set_phase("entering", self._index)
            if not segment_mode and resume is None and self.aligner is not None:
                # Controller mode: walk gait first (the line-up moves), then
                # line up with the first flight, THEN the baseline, standing
                # where the flight starts.
                await self._prepare_walk()
                await self._align_entry(plan)
                self._baseline_deg = await self._capture_baseline()
            else:
                # Before anything is sent: a refusal leaves the robot as it was.
                self._baseline_deg = await self._capture_baseline()
                await self._prepare_walk()
            indices = [self._index] if segment_mode else range(self._index, len(segs))
            for i in indices:
                self._index = i
                if self._stop_at_end:
                    break
                if segs[i].kind == "flight":
                    await self._walk_flight(i, segs[i])
                else:
                    await self._walk_landing(i, segs[i])
            # The far end: level ground.
            await self._driver.stop()
            self._on_flight = False
            self._set_phase("exiting", self._index if segment_mode else len(segs) - 1)
            trigger = self._request
            if segment_mode:
                # One flight of someone else's walk: level ground now. A
                # deferred E-Stop's `emergency` is owed here; anything else
                # pending is the caller's to apply (StairsStopped).
                if trigger == "estop" and self._deferred_estop:
                    await self._deferred_passive()
                if trigger is not None:
                    raise StairsStopped(trigger, self._where_level(),
                                        f"at the end of flight segment {self._index + 1}"
                                        + (" (E-Stop: motors cut on level ground)" if self._sent_estop else ""))
                return
            if trigger == "estop" and self._deferred_estop:
                await self._deferred_passive()
            if self._sent_estop or (trigger == "estop" and self._estop_active()):
                # At the top, under the E-Stop: the motors are cut first (above,
                # on level ground -- the cut never waits on a map load), THEN
                # the floor follows the robot. The swap moves nothing (map
                # servers, zones, /initialpose, a 3-D locate), and the robot IS
                # on the end floor now: leaving nav, zones and the saved pose on
                # the start floor would put every later goal, Set position and
                # restore in the wrong frame. The run still ends estop.
                detail = "E-Stop at the end of the staircase"
                if needs_switch:
                    why = await self._switch_after_estop(plan.end_floor)
                    detail += ("; floor switched" if why is None else
                               f"; floor NOT switched ({why}) -- the robot is on floor {plan.end_floor}: set its "
                               "floor and position (SET_FLOOR with its position) before it walks")
                raise StairsStopped("estop", "landing", detail)
            if needs_switch:
                await self._switch_to(plan.end_floor)
            if trigger == "estop":
                # Pressed and released before the top: the staircase is done
                # and the floor switched, but the run still ends estop.
                raise StairsStopped("estop", "landing", "E-Stop during the staircase (released before the top)")
            ended_ok = True
        except _PendingLevelStop:
            await self._level_stop_actions()
            raise self._as_landing(StairsStopped(self._request or "stop", self._where_level())) from None
        except _LevelStop:
            raise self._as_landing(StairsStopped(self._request or "stop", self._stop_where)) from None
        except _SafeStop as safe:
            await self._hold_and_call(safe.reason)
            raise StairsStopped(self._released or self._request or "stop", "flight", safe.reason) from None
        except asyncio.CancelledError:
            # A bridge shutting down (SIGTERM) mid-staircase: the next bridge
            # must find where the robot is, so the persisted state is kept.
            cancelled = True
            raise
        except StairsStopped as stopped:
            landing = self._as_landing(stopped)
            if landing is stopped:
                raise
            raise landing from stopped
        except Exception as exc:
            if not self._on_flight:
                landing = self._as_landing(exc)
                if landing is exc:
                    raise
                raise landing from exc
            # Never leave a robot mid-flight on an unexpected fault: safe stop.
            logger.exception("stairs: fault on a flight")
            await self._hold_and_call(f"fault: {exc}")
            raise StairsStopped(self._released or self._request or "fault", "flight", str(exc)) from exc
        finally:
            try:
                await self._driver.stop()
            except Exception:  # noqa: BLE001
                logger.exception("stairs: stopping the stream failed")
            if ended_ok:
                await self._exit_into_level_gait()
            previous_ratio = self._previous_ratio
            if previous_ratio is not None and not self._on_flight:
                try:
                    await self._adapter.set_speed_ratio(int(previous_ratio))
                except Exception:  # noqa: BLE001
                    logger.warning("stairs: could not restore speed ratio %s", previous_ratio)
            if restore_nav is not None:
                try:
                    restore_nav()
                except Exception:  # noqa: BLE001
                    logger.exception("stairs: restoring the nav monitors failed")
            self._finish(keep_persisted=cancelled and self._phase not in (None, "entering"))

    def _exit_gait(self) -> str:
        """The level gait to leave the staircase in: the run's wish now
        (pending_level_gait, a LiveOps change), else the traverse's own."""
        try:
            wanted = self.pending_level_gait()
        except Exception:  # noqa: BLE001 -- no wish readable: the traverse's own
            logger.exception("stairs: reading the run's level gait failed")
            wanted = None
        return wanted or self._level_gait

    async def _exit_into_level_gait(self) -> None:
        """Put the robot in the level gait on the level ground past the
        staircase (or one flight of it, in hybrid). Only when it is safe and
        it is this controller's call: never on a flight, never under an
        E-Stop or after this controller cut or laid the robot down, and never
        after a stop request (a take-over, a Stop mission) -- the robot then
        stands in its gait under whoever stopped it, and the next walk's own
        start switches it standing (command_sender._switch_for_walk). A
        refusal is logged, never raised: the next walk switches again. Only
        after a staircase walked to its end (a failure leaves the robot
        standing in its gait), and never for one flight of a hybrid walk
        (segment mode): its landings are walked in the staircase's gait and
        the next leg's start switches."""
        if self._segment_mode:
            return
        target = self._exit_gait()
        if (target == self._gait or self._on_flight or self._request is not None or self._sent_estop
                or self._held_standing is False or self._held_by_estop or self._estop_active()):
            return
        try:
            await self._adapter.set_state(target)
        except Exception:  # noqa: BLE001
            logger.warning("stairs: could not put the robot in %s after a %s staircase", target, self._gait)

    async def drive_in(self, gait: Optional[str], switch: bool = True) -> None:
        """The gait run_primitives drives in outside a walk (0.0.50; the
        hybrid's level-ground moves). `gait` (a line-up before a flight:
        STAIRS_GAIT): the robot is switched into it standing first when it
        is in another gait /joy drives (not with `switch` False: the nav2
        walk's mover, whose first Nav2 goal switches). None (a level goal Nav2 could not
        reach): whatever gait /joy drives that the robot is in now, so nothing
        is switched. Never switches on a flight. Inside a walk the walk's own
        gait stands and this does nothing."""
        if self._engaged:
            return
        try:
            sdk_state = await self._adapter.get_sdk_state()
        except Exception:  # noqa: BLE001 -- unknown: the drive's own start decides
            sdk_state = None
        if gait is None:
            self._drive_gait = sdk_state if sdk_state in JOY_DRIVEN_GAITS else STAIRS_GAIT
            return
        self._drive_gait = gait
        if not switch or self._on_flight or self.left_on_flight:
            return
        if sdk_state != gait and sdk_state in JOY_DRIVEN_GAITS:
            await self._adapter.set_state(gait)

    # --- RESUME ON A LANDING (stairs_step, 2026-12-14) ---------------------------

    def _landing_to_resume(self) -> Optional[int]:
        """The landing (segment index) this walk stands on, past a flight it
        finished and before the next one, or None: not on level ground
        there, a flight of someone else's walk (the hybrid's), an E-Stop."""
        segs, plan, end = self._segs, self._plan, self.flight_end
        if (self._segment_mode or plan is None or not segs or self._on_flight or self._deferred_estop
                or self._sent_estop or self._estop_active()):
            return None

        def finished(k: int) -> bool:
            return end is not None and end.plan is plan and end.segment == k

        i = self._index
        if segs[i].kind == "flight":
            # Finished it (stopped on the landing past it), or never got on
            # it (stopped at its foot, on the landing before it).
            i = i + 1 if finished(i) else i - 1
        if not (0 < i < len(segs) and segs[i].kind == "landing" and segs[i - 1].kind == "flight"
                and finished(i - 1) and any(s.kind == "flight" for s in segs[i + 1:])):
            return None
        return i

    def _as_landing(self, exc: BaseException):
        """`exc` ending the walk on a landing it could go on from, as a
        StairsLandingStop; else `exc` itself."""
        if isinstance(exc, StairsStopped) and (exc.trigger == "estop" or exc.where != "landing"):
            return exc
        landing = self._landing_to_resume()
        if landing is None:
            return exc
        nxt = next(k for k in range(landing + 1, len(self._segs)) if self._segs[k].kind == "flight")
        token = StairsResume(plan=self._plan, flight_segment=nxt, landing=landing + 1,
                             state={"segment": landing, "t_odom": self._t_odom, "t_start": self._t_start,
                                    "walk_on": dict(self._walk_on), "lead_m": dict(self._lead_m)},
                             walker=self)
        if isinstance(exc, StairsStopped):
            trigger = exc.trigger
            detail = f"stopped ({exc.trigger}){': ' + exc.detail if exc.detail else ''}"
        else:
            trigger, detail = "refused", str(exc)
        return StairsLandingStop(trigger, detail, token)

    async def _prepare_walk(self) -> None:
        """The climb's speed ratio and the flight gait (the ratio restored
        when the walk ends). A refusal is a failure to start."""
        try:
            self._previous_ratio = await self._speed_ratio_now()
            await self._adapter.set_speed_ratio(int(self.config.speed_ratio))
            sdk_state = None
            try:
                sdk_state = await self._adapter.get_sdk_state()
            except Exception:  # noqa: BLE001 -- unknown: send walk anyway
                sdk_state = None
            if sdk_state != self._gait:
                await self._adapter.set_state(self._gait)
        except Exception as exc:  # noqa: BLE001
            if self._can_fall_back():
                raise CannotStartFlight(f"the robot refused the climb's speed or gait: {exc}") from exc
            raise

    def _can_fall_back(self) -> bool:
        """A failure now may be handed back as CannotStartFlight."""
        return self._fallback_ok and self._request is None and not self._on_flight

    # --- alignment (controller mode; spec 2026-12-12 section 5) ----------------------

    def _anchor_to_target(self, target: Tuple[float, float, float], seg_index: int, odom: Odometry) -> None:
        """Anchor the geometry frame so the robot stands to the flight at
        `seg_index` exactly as it stands to `target` (its edge and the heading
        to face, in the live map frame): the centre line steered is the one
        lined up on (a detection that moved the edge moves it too)."""
        pose = self._map_pose()
        seg = self._segs[seg_index]
        if pose is None:
            return
        dst = (seg.start[0], seg.start[1], seg.heading)
        self._set_transform(carry(pose, target, dst), odom)

    async def _align_entry(self, plan: StairsPlan) -> None:
        """Line up with the first flight before stepping on it. Going down,
        the robot is localised on the UPPER floor: the flight is carried there
        through the descent's anchor and the line-up happens in that frame,
        after walking back DETECT_DOWN_FROM_M to let the detector see the
        drop. Refused: RuntimeError (nothing has gone onto the flight)."""
        flights = plan_flights(plan)
        if not flights:
            return
        seg_index, prior = flights[0]
        masks = plan_masks(plan)
        anchor = descent_anchor(plan)
        floor = plan.lower_floor
        if anchor is not None and getattr(plan, "anchor_source", "") == "assumed":
            plan = await self._resolve_descent(plan, prior, masks)
            anchor = descent_anchor(plan)
        if anchor is not None:
            prior = carry_prior(prior, anchor[0], anchor[1])
            masks = [carry_polygon(m, anchor[0], anchor[1]) for m in masks]
            floor = plan.upper_floor
        space = self.aligner.entry_space(floor, prior, masks)
        result = await self._align(prior, space=space, pose=self._map_pose, detect=True,
                                   approach_down=prior.direction == "down", entry=True)
        if result is not None:
            self._note_standoff(seg_index, result.standoff_m)
            odom = self._fresh_odometry()
            if odom is not None:
                self._anchor_to_target(result.target, seg_index, odom)

    async def _resolve_descent(self, plan: StairsPlan, prior: FlightPrior, masks) -> StairsPlan:
        """An ASSUMED descent anchor replaced by the detector's confirmed drop
        edge (stairs_alignment.reanchor_descent), the walk re-anchored on it;
        or RuntimeError, refused at the top."""
        anchor = descent_anchor(plan)
        carried = carry_prior(prior, anchor[0], anchor[1])
        space = self.aligner.entry_space(plan.upper_floor, carried,
                                         [carry_polygon(m, anchor[0], anchor[1]) for m in masks])
        self._check_level_request()
        await self._walk_to_detect_point(carried, space, self._map_pose)
        det, why = await self.aligner.detect_drop_edge(carried)
        if det is None:
            self.alignment_note = f"descent refused: no usable floor placement, and {why}"
            self._changed()
            raise RuntimeError(f"alignment refused: the descent's anchor is unknown -- no usable floor placement, "
                               f"and {why}")
        new = reanchor_descent(plan, det)
        top = plan_flights(new)[0][1].edge_xy
        logger.error("stairs: descent anchored on the detector's drop edge (no usable floor placement): exit_pose is "
                     "%.2f m from the top riser", math.hypot(new.entry_in_geometry[0] - top[0],
                                                              new.entry_in_geometry[1] - top[1]))
        self._plan = new
        odom = self._fresh_odometry()
        if odom is not None:
            self._anchor(new, odom)
        return new

    def _note_standoff(self, seg_index: int, standoff_m: float) -> None:
        """The line-up for the flight at `seg_index` stopped `standoff_m`
        before its edge: the walk onto it starts that far back."""
        self._lead_m[seg_index] = max(0.0, float(standoff_m) - LINE_UP_STANDOFF_M)

    async def _align(self, prior: FlightPrior, *, space, pose, detect: bool,
                     approach_down: bool = False, entry: bool = False, far_side=None, detect_frame=None):
        """One line-up through the aligner, executed with this controller's
        own primitives. A stop pending is a stop on level ground."""
        aligner = self.aligner
        if aligner is None:
            return None
        self._check_level_request()
        if approach_down:
            await self._walk_to_detect_point(prior, space, pose)
        try:
            result = await aligner.align(prior, space=space, pose=pose,
                                         execute=lambda prims: self.run_primitives(prims), detect=detect,
                                         should_stop=lambda: self._request, entry=entry,
                                         **({"far_side": far_side} if far_side is not None else {}),
                                         **({"detect_frame": detect_frame} if detect_frame is not None else {}))
        except AlignmentStopped:
            raise _PendingLevelStop() from None
        except AlignmentRefused as refused:
            self.alignment_note = f"{prior.label}: refused -- {refused.reason}"
            self._changed()
            raise RuntimeError(str(refused)) from None
        self.alignment_note = result.note(prior.label)
        self._changed()
        return result

    async def _walk_to_detect_point(self, prior: FlightPrior, space, pose) -> None:
        """Going down: back from the top edge to where the detector can see
        the drop (best effort: no room, or no plan, detects from here)."""
        here = pose()
        if here is None:
            return
        edge_d = math.hypot(here[0] - prior.edge_xy[0], here[1] - prior.edge_xy[1])
        if edge_d >= DETECT_DOWN_FROM_M - 0.05:
            return
        plan = await self.aligner.plan_to_detect_point(prior, space=space, pose=here)
        if plan is None:
            logger.warning("stairs: no room to walk back from the top edge to see the drop -- detecting from here")
            return
        await self.run_primitives(plan)

    async def run_primitives(self, primitives, *, should_stop: Callable[[], Optional[str]] = lambda: None) -> None:
        """stair_align primitives on level ground with this controller's own
        drive: TurnInPlace by odometry yaw, Straight (forward, or back) along
        the heading held at its start; never a crab. Relative, so any frame's
        plan runs. Inside a walk a stop pending raises there (a level stop);
        outside (the hybrid's line-up) `should_stop()` saying why raises
        AlignmentStopped. Raises RuntimeError on a timeout or lost odometry;
        the drive is stopped standing either way."""
        try:
            for p in primitives:
                delta = getattr(p, "delta_rad", None)
                if delta is not None:
                    await self._turn_rel(float(delta), should_stop)
                else:
                    await self._straight_rel(float(p.distance_m), should_stop)
        finally:
            try:
                if self._estop_active():
                    # Latched (the sender cuts on level ground): end the
                    # stream, never a fresh walk sequence under the E-Stop.
                    await self._driver.stop()
                else:
                    await self._driver.set_velocity(STOPPED, self._drive_gait)
            except Exception:  # noqa: BLE001
                logger.exception("stairs: stopping after a line-up move failed")

    def _primitive_check(self, should_stop) -> Odometry:
        if self._engaged:
            self._check_level_request()
        else:
            why = should_stop()
            if why:
                raise AlignmentStopped(why)
        odom = self._fresh_odometry()
        if odom is None:
            raise RuntimeError("lost odometry/attitude while lining up")
        if self._posture() == "fallen":
            raise RuntimeError("the robot reads fallen while lining up")
        return odom

    async def _turn_rel(self, delta: float, should_stop) -> None:
        odom = self._primitive_check(should_stop)
        target = _wrap(odom.yaw + delta)
        deadline = self._clock() + TURN_TIMEOUT_S
        best, best_at = math.inf, self._clock()
        started = False
        least, side = MIN_TURN_RATE, math.copysign(1.0, delta)   # A WEAK LAST TURN
        while True:
            odom = self._primitive_check(should_stop)
            err = _wrap(target - odom.yaw)
            if abs(math.degrees(err)) <= ALIGN_TURN_DONE_DEG:
                await self._driver.set_velocity(STOPPED, self._drive_gait)
                return
            now = self._clock()
            if best == math.inf:
                best, best_at = abs(err), now
            # A SLOW LAST TURN: the progress asked for is relative to what is left.
            need_deg = turn_progress_needed_deg(math.degrees(best))
            if abs(err) <= best - math.radians(need_deg):
                best, best_at = abs(err), now
            elif now - best_at > ALIGN_NO_PROGRESS_S:
                await self._driver.set_velocity(STOPPED, self._drive_gait)
                raise LineUpBlocked(f"lining up: blocked -- the turn made under {need_deg:.1f} deg in "
                                    f"{ALIGN_NO_PROGRESS_S:g} s, {math.degrees(err):+.1f} deg still to go", "turn",
                                    math.copysign(1.0, err))
            if now > deadline:
                await self._driver.set_velocity(STOPPED, self._drive_gait)
                raise LineUpMoveFailed("lining up: the turn did not finish in time")
            if err * side < 0:      # passed it: back gently
                least, side = MIN_TURN_RATE, -side
                best, best_at = abs(err), now
            push = (now - best_at - ALIGN_TURN_PUSH_AFTER_S) / ALIGN_TURN_PUSH_OVER_S
            if started and push > 0:
                least = max(least, MIN_TURN_RATE + (TURN_RATE - MIN_TURN_RATE) * min(1.0, push))
            rate = max(least, min(TURN_RATE, abs(err) * K_YAW))
            sent_at = self._clock()
            await self._drive(0.0, math.copysign(rate, err) / K_YAW, TURN_RATE, turning=True)
            if not started:
                # THE FIRST DRIVE may switch the gait (into RL) before the
                # robot moves: that time is not the turn's to make progress
                # in (2026-12-14, three look poses "blocked" before moving).
                started = True
                held = self._clock() - sent_at
                best_at += held
                deadline += held
            await self._tick()

    async def _straight_rel(self, distance: float, should_stop) -> None:
        odom = self._primitive_check(should_stop)
        x0, y0, yaw0 = odom.x, odom.y, odom.yaw
        speed = max(self.config.climb_speed_mps * ALIGN_SPEED_FACTOR, 0.05)
        deadline = self._clock() + abs(distance) / speed * DEADLINE_FACTOR + DEADLINE_MARGIN_S
        sign = 1.0 if distance >= 0 else -1.0
        best, best_at = 0.0, self._clock()
        started = False
        while True:
            odom = self._primitive_check(should_stop)
            done = (odom.x - x0) * math.cos(yaw0) + (odom.y - y0) * math.sin(yaw0)
            remaining = distance - done
            if abs(remaining) <= ALIGN_STRAIGHT_DONE_M or remaining * sign < 0:
                await self._driver.set_velocity(STOPPED, self._drive_gait)
                return
            now = self._clock()
            # Progress the way it is walking (BLOCKED): along the heading held
            # at the start, so sliding along a wall is no progress either.
            if done * sign > best + ALIGN_NO_PROGRESS_M:
                best, best_at = done * sign, now
            elif now - best_at > ALIGN_NO_PROGRESS_S:
                await self._driver.set_velocity(STOPPED, self._drive_gait)
                raise LineUpBlocked(f"lining up: blocked -- under {ALIGN_NO_PROGRESS_M * 100:.0f} cm in "
                                    f"{ALIGN_NO_PROGRESS_S:g} s walking {'forward' if sign > 0 else 'back'}, "
                                    f"{abs(done):.2f} of {abs(distance):.2f} m walked",
                                    "forward" if sign > 0 else "back")
            if now > deadline:
                await self._driver.set_velocity(STOPPED, self._drive_gait)
                raise LineUpMoveFailed("lining up: the straight walk did not finish in time")
            sent_at = self._clock()
            await self._drive(sign * self.config.vx * ALIGN_SPEED_FACTOR, _wrap(yaw0 - odom.yaw), MAX_YAW_RATE)
            if not started:
                started = True          # THE FIRST DRIVE (_turn_rel)
                held = self._clock() - sent_at
                best_at += held
                deadline += held
            await self._tick()


    # --- the safety API -----------------------------------------------------------

    @property
    def voice(self):
        """This controller's own VoiceLines (the run's clips are prefetched into it)."""
        return self._voice

    @property
    def engaged(self) -> bool:
        """Walking a staircase, finishing one, or holding on one."""
        return self._engaged

    @property
    def on_flight(self) -> bool:
        """On a flight past ENTRY_LEVEL_M -- moving, finishing, waiting for an
        obstacle or safe-stopped there. An E-Stop is deferred exactly then."""
        return self._engaged and self._on_flight

    @property
    def left_on_flight(self) -> bool:
        """A safe-stop hold was released with the robot still on a flight,
        and it has not been seen level since (an unknown reading counts as
        not level). Nothing automatic may lie it down or cut it there."""
        if not self._left_on_flight_carry or self._engaged:
            return False
        odom = self._fresh_odometry()
        now = self._clock()
        if odom is None or not self._is_level(odom):
            self._left_level_since = None
            return True
        # Level, and held level for the hold having moved off where it
        # was held (balance_stand can level the body on a slope in place).
        if self._left_level_since is None:
            self._left_level_since = now
        moved = (self._left_at is None
                 or math.hypot(odom.x - self._left_at[0], odom.y - self._left_at[1]) >= LEFT_MOVED_M)
        if moved and now - self._left_level_since >= self.config.level_hold_s:
            self._left_on_flight_carry = False
            return False
        return True

    @property
    def estop_deferred(self) -> bool:
        """An E-Stop is latched on a flight and its motor cut waits for level
        ground: a SECOND E-Stop now stops the walk and holds the robot standing
        there (`hold_now`). Read it BEFORE a new E-Stop sets the latch: a first
        E-Stop released meanwhile leaves nothing deferred."""
        return (self._engaged and self._on_flight and self._deferred_estop and not self._sent_estop
                and not self._held_by_estop and bool(self._estop_active()))

    @property
    def held_on_flight(self) -> bool:
        """A second E-Stop stopped the walk on the flight: holding standing."""
        return self._engaged and self._held_by_estop

    async def hold_now(self) -> None:
        """The second E-Stop while one is deferred (spec 2026-12-12 section 1,
        replacing the 2026-12-10 motor cut): stop the walking HERE, on the
        flight, and hold standing -- motors ON, never `emergency`, `ready` or a
        sit. The latch stays set. The traversal then calls for help until
        someone takes control or the run is stopped. Raises when the walk could
        not be stopped, so the ESTOP fails loudly."""
        if not self._engaged:
            raise RuntimeError("not on a staircase")
        logger.error("STAIRS: a second E-Stop on the flight -- stopping and holding standing there, motors on")
        self._held_by_estop = True
        self._held_standing = True
        self._deferred_estop = False
        self._finishing_reason = HELD_REASON
        self._wake.set()
        try:
            await self._driver.stop()
            try:
                await self._send_own_state(HOLD_STATE)
            except Exception:  # noqa: BLE001 -- the walk is stopped; it stands in its gait
                logger.exception("stairs: `%s` for the hold on the flight failed", HOLD_STATE)
        finally:
            self._changed()

    async def cut_motors_now(self) -> None:
        """The old name of `hold_now` (it no longer cuts the motors)."""
        await self.hold_now()

    def publish_state(self) -> None:
        """Publish StairsState now (an E-Stop released elsewhere changes
        `estop_deferred`)."""
        if self._engaged:
            self._changed()

    def state_refusal(self, target: str) -> Optional[str]:
        """dobot_adapter's state guard: why `target` must not be sent now."""
        if self._own_target is not None and target == self._own_target:
            return None
        if (self.on_flight or self.left_on_flight) and target not in STATES_ALLOWED_ON_FLIGHT:
            return (f"REJECTED_ON_STAIRS: the robot is on a flight of stairs; `{target}` is not sent "
                    "until it is on level ground (a gait is never switched on the stairs: drive in rl)")
        return None

    def request_stop(self, trigger: str) -> StopDecision:
        """Synchronous, idempotent; the strictest trigger wins and a deadline
        is never restarted. Deferred: the robot is on a flight and will stop
        on level ground (or is holding there). Not deferred: the stop is the
        caller's, now (and `cut()` cuts this controller's stream)."""
        if trigger not in TRIGGER_RANK:
            trigger = "fault"
        if not self._engaged:
            if trigger == "estop" and self.left_on_flight:
                # Released from a hold but still standing on the flight: the
                # latch stands, the motors are not cut there (the remote's
                # E-Stop still does).
                return StopDecision(True, None, holding=True)
            return StopDecision(False)
        if trigger == "estop" and self._held_by_estop:
            # Held standing on the flight by a second E-Stop: a third sends
            # nothing either (the remote's E-Stop still cuts).
            return StopDecision(True, None, holding=True)
        newly_deferred = trigger == "estop" and not self._deferred_estop
        if trigger in RELEASES_HOLD and self._release_pending is None:
            self._release_pending = trigger
        if self._request is None or TRIGGER_RANK[trigger] < TRIGGER_RANK[self._request]:
            self._request = trigger
        if self._phase == "safe_stopped":
            if not self._on_flight:
                # A safe stop on level ground (a failed floor switch, a landing
                # timeout): an E-Stop cuts at once, and like a take-over or a
                # stop it ends the hold.
                if (trigger == "estop" or trigger in RELEASES_HOLD) and self._released is None:
                    self._released = trigger
                    self._wake.set()
                return StopDecision(False)
            if trigger in RELEASES_HOLD and self._released is None:
                self._released = trigger
                self._wake.set()
                return StopDecision(False)
            if self._released is None:
                if trigger == "estop":
                    self._deferred_estop = True
                    if newly_deferred:
                        self._changed()   # estop_deferred: the console offers the second press
                return StopDecision(True, None, holding=True)
            return StopDecision(False)
        if self._on_flight:
            if trigger == "estop":
                self._deferred_estop = True
            if self._deadline is None:
                self._start_finishing(trigger)
            elif newly_deferred and trigger == "estop":
                self._changed()
            self._wake.set()
            return StopDecision(True, max(0.0, self._deadline - self._clock()) if self._deadline else None)
        self._wake.set()
        return StopDecision(False)

    async def cut(self) -> None:
        """Cut this controller's stream now -- unless it is finishing or holding
        on a flight, when the stop is deferred (request_stop)."""
        if self._engaged and not self._on_flight:
            await self._driver.stop()

    async def stop_and_settle(self, trigger: str, timeout_s: Optional[float] = None) -> bool:
        """request_stop(trigger), then wait until the robot is on level ground
        and this controller has let go (True), or is holding on a flight (False).
        A wait that is cancelled (a command's timeout) never cancels the finish."""
        if not self._engaged:
            return True
        decision = self.request_stop(trigger)
        if not decision.deferred:
            await self.cut()
            # Level ground: the traversal unwinds within a tick. Bounded, so an
            # E-Stop's `emergency` never waits on a traversal stuck in a call.
            timeout_s = LEVEL_SETTLE_S if timeout_s is None else min(timeout_s, LEVEL_SETTLE_S)
        if self._phase == "safe_stopped" and self._released is None:
            return not self._on_flight
        settled, holding = self._settled, self._hold_started

        async def either() -> None:
            waits = [asyncio.ensure_future(settled.wait()), asyncio.ensure_future(holding.wait())]
            try:
                await asyncio.wait(waits, return_when=asyncio.FIRST_COMPLETED)
            finally:
                for w in waits:
                    w.cancel()

        try:
            if timeout_s is None:
                await either()
            else:
                await asyncio.wait_for(either(), timeout_s)
        except asyncio.TimeoutError:
            return not self._on_flight
        if not settled.is_set():
            # A safe stop began: the robot holds on the flight (False), or on
            # level ground (True). The caller sends a held robot nothing.
            return not self._on_flight
        return not self._holding_on_flight_after

    def budget_s(self) -> float:
        """How long a command waiting on a finish may take (TAKE_CONTROL,
        STOP_MISSION budgets): the remaining deadline, or a full flight's."""
        if not self._engaged:
            return 0.0
        if self._deadline is not None:
            return max(0.0, self._deadline - self._clock()) + 2.0
        longest = max((s.run_m for s in self._segs if s.kind == "flight"), default=0.0)
        longest += max(0.0, self.config.clear_top_m)
        return longest / self._flight_speed_mps() * DEADLINE_FACTOR + DEADLINE_MARGIN_S + 2.0

    def state_dict(self) -> Optional[dict]:
        """StairsState (schema 0.0.45) as a dict, or None when not on stairs."""
        if not self._engaged or self._plan is None:
            return None
        seg = self._segs[self._index] if self._segs else None
        count = max(1, len(self._segs))
        # StairsState.segment_index indexes Staircase.path, bottom -> top
        # whichever way the robot goes: a descent counts down.
        index = self._index if self._plan.direction == "up" else count - 1 - self._index
        return {
            "staircase_id": self._plan.staircase_id or self._plan.zone_id,
            "direction": self._plan.direction,
            "segment_index": max(0, min(count - 1, index)),
            "segment_count": count,
            "segment_kind": seg.kind if seg is not None else "flight",
            "phase": self._phase,
            "finishing_reason": self._finishing_reason,
            "deadline_s": (None if self._deadline is None or self._held_by_estop
                           else round(max(0.0, self._deadline - self._clock()), 1)),
            "estop_deferred": self.estop_deferred,
            # 2026-12-12 (additive): standing or lying in a stop; this walker.
            "held_standing": self._held_standing if self._phase == "safe_stopped" or self._held_by_estop else None,
            "walker": "controller",
            "fallbacks": [],
            "alignment": self.alignment_note,
        }

    # --- restart ----------------------------------------------------------------

    def recover_after_restart(self, saved: dict, link_up: Callable[[], bool] = lambda: True) -> None:
        """The previous bridge stopped on a staircase (persisted state found at
        start): do not resume. Stop where it is and call for help until someone
        takes control (request_stop("take_control") releases it): on a flight
        -- or saved anywhere it cannot tell -- it holds standing (never
        `ready`), on level ground it safe-stops (`ready`)."""
        self._reset()
        self._engaged = True
        # On a flight unless it was saved level (a landing, or the entry).
        self._on_flight = (str(saved.get("segment_kind") or "flight") == "flight"
                           and saved.get("phase") not in ("entering", "landing", "exiting"))
        self._phase = "safe_stopped"
        self._finishing_reason = "bridge_restarted"
        count = int(saved.get("segment_count") or (int(saved.get("segment_index") or 0) + 1))
        # Persisted as published (bottom -> top); held in travel order.
        index = int(saved.get("segment_index") or 0)
        self._index = index if saved.get("direction") != "down" else max(0, count - 1 - index)
        self._segs = [_Seg(str(saved.get("segment_kind") or "flight"), (0.0, 0.0), (0.0, 0.0))] * max(1, count)
        self._plan = StairsPlan(
            zone_id=str(saved.get("staircase_id") or "?"), zone_name=str(saved.get("staircase_id") or "?"),
            direction=str(saved.get("direction") or "up"), entry_xy=(0.0, 0.0), heading_rad=0.0,
            length_m=0.0, speed_ratio=10, lower_floor=None, upper_floor=None,
            staircase_id=saved.get("staircase_id"))
        logger.error("STAIRS: the bridge restarted with the robot on staircase %s (segment %s, %s) -- "
                     "not resuming; stopping where it is and calling for help until someone takes control",
                     saved.get("staircase_id"), saved.get("segment_index"), saved.get("phase"))
        self._changed()
        self._recovery = asyncio.ensure_future(self._recover(link_up))

    async def _recover(self, link_up: Callable[[], bool]) -> None:
        cancelled = False
        try:
            while not link_up() and self._released is None:
                await self._sleep(1.0)
            if self._released is None:
                sdk_state = None
                try:
                    sdk_state = await self._adapter.get_sdk_state()
                except Exception:  # noqa: BLE001 -- unknown: still hold
                    sdk_state = None
                if self._estop_active() or sdk_state in ("passive", "emergency"):
                    # Under the latch, or already de-energised: send nothing.
                    logger.error("stairs: restarted under E-Stop (robot %s) -- not commanding a safe stop", sdk_state)
                    self._held_standing = None if sdk_state not in ("passive", "emergency") else False
                    self._changed()
                else:
                    await self._safe_stop_here()
                    self._changed()
            await self._call_until_released()
        except asyncio.CancelledError:
            cancelled = True
            raise
        finally:
            self._finish(keep_persisted=cancelled)

    # --- internals: frames and readings -------------------------------------------

    def _rel_pitch_deg(self, odom: Odometry) -> float:
        """Pitch relative to the level baseline, in degrees."""
        return stairs_level.rel_pitch_deg(odom, self._baseline_deg)

    def _is_level(self, odom: Odometry) -> bool:
        return stairs_level.is_level(odom, self._baseline_deg, self.config.level_pitch_deg)

    async def _capture_baseline(self) -> float:
        """The median pitch (deg) over BASELINE_S, standing at the entry.
        A stop meanwhile is a stop at the entry; no baseline is a refusal."""
        samples: List[float] = []
        end = self._clock() + BASELINE_S
        while True:
            if self._request is not None:
                await self._stop_on_level()
            odom = self._fresh_odometry()
            if odom is not None:
                samples.append(math.degrees(odom.pitch))
            if self._clock() >= end - 1e-9:
                break
            await self._tick()
        # Raises stairs_level.NoLevelBaseline (a RuntimeError) with the reason.
        try:
            baseline, spread = level_baseline(samples, self.config.level_pitch_deg)
        except NoLevelBaseline as exc:
            if self._can_fall_back():
                raise CannotStartFlight(str(exc)) from exc
            raise
        logger.info("stairs: level baseline %.2f deg (%d readings, spread %.2f)", baseline, len(samples), spread)
        return baseline

    def _fresh_odometry(self) -> Optional[Odometry]:
        odom = fresh_odometry(self._odometry, ODOM_STALE_S)
        if odom is not None:
            # The odometry walked since the last anchor (_set_transform), for
            # the fix limit (FIX_JUMP_PER_M).
            last = getattr(self, "_walked_from", None)
            step = math.hypot(odom.x - last[0], odom.y - last[1]) if last is not None else None
            if step is None or step >= FIX_WALK_STEP_M:
                if step is not None:
                    self._walked_m = getattr(self, "_walked_m", 0.0) + step
                self._walked_from = (odom.x, odom.y)
        return odom

    def _anchor(self, plan: StairsPlan, odom: Odometry) -> None:
        """The odom -> geometry transform, from where the robot stands now."""
        pose = self._map_pose()
        if pose is None:
            # The step checked a live fix a moment ago; without one now, the
            # entry pose itself is the best there is.
            pose = (plan.entry_xy[0], plan.entry_xy[1], plan.heading_rad)
        # odom -> the START floor's frame, from that fix: dead reckoning in the
        # frame the robot leaves, which the floor switch carries through the
        # placements (_source_pose).
        self._t_start = self._transform(pose, odom)
        if plan.entry_in_geometry is not None:
            # Localised in another frame (descent from the upper floor): carry
            # the robot's offset from the entry pose over to the geometry entry.
            ex, ey, eyaw = plan.entry_xy[0], plan.entry_xy[1], plan.heading_rad
            dx, dy = pose[0] - ex, pose[1] - ey
            c, s = math.cos(-eyaw), math.sin(-eyaw)
            fx, fy, dyaw = c * dx - s * dy, s * dx + c * dy, _wrap(pose[2] - eyaw)
            gx, gy, gyaw = plan.entry_in_geometry
            c, s = math.cos(gyaw), math.sin(gyaw)
            pose = (gx + c * fx - s * fy, gy + s * fx + c * fy, _wrap(gyaw + dyaw))
        self._set_transform(pose, odom)

    @staticmethod
    def _transform(pose: Tuple[float, float, float], odom: Odometry) -> Tuple[float, float, float]:
        dyaw = _wrap(pose[2] - odom.yaw)
        c, s = math.cos(dyaw), math.sin(dyaw)
        return (pose[0] - (c * odom.x - s * odom.y), pose[1] - (s * odom.x + c * odom.y), dyaw)

    def _set_transform(self, pose: Tuple[float, float, float], odom: Odometry) -> None:
        self._t_odom = self._transform(pose, odom)
        self._walked_m = 0.0          # the fix limit counts the walk from here

    def _geometry_pose(self, odom: Odometry, transform=None) -> Tuple[float, float, float]:
        tx, ty, dyaw = transform or self._t_odom or (0.0, 0.0, 0.0)
        c, s = math.cos(dyaw), math.sin(dyaw)
        return (tx + c * odom.x - s * odom.y, ty + s * odom.x + c * odom.y, _wrap(odom.yaw + dyaw))

    def _map_pose(self) -> Optional[Tuple[float, float, float]]:
        try:
            p = self._position()
        except Exception:  # noqa: BLE001
            return None
        if p is None or getattr(p, "quality", None) != "localized" or getattr(p, "freshness", None) != "live":
            return None
        try:
            return (float(p.x_m), float(p.y_m), math.radians(float(p.heading_deg)))
        except (TypeError, ValueError):
            return None

    def _fix_in_geometry(self) -> Optional[Tuple[float, float, float]]:
        """A live, localised fix carried into the geometry frame, or None.
        The localiser answers in the START floor's frame until the switch at
        the end. Up, that IS the geometry frame. Down it is the upper floor's
        (2026-12-14: this was why a descent never re-anchored), carried
        through the descent's anchor -- only one the floors' placements or
        the detector gave, never an ASSUMED top riser (a guess carried is a
        guess). A floor that is not the start floor any more: None."""
        plan = self._plan
        if plan is None:
            return None
        floor = self._floor_now()
        if floor is not None and plan.start_floor is not None and floor != plan.start_floor:
            return None
        fix = self._map_pose()
        if fix is None or plan.entry_in_geometry is None:
            return fix
        anchor = descent_anchor(plan)
        if anchor is None or getattr(plan, "anchor_source", "") == "assumed":
            return None
        return carry(fix, anchor[1], anchor[0])

    def fix_limit_m(self) -> float:
        """How far a fix may sit from dead reckoning: FIX_JUMP_LIMIT_M, or
        FIX_JUMP_PER_M of the odometry walked since the last anchor if that is
        more, at most FIX_JUMP_MAX_M."""
        walked = max(0.0, getattr(self, "_walked_m", 0.0))
        return min(FIX_JUMP_MAX_M, max(FIX_JUMP_LIMIT_M, FIX_JUMP_PER_M * walked))

    def _apply_fix(self, odom: Odometry) -> bool:
        """Correction on level ground (a landing, never a flight): a live,
        localised fix in the geometry frame (_fix_in_geometry: up, or down
        through a sound anchor) re-anchors odometry, unless it disagrees with
        dead reckoning by more than fix_limit_m() or FIX_HEADING_LIMIT_DEG.
        True when it re-anchored. Going down, the upper floor's map is
        trusted a floor below it only within those limits; the landing's
        detection of the next flight is the correction that counts
        (_align_landing)."""
        fix = self._fix_in_geometry()
        if fix is None:
            return False
        here = self._geometry_pose(odom)
        jump = math.hypot(fix[0] - here[0], fix[1] - here[1])
        turn = abs(math.degrees(_wrap(fix[2] - here[2])))
        limit = self.fix_limit_m()
        if jump > limit or turn > FIX_HEADING_LIMIT_DEG:
            logger.warning("stairs: localiser fix ignored -- %.2f m and %.1f deg from dead reckoning (limits %.2f m, "
                           "%g deg)", jump, turn, limit, FIX_HEADING_LIMIT_DEG)
            return False
        if jump > 0.05:
            logger.info("stairs: re-anchored on the localiser, %.2f m and %.1f deg from dead reckoning", jump, turn)
        self._set_transform(fix, odom)
        return True

    async def _speed_ratio_now(self) -> Optional[int]:
        try:
            snap = await self._adapter.get_telemetry_snapshot()
            return int(snap.current_speed_ratio)
        except Exception:  # noqa: BLE001 -- unknown: leave it at the climb's after
            return None

    # --- internals: phases --------------------------------------------------------

    def _set_phase(self, phase: str, index: int) -> None:
        if phase == self._phase and index == self._index:
            return
        self._phase = phase
        self._index = index
        self._changed()

    def _changed(self) -> None:
        state = self.state_dict()
        try:
            self._persist(state)
        except Exception:  # noqa: BLE001
            logger.exception("stairs: persisting the stairs state failed")
        try:
            self._publish()
        except Exception:  # noqa: BLE001
            logger.exception("stairs: publishing the stairs state failed")

    def _start_finishing(self, trigger: str) -> None:
        odom = self._fresh_odometry()
        seg = self._segs[self._index]
        remaining = seg.run_m
        if odom is not None and seg.kind == "flight":
            x, y, _ = self._geometry_pose(odom)
            along = (x - seg.start[0]) * math.cos(seg.heading) + (y - seg.start[1]) * math.sin(seg.heading)
            remaining = max(0.0, seg.run_m - along)
        if seg.kind == "flight":
            remaining += max(0.0, self.config.clear_top_m)   # the walk-on is part of the flight
        speed = self._flight_speed_mps()
        self._deadline = self._clock() + remaining / speed * DEADLINE_FACTOR + DEADLINE_MARGIN_S
        self._finishing_reason = trigger
        logger.warning("stairs: %s on a flight -- finishing to level ground (%.1f m, deadline %.0f s)",
                       trigger, remaining, self._deadline - self._clock())
        self._phase = "finishing"
        self._changed()

    def _where_level(self) -> str:
        """Where a stop on level ground leaves the robot: "entry" before or
        within ENTRY_LEVEL_M of the first flight, else "landing"."""
        first_flight = next((i for i, s in enumerate(self._segs) if s.kind == "flight"), 0)
        if self._index <= first_flight and (self._phase == "entering" or self._segs[self._index].kind == "flight"):
            return "entry"
        return "landing"

    async def _level_stop_actions(self) -> None:
        await self._driver.stop()
        self._on_flight = False
        if self._request == "estop" and self._deferred_estop:
            await self._deferred_passive()

    async def _stop_on_level(self, where: Optional[str] = None) -> None:
        """A stop request on level ground: cut, apply what this controller owes
        (a deferred E-Stop's passive), unwind."""
        self._stop_where = where or self._where_level()
        await self._level_stop_actions()
        raise _LevelStop()

    async def _deferred_passive(self) -> None:
        self._on_flight = False
        if not self._estop_active():
            logger.warning("stairs: E-Stop was released while finishing; not sending passive")
            return
        logger.warning("stairs: on level ground -- the deferred E-Stop now cuts the motors")
        self._sent_estop = True
        try:
            await self._adapter.set_state(ESTOP_STATE)
        except Exception:  # noqa: BLE001 -- the latch stands; say so loudly
            logger.exception("stairs: the deferred E-Stop's `emergency` failed")

    def _end_pose(self) -> Optional[Tuple[float, float, float]]:
        """Where the robot stands, in the END floor's frame, from odometry --
        so the switch need not localise from scratch (floor_switch refuses
        pose=None unless the robot is localised and both placements are
        confirmed). Down: the geometry frame is the lower floor's. Up: the
        offset from the last flight's top, carried onto exit_pose (assumed to
        stand at that top, facing along the flight). None: no reading."""
        odom = self._fresh_odometry()
        plan = self._plan
        if odom is None or plan is None or not plan.path:
            return None
        x, y, yaw = self._geometry_pose(odom)
        if plan.direction == "down":
            return (x, y, yaw)
        if getattr(plan, "upper_from_lower", None) is not None:
            # Through the building's placements: exact.
            return plan.lower_to_upper((x, y, yaw))
        if plan.exit_pose is None:
            return None
        logger.warning("stairs: no usable placement -- the switch's pose on floor %s assumes exit_pose stands at the "
                       "top riser", plan.end_floor)
        last = next((s for s in reversed(self._segs) if s.kind == "flight"), None)
        if last is None:
            return None
        h = last.heading
        dx, dy = x - last.end[0], y - last.end[1]
        fx = math.cos(-h) * dx - math.sin(-h) * dy
        fy = math.sin(-h) * dx + math.cos(-h) * dy
        ex, ey, eyaw = plan.exit_pose
        return (ex + math.cos(eyaw) * fx - math.sin(eyaw) * fy,
                ey + math.sin(eyaw) * fx + math.cos(eyaw) * fy,
                _wrap(eyaw + _wrap(yaw - h)))

    def _source_pose(self) -> Optional[Tuple[float, float, float]]:
        """Where the robot stands in the frame of the floor it is LEAVING, from
        odometry, or None. The floor switcher carries it through both
        placements when it can, which is exact where `_end_pose` is not: that
        assumes exit_pose stands exactly at the top of the last flight, and the
        map lets it stand up to 1.5 m away (both ways: going up it places the
        robot on exit_pose, going down it anchors the descent there). Up: the
        geometry (lower) frame. Down: the upper frame, dead-reckoned from the
        fix at the start of the descent."""
        plan = self._plan
        if plan is None or not plan.path:
            return None
        odom = self._fresh_odometry()
        if odom is None:
            return None
        if plan.entry_in_geometry is None:
            # Up: the geometry frame IS the start floor's (re-anchored on the way).
            return self._geometry_pose(odom)
        return self._geometry_pose(odom, self._t_start) if self._t_start is not None else None

    def _floor_now(self) -> Optional[int]:
        if self._active_floor is None:
            return None
        try:
            floor = self._active_floor()
        except Exception:  # noqa: BLE001 -- unknown
            return None
        return floor if isinstance(floor, int) else None

    async def _switch_to(self, floor: Optional[int]) -> None:
        if self._switch_floor is None or floor is None:
            return
        kwargs = {"internal": True}
        source = self._source_pose()
        if source is not None and _takes(self._switch_floor, "source_pose"):
            kwargs["source_pose"] = source
        try:
            ok = self._switch_floor(floor, self._end_pose(), **kwargs)
            if inspect.isawaitable(ok):
                ok = await ok
        except Exception as exc:  # noqa: BLE001
            logger.exception("stairs: switching to floor %s failed", floor)
            ok = exc
        if ok is False or isinstance(ok, Exception):
            # Section 8.2: no confirmation -> the step fails standing on level
            # ground, and calls for help.
            raise _SafeStop(f"floor_switch_failed: {ok}")

    async def _switch_after_estop(self, floor: Optional[int]) -> Optional[str]:
        """The floor swap after a deferred E-Stop has cut the motors at the
        top (or bottom): never a safe stop or a help call -- the robot is
        already de-energised on level ground. Returns why it failed, or None."""
        if self._switch_floor is None or floor is None:
            return "this bridge cannot switch floor"
        kwargs = {"internal": True}
        source = self._source_pose()
        if source is not None and _takes(self._switch_floor, "source_pose"):
            kwargs["source_pose"] = source
        try:
            ok = self._switch_floor(floor, self._end_pose(), **kwargs)
            if inspect.isawaitable(ok):
                ok = await ok
        except Exception as exc:  # noqa: BLE001
            logger.error("stairs: under E-Stop at the end of the staircase, switching to floor %s failed: %s",
                         floor, exc)
            return str(exc) or type(exc).__name__
        if ok is False:
            return "the floor switch said no"
        logger.warning("stairs: E-Stop at the end of the staircase; the motors are cut and the device is on "
                       "floor %s with the robot", floor)
        return None

    # --- internals: walking -------------------------------------------------------

    async def _walk_flight(self, i: int, seg: _Seg) -> None:
        self._set_phase("flight" if self._deadline is None else "finishing", i)
        start_odom = self._fresh_odometry()
        if start_odom is None:
            await self._stop_lost(start_odom)
        start_xy = self._geometry_pose(start_odom)[:2]  # type: ignore[arg-type]
        self._burst = 0.0
        self._lateral_bend = 0.0
        self._err_filtered: Optional[float] = None
        self._err_at: Optional[float] = None
        # Level for level_hold_s, continuously, while moving (stairs_level).
        # Two-sided (2026-12-12): level counts only after FLIGHT_MIN_S on the
        # flight and a deep pitch excursion (CLIMB_PITCH_DEG) seen.
        watch = LevelWatch(self._baseline_deg, level_pitch_deg=self.config.level_pitch_deg,
                           hold_s=self.config.level_hold_s, min_flight_s=stairs_level.FLIGHT_MIN_S,
                           excursion_deg=CLIMB_PITCH_DEG)
        # Level floor between the line-up's standoff and the riser, beyond
        # LINE_UP_STANDOFF_M: the entry and climb checks start that much later.
        lead = self._lead_m.get(i, 0.0)
        watchdog_at = (self._clock() + (seg.run_m + lead) / self._flight_speed_mps()
                       * DEADLINE_FACTOR + DEADLINE_MARGIN_S)
        # STUCK on the stairs proper: the height (odometry z) unchanged.
        stall_z: Optional[float] = None
        stall_at = self._clock()
        clear_from: Optional[Tuple[float, float]] = None   # where the walk-on began
        clear_m = max(0.0, self.config.clear_top_m)
        # Onto a turning landing (WALK-ON): the walk-on measured from the
        # level event, cut so the body stops inside the window; done only
        # with the centre window.min_m past the edge too; past window.max_m
        # and not done: hold standing there.
        window = self._walk_on.get(i)
        min_along = far_along = None
        if window is not None:
            # Stop early in the window, not at its far end: the walk is on
            # odometry alone there (3 % over a flight is ~0.1 m), and every
            # centimetre short of the far side is margin for the turn the
            # line-up planned from the believed pose. Cut so that, with level
            # where STAIRS_LEVEL_AT_M says, the walk-on ends at the window's
            # far end; a later level event still stops at it (below).
            at = max(window.min_m, self.config.level_at_m)
            clear_m = max(0.0, min(clear_m, window.max_m - at - WALK_ON_MARGIN_M))
            min_along = seg.run_m + window.min_m
            far_along = seg.run_m + window.max_m
        climbed = False
        off_top = False                 # OFF THE TOP: past the end, the deep pitch gone
        top_out = TopOutWatch()         # TOP-OUT SETTLED: seen level walking off the end
        settled_at: Optional[float] = None
        settled_xy: Tuple[float, float] = (0.0, 0.0)
        land_best, land_at = -math.inf, self._clock()
        climb_check_m = min(CLIMB_CHECK_M, CLIMB_CHECK_FRACTION * seg.run_m) + lead
        best_along = -math.inf
        best_at = self._clock()
        ux, uy = math.cos(seg.heading), math.sin(seg.heading)
        centring = self._flight_centring(i)
        # DOWN AT THE BOTTOM: how far the height must fall (None: not a descent
        # with a known drop), from the height standing at the top; where the
        # centre is at the latest once it has.
        low_at = descent_low(self._plan, i)
        start_z = getattr(start_odom, "z", None)
        if start_z is None or not math.isfinite(start_z):
            low_at = None
        bottom_from = seg.run_m - ((low_at[1] - low_at[0]) * seg.run_m / low_at[1] if low_at else 0.0)
        low_since: Optional[Tuple[float, float, float, float]] = None   # (t, along, x, y) first read low
        bottom_seen = False
        while True:
            self._check_cut()
            odom = self._fresh_odometry()
            if odom is None:
                await self._stop_lost(None)
            if self._posture() == "fallen":
                # Logged only: no motor cut on a fall (operator's decision
                # pending, 2026-12-12); the walk stops and holds.
                logger.error("STAIRS: the robot reads FALLEN on the flight -- stopping; no motor cut")
                raise _SafeStop("fallen")
            x, y, yaw = self._geometry_pose(odom)  # type: ignore[arg-type]
            travelled = math.hypot(x - start_xy[0], y - start_xy[1])
            if travelled >= ENTRY_LEVEL_M + lead and not self._on_flight and self._request is None:
                # Promoted only with no stop pending: one that came within
                # 0.3 m of the start is a stop on level ground.
                self._on_flight = True
            if self._request is not None and not self._on_flight:
                await self._stop_on_level()
            if self._request is not None and self._deadline is None:
                self._start_finishing(self._request)
            now = self._clock()
            if self._deadline is not None and now > self._deadline:
                raise _SafeStop(f"deadline: {self._request} did not reach level ground in time")
            along = (x - seg.start[0]) * ux + (y - seg.start[1]) * uy
            lateral = -(x - seg.start[0]) * uy + (y - seg.start[1]) * ux
            pitch_deg = abs(self._rel_pitch_deg(odom))  # type: ignore[arg-type]
            if pitch_deg >= CLIMB_PITCH_DEG:
                climbed = True
            elif not climbed and _height_moved(start_odom, odom, CLIMB_DZ_M):
                # SHORT FLIGHTS: risen or fallen half a riser with the body flat.
                climbed = True
                watch.deep_seen = True
                logger.warning("stairs flight %d: climbing by height (%.2f m) with the body at %.1f deg",
                               i + 1, odom.z - start_odom.z, pitch_deg)  # type: ignore[union-attr]
            elif not climbed and travelled >= climb_check_m:
                # Level all the way: these are not the stairs it was sent to.
                await self._driver.stop()
                self._on_flight = False
                raise RuntimeError(f"no climb: still level {travelled:.2f} m into the flight "
                                   "(wrong floor or a misplaced entry?)")
            held = watch.update(odom, now)
            if climbed and along >= seg.run_m:
                top_out.update(now, x, y, pitch_deg, odom.z)  # type: ignore[union-attr]
            else:
                top_out.reset()
            oz = getattr(odom, "z", None)
            if (low_at is not None and not bottom_seen and climbed and oz is not None and math.isfinite(oz)
                    and start_z - oz >= low_at[0] and along >= FLIGHT_DONE_FRACTION * seg.run_m
                    and pitch_deg < CLIMB_PITCH_DEG):
                if low_since is None:
                    low_since = (now, along, x, y)
                elif now - low_since[0] >= DESCENT_LOW_HOLD_S:
                    # DOWN AT THE BOTTOM: a whole flight lower -- the centre was
                    # at least at `bottom_from` when it first read so.
                    bottom_seen = True
                    shift = bottom_from - low_since[1]
                    if shift > 0.0:
                        x, y = x + shift * ux, y + shift * uy
                        self._set_transform((x, y, yaw), odom)  # type: ignore[arg-type]
                        logger.warning("stairs flight %d: down at the bottom -- %.2f m lower than at the top (the "
                                       "flight drops %.2f m) from along %.2f/%.2f m: odometry read short; the "
                                       "pose moved %.2f m on along the flight (pitch %.1f deg)", i + 1,
                                       start_z - oz, low_at[1], low_since[1], seg.run_m, shift, pitch_deg)
                        along += shift
                        # The jump is not walking: the settled watch starts over.
                        top_out.reset()
            else:
                low_since = None
            if climbed and not off_top and along >= seg.run_m and pitch_deg < CLIMB_PITCH_DEG:
                off_top = True
                land_best, land_at = along, self._clock()
                self._burst = 0.0
                self._lateral_bend = 0.0
                logger.warning("stairs flight %d: off the top (along %.2f/%.2f m, pitch %.1f deg) -- walking on at "
                               "the landing's speed", i + 1, along, seg.run_m, pitch_deg)
            # OFF THE TOP: there, under CLIMB_PITCH_DEG is level enough (the
            # body bobs past the 4 deg hold on a landing); a deep reading
            # again is the steps.
            loose = off_top and pitch_deg < CLIMB_PITCH_DEG
            if not watch.level and not loose:
                # Continuous only: a reading out of level restarts the hold
                # AND the walk-on (a flicker never counts).
                clear_from = None
                settled_at = None
            if (clear_from is None and climbed and held
                    and along >= FLIGHT_DONE_FRACTION * seg.run_m):
                # Level: now walk on, so the hind legs leave the last step.
                clear_from = (x, y)
            now = self._clock()
            if loose:
                if settled_at is None:
                    settled_at, settled_xy = now, (x, y)
                if clear_from is None and now - settled_at >= LEVEL_HOLD_S:
                    # Level enough off the top: the walk-on from where it settled.
                    clear_from = settled_xy
                    logger.warning("stairs flight %d: level enough off the top (pitch under %g deg for %g s, %.2f m "
                                   "past the end) -- walking on %.2f m", i + 1, CLIMB_PITCH_DEG, LEVEL_HOLD_S,
                                   along - seg.run_m, clear_m)
            else:
                settled_at = None
            tail_off = off_top and along >= seg.run_m + HIND_CLEAR_M
            blocked = False
            if off_top:
                if along > land_best + LANDING_NO_PROGRESS_M:
                    land_best, land_at = along, now
                elif now - land_at > LANDING_NO_PROGRESS_S:
                    if (not tail_off and top_out.settled
                            and along >= seg.run_m + BLOCKED_CLEAR_M):
                        logger.warning("stairs flight %d: blocked %.2f m past the end, short of %.2f m but seen "
                                       "level and settled (%s) -- the hind feet are off the step", i + 1,
                                       along - seg.run_m, HIND_CLEAR_M, top_out.why())
                        tail_off = True
                    if not tail_off:
                        raise _SafeStop(f"blocked coming off the flight: no {LANDING_NO_PROGRESS_M * 100:.0f} cm in "
                                        f"{LANDING_NO_PROGRESS_S:g} s, {along - seg.run_m:.2f} m past its end")
                    blocked = True
            if blocked:
                logger.warning("stairs flight %d: blocked ahead on the landing %.2f m past the end (pitch %.1f deg) "
                               "-- stopping here", i + 1, along - seg.run_m, pitch_deg)
            # TOP-OUT STOP: the hind feet off the last step by odometry (the
            # bound) AND the body seen settled walking off the end (TOP-OUT
            # SETTLED). Reading under CLIMB_PITCH_DEG but not seen settled
            # (a body that bobs over it, 2026-12-13 21:44) TOP_OUT_EXTRA_M past
            # the bound or past where level is expected (STAIRS_LEVEL_AT_M,
            # the distance every landing was checked for at the entry),
            # whichever is further: it stops there all the same -- and holds
            # standing on the flight (below).
            at_bound = along >= seg.run_m + HIND_CLEAR_M + TOP_OUT_MARGIN_M
            hind_clear = at_bound and top_out.settled
            unsettled_bound = (along >= seg.run_m + max(HIND_CLEAR_M + TOP_OUT_MARGIN_M, self.config.level_at_m)
                               + TOP_OUT_EXTRA_M and loose and not top_out.settled)
            if ((clear_from is not None or blocked or hind_clear or unsettled_bound)
                    and (blocked or hind_clear or unsettled_bound
                         or (clear_from is not None and top_out.settled
                             and math.hypot(x - clear_from[0], y - clear_from[1]) >= clear_m)
                         or (far_along is not None and along >= far_along - WALK_ON_MARGIN_M))
                    and (min_along is None or along >= min_along or blocked)
                    and (along >= seg.run_m + HIND_CLEAR_M or blocked)):
                # Where the flight would end.
                self.flight_end = FlightEnd(self._plan, i, along - seg.run_m, blocked,
                                            (odom.x, odom.y, odom.yaw), (x, y, yaw))  # type: ignore[union-attr]
                if not top_out.settled:
                    # Not seen level and settled: the hind feet may still be
                    # on the last step. Stop here and hold standing ON THE
                    # FLIGHT (_on_flight stays True: every give-up keeps it
                    # standing, never `ready`, a sit or passive).
                    await self._driver.stop()
                    raise _SafeStop(f"top_out_unconfirmed: flight {i + 1} stopped {along - seg.run_m:.2f} m past its "
                                    f"end{' (blocked)' if blocked else ''}, the body not seen level and settled "
                                    f"({top_out.why()}) -- the hind feet may still be on the last step; holding "
                                    "standing")
                logger.warning("stairs flight %d: level and settled (%s), the hind feet off the last step, %.2f m past "
                               "the end%s -- stopping here", i + 1, top_out.why(), along - seg.run_m,
                               " (blocked)" if blocked else "")
                if self._request is not None:
                    if not any(s.kind == "flight" for s in self._segs[i + 1:]):
                        # The last flight: the staircase is complete; the
                        # trigger applies at the end (traverse).
                        await self._driver.stop()
                        self._on_flight = False
                        self._stop_at_end = True
                        return
                    await self._stop_on_level("landing")
                self._on_flight = False
                return
            if far_along is not None and along > far_along:
                raise _SafeStop(f"landing_limit: {along - seg.run_m:.2f} m past the flight and not "
                                f"{'level' if clear_from is None else 'clear of the step'} -- {window.describe()}; "
                                "holding standing")
            if along > seg.run_m + FLIGHT_OVERRUN_M + clear_m:
                raise _SafeStop(f"overrun: {along:.2f} m along a {seg.run_m:.2f} m flight, not level")
            # The stairs proper: on the flight, climbing (the deep pitch seen),
            # short of its end, not yet level. There stuck means the height
            # not changing (FLIGHT DRIVE); elsewhere -- the foot, the top-out,
            # the walk-on -- progress along the line.
            stairs_proper = self._on_flight and climbed and clear_from is None and along < seg.run_m
            if stairs_proper:
                best_along, best_at = along, now
                if stall_z is None or abs(odom.z - stall_z) >= STALL_DZ_M:  # type: ignore[union-attr]
                    stall_z, stall_at = odom.z, now  # type: ignore[union-attr]
                elif now - stall_at > STALL_S:
                    raise _SafeStop(f"stuck: the height unchanged ({STALL_DZ_M * 100:.0f} cm) for {STALL_S:g} s "
                                    "on the flight")
            else:
                stall_z = None
                if along > best_along + NO_PROGRESS_M:
                    best_along, best_at = along, now
                elif now - best_at > NO_PROGRESS_S:
                    if not self._on_flight:
                        if self._can_fall_back():
                            # A drive that sends and does not move the robot
                            # (2026-12-11, /joy): still on level ground.
                            await self._driver.stop()
                            raise CannotStartFlight(f"no progress at the foot of the flight in {NO_PROGRESS_S:g} s "
                                                    "(the drive does not move the robot)")
                        raise _SafeStop("no progress at the foot of the flight")
                    raise _SafeStop(f"no progress for {NO_PROGRESS_S:g} s")
            if now > watchdog_at:
                raise _SafeStop(f"flight watchdog: {seg.run_m:.2f} m flight not done in time")
            off = _wrap(yaw - seg.heading)
            if self._on_flight and abs(math.degrees(off)) > OFF_LINE_STOP_DEG:
                raise _SafeStop(f"heading {math.degrees(off):+.0f} deg off the flight (over {OFF_LINE_STOP_DEG:g})")
            if self._on_flight and self._obstacle_ahead is not None and self._obstacle_reading():
                await self._wait_for_clear_flight()
                best_at = stall_at = self._clock()
                stall_z = None
                continue
            # No localiser fix on a flight (2-D localisation is unreliable
            # there): odometry and yaw only; landings re-anchor.
            if off_top:
                # Level ground: the landing's walk, steered gently.
                await self._drive(self.config.vx * LANDING_SPEED_FACTOR, _wrap(seg.heading - yaw), MAX_YAW_RATE)
            elif centring is not None and self._on_flight:
                # FLIGHT CENTRING: the same burst and bend, on the lidar's
                # lateral and heading where its evidence is good -- read
                # beside the flight proper, the offset carried to its end
                # (a snap back to raw odometry there would bend the wrong way).
                lat_c, off_c = centring.steer(lateral, off, along, read=0.0 <= along <= seg.run_m)
                wz = self._flight_burst(i, off_c, lat_c)
                await self._send(self._flight_vx(), wz, _wrap(-self._bend_rad(lat_c) - off_c), flight=True)
            else:
                wz = self._flight_burst(i, off, lateral)
                await self._send(self._flight_vx(), wz, _wrap(self._flight_target(seg.heading, lateral) - yaw),
                                 flight=True)
            if now - getattr(self, "_flight_log_at", -1e9) >= FLIGHT_LOG_S:
                # What was asked and what the robot did, twice a second
                # (2026-12-13: a climb veered 17 deg and stalled 0.6 m in,
                # and nothing recorded what the controller had sent).
                self._flight_log_at = now
                svx, swz, herr = getattr(self, "_last_sent", (0.0, 0.0, 0.0))
                logger.warning("stairs flight %d: along %.2f/%.2f m, lateral %+.2f m, heading %+.1f deg off, pitch "
                               "%.1f deg, z %+.2f m, %s%s; sent vx %.2f, yaw %+.2f rad/s (%s, steering for %+.1f deg)",
                               i + 1, along, seg.run_m, lateral, math.degrees(off), pitch_deg,
                               odom.z, "on the flight" if self._on_flight else "at the foot",  # type: ignore[union-attr]
                               ", climbing" if climbed else "", svx, swz,
                               "burst" if self._burst else "straight", math.degrees(herr))
            await self._tick()

    def _flight_centring(self, i: int):
        """FLIGHT CENTRING for flight segment `i`, or None (the switch off,
        or no local scan wired): then nothing is read and nothing changes."""
        if not self.config.flight_centring or not callable(self._local_scan):
            return None
        from stairs_flight_centring import FlightCentring
        meta = getattr(self._plan, "segment_meta", None) or ()
        width = meta[i][0] if i < len(meta) else None
        return FlightCentring(self._local_scan, flight=i, width_m=width, clock=self._clock)

    async def _stop_lost(self, _odom) -> None:
        if not self._on_flight:
            if self._request is not None:
                await self._stop_on_level()
            await self._driver.stop()
            if self._can_fall_back():
                raise CannotStartFlight("lost odometry/attitude at the foot of the flight")
            raise RuntimeError("lost odometry/attitude on level ground")
        raise _SafeStop("lost_attitude: no fresh attitude/odometry from the robot")

    def landing_arrive_m(self) -> Tuple[float, ...]:
        """How far past a flight's end the body centre may stop on a straight
        landing: the tail just off the last step reads level (half the body +
        the level hold's creep: StairsConfig.level_at_m), then the walk-on
        (STAIRS_CLEAR_TOP_M)."""
        at = self.config.level_at_m
        return (at, at + max(0.0, self.config.clear_top_m))

    def landing_arrivals(self, window: Optional[WalkOn]):
        """landing_fit_problem's `arrive_m` for this walker: where the body's
        centre may stop coming off a flight onto a landing, or why it cannot
        stop on it. A turning landing (`window`): from the hind-clear minimum
        (level confirmed, and the centre HIND_CLEAR_M past the edge) to the
        walk-on cut to the window. Refused by the rule every mode shares
        (stairs_alignment.walk_on_problem): the window must reach past both
        the hind-clear minimum and where level is confirmed."""
        if window is None:
            return self.landing_arrive_m()
        dr = dead_reckoning_m(self._dr_plan, window)
        if dr > 0.0:
            window = replace(window, max_m=window.max_m - dr)
        why = walk_on_problem(window, self.config.level_at_m)
        if why is not None:
            return why + (f" (walked down on odometry alone: the far end cut by {dr:.2f} m)" if dr > 0.0 else "")
        at = max(window.min_m, self.config.level_at_m)
        upper = min(at + max(0.0, self.config.clear_top_m), window.max_m - WALK_ON_MARGIN_M)
        # Dead-reckoned: the line-up must also plan from the worst-case TRUE stop.
        return (window.min_m, upper) + ((upper + dr,) if dr > 0.0 else ())

    def _landing_space(self, plan, i: int):
        """The landing's free space: cut by the planning grid when the
        aligner has one (StairsAligner.landing_space), else the map's."""
        if self.aligner is not None:
            return self.aligner.landing_space(plan, i)
        return landing_space(plan, i)

    async def _walk_landing(self, i: int, seg: _Seg) -> None:
        """Level ground: walk to the turn point, turn in place, re-align."""
        self._on_flight = False
        self._set_phase("landing", i)
        nxt = next((s for s in self._segs[i + 1:] if s.kind == "flight"), None)
        if nxt is None:
            # A trailing landing: walk to its end.
            await self._walk_to(seg.end, seg.heading)
            return
        if self.aligner is not None:
            # The line-up plans from where the robot came off the flight --
            # the pose landing_fit_problem checked at the entry -- inside the
            # landing's own free space; no blind approach walk first (on a
            # small landing that could end where no plan starts).
            await self._align_landing(i, nxt)
            return
        approach = (nxt.start[0] - APPROACH_M * math.cos(nxt.heading), nxt.start[1] - APPROACH_M * math.sin(nxt.heading))
        await self._walk_to(approach, None)
        await self._turn_to(nxt.heading)
        # Re-align once, on the localiser where it is in this frame.
        odom = self._fresh_odometry()
        if odom is not None:
            self._apply_fix(odom)
            x, y, _ = self._geometry_pose(odom)
            lateral = -(x - nxt.start[0]) * math.sin(nxt.heading) + (y - nxt.start[1]) * math.cos(nxt.heading)
            if abs(lateral) > REALIGN_TOL_M:
                await self._walk_to(approach, None)
                await self._turn_to(nxt.heading)

    def pose_from_flight_end(self, plan: Any = None) -> Optional[Tuple[float, float, float]]:
        """The robot's pose in the geometry frame by odometry alone since the
        last flight ended (FlightEnd) -- a few metres of odometry, good
        where the map localiser is lost on a landing -- or None (no flight
        ended in `plan`'s walk, no fresh odometry)."""
        end = self.flight_end
        if end is None or (plan is not None and end.plan is not plan):
            return None
        o = self._fresh_odometry()
        if o is None:
            return None
        return carry((o.x, o.y, o.yaw), end.odom, end.pose)

    async def _align_landing(self, landing: int, nxt: _Seg) -> None:
        """Line up with the next flight on this landing (controller mode), in
        the geometry frame from odometry, re-anchored first on a sound map fix
        (_apply_fix). The detector refines the target both ways
        (2026-12-14): in the map frame only going up with that fix just
        taken (the map frame IS the geometry frame); otherwise -- a descent,
        whose map frame is the upper floor's, or no fix taken -- in the
        odometry frame from the line-up's own pose (stairs_alignment
        DETECTING WHILE LOST), so the next flight's edge (its drop edge going
        down) corrects the line-up's dead reckoning."""
        odom = self._fresh_odometry()
        fixed = self._apply_fix(odom) if odom is not None else False
        map_frame = fixed and self._plan is not None and self._plan.entry_in_geometry is None
        plan = self._plan
        index = self._segs.index(nxt)
        prior = next((p for i, p in plan_flights(plan) if i == index), None)
        if prior is None:
            return

        def pose():
            o = self._fresh_odometry()
            return self._geometry_pose(o) if o is not None else None

        def detect_frame():
            if map_frame and self._map_pose() is not None:
                return None
            return ("odom", pose())
        space = self._landing_space(plan, landing)
        end, here = self.flight_end, pose()
        depth = None
        if end is not None and end.blocked and end.segment == landing - 1 and here is not None:
            # Stopped against the landing's far side: it is no deeper than that.
            space, depth = landing_depth_cut(plan, landing, space, here)
            if depth is not None:
                logger.warning("stairs: landing %d measured %.2f m deep past the flight's top (the robot stopped "
                               "against its far side) -- lining up inside that", landing + 1, depth)
        try:
            result = await self._align(prior, space=space, pose=pose, detect=True,
                                       far_side=landing_far_side(plan, landing), detect_frame=detect_frame)
        except RuntimeError as exc:
            if depth is None:
                raise
            raise RuntimeError(f"{exc} -- the landing measured {depth:.2f} m deep where the robot stopped against "
                               "its far side") from None
        if result is not None:
            self._note_standoff(index, result.standoff_m)
        if result is not None and result.source != "map":
            # Steer the flight on the line lined up on (a moved edge).
            o = self._fresh_odometry()
            here = pose()
            if o is not None and here is not None:
                self._set_transform(carry(here, result.target, (nxt.start[0], nxt.start[1], nxt.heading)), o)

    async def _walk_to(self, target: Tuple[float, float], final_heading: Optional[float]) -> None:
        """Turn to face `target`, then walk straight to it (landing only)."""
        odom = self._require_level_odom()
        x, y, _ = self._geometry_pose(odom)
        distance = math.hypot(target[0] - x, target[1] - y)
        if distance <= ARRIVED_M:
            return
        await self._turn_to(math.atan2(target[1] - y, target[0] - x))
        speed = max(self.config.climb_speed_mps * LANDING_SPEED_FACTOR, 0.05)
        deadline = self._clock() + distance / speed * DEADLINE_FACTOR + DEADLINE_MARGIN_S
        while True:
            self._check_level_request()
            odom = self._require_level_odom()
            x, y, yaw = self._geometry_pose(odom)
            dx, dy = target[0] - x, target[1] - y
            if math.hypot(dx, dy) <= ARRIVED_M or (dx * math.cos(yaw) + dy * math.sin(yaw)) <= 0.0:
                await self._driver.set_velocity(STOPPED, self._drive_gait)
                return
            if self._clock() > deadline:
                raise _SafeStop("landing: did not reach the turn point in time")
            await self._drive(self.config.vx * LANDING_SPEED_FACTOR, _wrap(math.atan2(dy, dx) - yaw),
                              MAX_YAW_RATE)
            await self._tick()

    async def _turn_to(self, heading: float) -> None:
        """Turn in place (landing only) until within TURN_DONE_DEG."""
        deadline = self._clock() + TURN_TIMEOUT_S
        while True:
            self._check_level_request()
            odom = self._require_level_odom()
            err = _wrap(heading - self._geometry_pose(odom)[2])
            if abs(math.degrees(err)) <= TURN_DONE_DEG:
                await self._driver.set_velocity(STOPPED, self._drive_gait)
                return
            if self._clock() > deadline:
                raise _SafeStop("landing: the turn did not finish in time")
            rate = max(MIN_TURN_RATE, min(TURN_RATE, abs(err) * K_YAW))
            await self._drive(0.0, math.copysign(rate, err) / K_YAW, TURN_RATE, turning=True)
            await self._tick()

    def _check_cut(self) -> None:
        """A second E-Stop holds the robot on the flight: nothing more is driven."""
        if self._held_by_estop:
            raise _SafeStop(HELD_REASON)

    def _check_level_request(self) -> None:
        if self._request is not None:
            raise _PendingLevelStop()

    def _require_level_odom(self) -> Odometry:
        odom = self._fresh_odometry()
        if odom is None:
            raise _SafeStop("lost_attitude on a landing")
        if self._posture() == "fallen":
            raise _SafeStop("fallen")
        return odom

    # --- internals: the flight drive (FLIGHT DRIVE) ----------------------------------

    def _descending(self) -> bool:
        return getattr(self._plan, "direction", "up") == "down"

    def _flight_vx(self) -> float:
        """The flight's steady forward speed: the climb's vx, the descent's
        descend_vx (never more than vx). Never slowed for heading."""
        if self._descending():
            return max(0.0, min(self.config.descend_vx, self.config.vx))
        return self.config.vx

    def _flight_speed_mps(self) -> float:
        """Expected ground speed along a flight, for its watchdog and a
        finishing deadline: climb_speed_mps, scaled down for the descent's
        slower command."""
        speed = self.config.climb_speed_mps
        if self._descending() and self.config.vx > 0.0:
            speed *= self._flight_vx() / self.config.vx
        return max(speed, 0.02)

    def _flight_target(self, heading: float, lateral: float = 0.0) -> float:
        """The line steered for: the flight's heading, bent towards its axis
        by BURST_LATERAL_BEND_DEG while the lateral bend is on, else leaning
        towards it with the lateral offset (CENTRE LINE)."""
        return heading - self._bend_rad(lateral)

    def _bend_rad(self, lateral: float) -> float:
        """How far the line steered for turns towards the axis (+: right, for
        a robot left of it): the bend while on, else the lean (CENTRE LINE)."""
        if self._lateral_bend != 0.0:
            return self._lateral_bend * math.radians(BURST_LATERAL_BEND_DEG)
        lean = _clamp(LATERAL_LEAN_DEG_PER_M * lateral, LATERAL_LEAN_MAX_DEG)
        return math.radians(lean)

    def _flight_burst(self, i: int, off: float, lateral: float) -> float:
        """The yaw rate to send on a flight before yaw_sign: 0, or the full
        burst (+-flight_burst_wz) -- never anything in between. `off`: yaw
        minus the flight's heading; `lateral`: left of its axis (+)."""
        if self._lateral_bend == 0.0 and abs(lateral) > BURST_LATERAL_ON_M:
            self._lateral_bend = math.copysign(1.0, lateral)
        elif self._lateral_bend != 0.0 and abs(lateral) < BURST_LATERAL_OFF_M:
            self._lateral_bend = 0.0
        # Error to the line steered for: positive = turn anticlockwise;
        # averaged over HEADING_FILTER_S (NATURAL WALK).
        raw = _wrap(-self._bend_rad(lateral) - off)
        now = self._clock()
        prev, at = getattr(self, "_err_filtered", None), getattr(self, "_err_at", None)
        if prev is None or at is None:
            err = raw
        else:
            a = min(1.0, max(0.0, now - at) / HEADING_FILTER_S)
            err = _wrap(prev + a * _wrap(raw - prev))
        self._err_filtered, self._err_at = err, now
        err_deg = math.degrees(err)
        if self._burst == 0.0:
            if abs(err_deg) > BURST_ON_DEG:
                self._burst = math.copysign(1.0, err)
                logger.warning("stairs flight %d: %+.1f deg off the line steered for (lateral %+.2f m) -- turn burst %+.2f rad/s",
                               i + 1, -err_deg, lateral, self._burst * self._burst_wz())
        elif abs(math.degrees(raw)) < BURST_OFF_DEG or math.copysign(1.0, raw) != self._burst:
            # Ended on the LIVE heading: the averaged one lags, and holding a
            # burst on it turns past the line and fires one back.
            self._burst = 0.0
            self._err_filtered = raw
            logger.warning("stairs flight %d: back on the line (%+.1f deg) -- burst ended", i + 1,
                           -math.degrees(raw))
        return self._burst * self._burst_wz()

    def _burst_wz(self) -> float:
        return max(0.0, self.config.flight_burst_wz)

    async def _drive(self, vx: float, heading_error: float, limit: float, turning: bool = False) -> None:
        """Level ground: proportional yaw, capped at `limit`, quantised."""
        vyaw = _clamp(K_YAW * heading_error, limit)
        vyaw = round(vyaw / YAW_QUANTUM) * YAW_QUANTUM
        await self._send(vx, vyaw, heading_error)

    async def _send(self, vx: float, vyaw: float, heading_error: float, flight: bool = False) -> None:
        """Send (vx, 0, vyaw x yaw_sign). `flight`: vx is a SPEED -- on a
        drive that offers `set_flight_velocity` (ChannelStairsDrive) it goes
        out through FORWARD_CURVE as a speed, so the climb's 0.64 is /joy's
        full stick (FLIGHT DRIVE), not the stick 0.64 a level-ground walk's
        vx stands for there."""
        vyaw *= self.config.yaw_sign
        self._check_cut()
        # A held /joy drive silenced underneath (the handheld remote, a lost
        # link): never start the walk again -- and never on another channel.
        lost = getattr(self._driver, "lost", None)
        why = lost() if callable(lost) else None
        if why:
            if self._on_flight:
                raise _SafeStop(f"drive lost: {why}")
            await self._driver.stop()
            if self._can_fall_back():
                raise CannotStartFlight(f"the stairs drive stopped: {why}")
            raise RuntimeError(f"the stairs drive stopped: {why}")
        send = getattr(self._driver, "set_flight_velocity", None) if flight else None
        if not callable(send):
            send = self._driver.set_velocity
        try:
            self._last_sent = (float(vx), float(vyaw), float(heading_error))
            await send((float(vx), 0.0, float(vyaw)), self._drive_gait)
            await self._driver.top_up()
        except Exception as exc:  # noqa: BLE001 -- a motion failure
            if self._on_flight:
                raise _SafeStop(f"motion failed: {exc}") from exc
            if self._can_fall_back():
                try:
                    await self._driver.stop()
                except Exception:  # noqa: BLE001
                    logger.exception("stairs: stopping a drive that would not start failed")
                raise CannotStartFlight(f"the drive refused the climb: {exc}") from exc
            raise
        if self._held_by_estop:
            # Held while that call was out: whatever it opened goes too.
            await self._driver.stop()
            raise _SafeStop(HELD_REASON)

    def _obstacle_reading(self) -> bool:
        try:
            return self._obstacle_ahead() is True  # type: ignore[misc]
        except Exception:  # noqa: BLE001 -- a detector fault is not an obstacle
            logger.exception("stairs: the obstacle reading failed")
            return False

    async def _wait_for_clear_flight(self) -> None:
        """Stop, stand, ask to pass; go on after two clear readings; safe stop
        after OBSTACLE_WAIT_S."""
        await self._driver.set_velocity(STOPPED, self._drive_gait)
        previous = self._phase
        self._phase = "holding"
        self._changed()
        logger.warning("stairs: something on the flight ahead -- waiting")
        say = asyncio.ensure_future(self._say(EXCUSE_LINE))
        try:
            started = self._clock()
            clear = 0
            while clear < OBSTACLE_CLEAR_READINGS:
                now = self._clock()
                if self._deadline is not None and now > self._deadline:
                    raise _SafeStop("deadline: blocked on the flight")
                if now - started > OBSTACLE_WAIT_S:
                    raise _SafeStop(f"obstacle on the flight for {OBSTACLE_WAIT_S:g} s")
                if self._posture() == "fallen":
                    raise _SafeStop("fallen")
                reading = None
                try:
                    reading = self._obstacle_ahead()  # type: ignore[misc]
                except Exception:  # noqa: BLE001
                    reading = None
                clear = clear + 1 if reading is False else 0
                await self._tick()
        finally:
            say.cancel()
        self._phase = "finishing" if self._deadline is not None else (previous or "flight")
        self._changed()

    async def _tick(self) -> None:
        self._wake.clear()
        await self._sleep(TICK_S)
        self._check_cut()

    # --- internals: safe stop and help ---------------------------------------------

    def _safe_stop_target(self) -> str:
        """The robot type's safe-stop state (`ready` on both types: a slow,
        controlled lie-down), from shared robot_capabilities -- never passive.
        The adapter's robot type is known since the first connect (no call)."""
        return capabilities_for(getattr(self._adapter, "robot_type", None)).safe_stop_state

    async def _send_own_state(self, target: str) -> None:
        """Send a state this controller decided on, past its own guard."""
        self._own_target = target
        try:
            await self._adapter.set_state(target)
        finally:
            self._own_target = None

    async def _safe_stop_here(self) -> None:
        """Stop where the robot is. ON A FLIGHT: stop the walk and hold
        standing (`balance_stand`), motors on -- never `ready`, a sit or
        `passive` there (spec 2026-12-12 section 1; the 2026-12-10 "safe stop =
        lie down" answer was for level ground only). ON LEVEL GROUND: the
        robot type's safe-stop state (`ready`), as before."""
        if self._sent_estop:
            # This controller cut the motors already (on level ground): send nothing more.
            self._held_standing = False
            return
        if self._held_by_estop:
            # A second E-Stop already stopped the walk and stood it (hold_now).
            self._held_standing = True
            return
        try:
            await self._driver.stop()
        except Exception:  # noqa: BLE001
            logger.exception("stairs: cutting the stream for a safe stop failed")
        target = HOLD_STATE if self._on_flight else self._safe_stop_target()
        self._held_standing = target == HOLD_STATE
        try:
            await self._send_own_state(target)
        except Exception:  # noqa: BLE001 -- the stream is cut; the robot stands where it stopped
            logger.exception("stairs: `%s` for the safe stop failed", target)

    async def _hold_and_call(self, reason: str) -> None:
        logger.error("STAIRS SAFE STOP: %s -- %s and calling for help", reason,
                     "holding standing on the flight" if self._on_flight else "safe stop where it is")
        self._finishing_reason = reason
        self._phase = "safe_stopped"
        self._held_standing = True if (self._on_flight or self._held_by_estop) else (
            False if self._sent_estop else None)
        self._changed()
        await self._safe_stop_here()
        self._changed()
        self._hold_started.set()
        if self._released is None and self._release_pending is not None:
            # Someone already asked to take over or stop (it waited for the
            # finish that did not come): that is the person the call is for.
            self._released = self._release_pending
            logger.warning("stairs: safe stop released at once -- %s was already waiting", self._released)
        if self._released is None and self._sent_estop:
            # The motors were cut on level ground: nobody needs calling. Held
            # on the flight (a second E-Stop, a give-up), it still does.
            self._released = "estop"
        await self._call_until_released()

    async def _call_until_released(self) -> None:
        while self._released is None:
            await self._say(HELP_LINE)
            waited = 0.0
            while self._released is None and waited < HELP_EVERY_S:
                await self._sleep(min(1.0, HELP_EVERY_S - waited))
                waited += 1.0
        logger.warning("stairs: help call ended -- %s", self._released)

    async def _say(self, key: str) -> bool:
        if self._voice is None:
            return False
        try:
            return bool(await self._voice.say(key, ignore_estop=True))
        except TypeError:
            return bool(await self._voice.say(key))
        except Exception:  # noqa: BLE001 -- a line never breaks the stop
            logger.exception("stairs: saying %s failed", key)
            return False

    def _finish(self, keep_persisted: bool = False) -> None:
        self._holding_on_flight_after = self._phase == "safe_stopped" and self._on_flight
        # Held there by a second E-Stop too: still standing on the flight.
        self._left_on_flight_carry = self._holding_on_flight_after
        self._left_level_since = None
        odom = self._fresh_odometry() if self._holding_on_flight_after else None
        self._left_at = (odom.x, odom.y) if odom is not None else None
        self._engaged = False
        self._on_flight = False
        self._phase = None
        self._deadline = None
        if not keep_persisted:
            try:
                self._persist(None)
            except Exception:  # noqa: BLE001
                logger.exception("stairs: clearing the persisted stairs state failed")
        self._settled.set()
        try:
            self._publish()
        except Exception:  # noqa: BLE001
            logger.exception("stairs: publishing the stairs state failed")


def _takes(fn: Any, name: str) -> bool:
    """Whether `fn` accepts the keyword `name` (an older switch_floor does not)."""
    try:
        return name in inspect.signature(fn).parameters
    except (TypeError, ValueError):
        return False


class _PendingLevelStop(Exception):
    """A request seen on level ground, mid-walk or mid-turn (landing)."""


__all__ = ["Odometry", "StairsConfig", "StairsController", "StopDecision", "TRIGGERS", "segments_of"]
