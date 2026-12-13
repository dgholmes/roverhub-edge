"""The flight walk a Nav2 goal falls into when the robot tips onto a staircase
(2026-12-13). No stairs zone needed: the trigger is the body's tilt
(nav_supervisor.FlightTilt), so a plain goal across stairs painted walkable --
the PICT stairwell on the 11-29 map, COEX's short in-floor flights -- walks
them.

WHY. On the PICT stairs Nav2 cannot drive a flight. With the body pitched
20-30 deg the obstacle cloud, cut against a floor plane assumed level, puts
the steps and side walls inside the robot's own body ("opening too narrow
(0.00 m, body 0.42 m)"); Nav2 crawls under the slowest the robot steps, shuffles
sideways, and the stuck rules end the goal halfway down (18:18 and 18:19 that
day). So on a flight the bridge stops listening to Nav2 and walks it the way
the operator does with the remote (their own drive, manual-171407): a steady
stick straight on, slower going down, and the heading put back with short firm
turns -- never the small duty-cycled trims that made the hind legs shudder.

WHAT IT DOES, from `begin()` to `end()`:

  * Straight on along the heading the body had when it tipped on (odometry
    yaw, not the map: AMCL is unreliable with the lidar tilted).
  * Up or down from the odometry height, not the IMU's pitch sign (which
    nothing measured today): every flight starts at DOWN_VX, and switches to
    UP_VX once the body has risen DIRECTION_DZ_M. Down stays at DOWN_VX.
  * Heading: a burst at BURST_WZ once the body is BURST_ON_DEG off, held
    until it is back within BURST_OFF_DEG; nothing in between. A burst that
    makes it worse by WRONG_WAY_DEG flips the turn's sign once, loudly -- the
    yaw sign of a /joy turn against odometry yaw is the one convention this
    module cannot check offline.
  * Stops (FlightStop -> the supervisor refuses the goal; the robot stands
    where it is, never lies or sits on a flight): MAX_OFF_DEG off the line;
    the height unchanged by STALL_DZ_M for STALL_S; MAX_FLIGHT_S in all; no
    odometry for ODOM_MAX_AGE_S.

Pure: no I/O but logging; the supervisor feeds it odometry and sends what it
returns."""
from __future__ import annotations

import logging
import math
from dataclasses import dataclass
from typing import Optional

logger = logging.getLogger("robot_bridge.tilt_flight")

UP_VX = 0.64            # m/s: stick 1.0 (joy_mapping.FORWARD_CURVE), the operator's climb
DOWN_VX = 0.20          # m/s: about stick 0.45; the operator went down at a quarter stick, pausing
BURST_WZ = 0.6          # rad/s while walking: about stick 0.47 (WALK_TURN_CURVE)
BURST_ON_DEG = 6.0
BURST_OFF_DEG = 2.0
WRONG_WAY_DEG = 4.0     # a burst that adds this much error has the wrong sign
MAX_OFF_DEG = 40.0
DIRECTION_DZ_M = 0.08   # risen this much: climbing
STALL_DZ_M = 0.05
STALL_S = 6.0
MAX_FLIGHT_S = 90.0
ODOM_MAX_AGE_S = 1.0
LOG_S = 1.0


class FlightStop(Exception):
    """The flight walk must stop; str() is the refusal reason."""


@dataclass
class TiltFlightConfig:
    up_vx: float = UP_VX
    down_vx: float = DOWN_VX
    burst_wz: float = BURST_WZ


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class TiltFlightWalk:
    def __init__(self, config: Optional[TiltFlightConfig] = None) -> None:
        self.config = config or TiltFlightConfig()
        self.turn_sign = 1.0     # kept across flights once flipped
        self.active = False
        self._heading = 0.0
        self._z0 = 0.0
        self.direction: Optional[str] = None   # "up" | "down" | None (not yet known)
        self._started = 0.0
        self._stall_t = 0.0
        self._stall_z = 0.0
        self._burst: Optional[float] = None    # the burst's sign, or None
        self._burst_off_deg = 0.0              # |off| when the burst began
        self._flipped = False
        self._logged_at: Optional[float] = None

    def begin(self, odom, now: float) -> None:
        self._check_odom(odom)
        self.active = True
        self._heading = odom.yaw
        self._z0 = self._stall_z = odom.z
        self._started = self._stall_t = now
        self.direction = None
        self._burst = None
        self._flipped = False
        self._logged_at = None
        logger.warning("flight walk: the robot tipped onto a flight; walking it straight on (heading %.1f deg, "
                       "Nav2 not followed until level ground)", math.degrees(odom.yaw))

    def end(self, why: str) -> None:
        if self.active:
            logger.warning("flight walk ended: %s", why)
        self.active = False

    @staticmethod
    def _check_odom(odom) -> None:
        if odom is None:
            raise FlightStop("flight_no_odometry: no odometry on the flight")
        if not (math.isfinite(odom.z) and math.isfinite(odom.yaw)) or not odom.age_s <= ODOM_MAX_AGE_S:
            raise FlightStop(f"flight_no_odometry: odometry {getattr(odom, 'age_s', float('nan')):.1f} s old")

    def step(self, odom, now: float) -> tuple:
        """(vx, wz) to send now. Raises FlightStop."""
        self._check_odom(odom)
        cfg = self.config
        dz = odom.z - self._z0
        if self.direction is None:
            if dz >= DIRECTION_DZ_M:
                self.direction = "up"
                logger.warning("flight walk: climbing (risen %.2f m); %.2f m/s", dz, cfg.up_vx)
            elif dz <= -DIRECTION_DZ_M:
                self.direction = "down"
                logger.warning("flight walk: descending (down %.2f m); %.2f m/s", -dz, cfg.down_vx)
        if now - self._started > MAX_FLIGHT_S:
            raise FlightStop(f"flight_too_long: still on the flight after {MAX_FLIGHT_S:g} s")
        if abs(odom.z - self._stall_z) >= STALL_DZ_M:
            self._stall_t, self._stall_z = now, odom.z
        elif now - self._stall_t >= STALL_S:
            raise FlightStop(f"flight_stalled: the height has not changed for {STALL_S:g} s on the flight")
        off = _wrap(odom.yaw - self._heading)
        off_deg = abs(math.degrees(off))
        if off_deg > MAX_OFF_DEG:
            raise FlightStop(f"flight_off_line: {math.degrees(off):+.0f} deg off the flight's line")
        if self._burst is None:
            if off_deg > BURST_ON_DEG:
                self._burst = -math.copysign(1.0, off)
                self._burst_off_deg = off_deg
        else:
            if off_deg < BURST_OFF_DEG or math.copysign(1.0, off) == self._burst:
                self._burst = None       # back on the line, or past it
            elif off_deg > self._burst_off_deg + WRONG_WAY_DEG and not self._flipped:
                self.turn_sign = -self.turn_sign
                self._flipped = True
                logger.error("flight walk: a turn made the heading worse (%.1f -> %.1f deg off); the /joy turn "
                             "sign is flipped (now %+g) -- check STAIRS_YAW_SIGN", self._burst_off_deg,
                             off_deg, self.turn_sign)
                self._burst_off_deg = off_deg
        vx = cfg.up_vx if self.direction == "up" else cfg.down_vx
        wz = 0.0 if self._burst is None else self._burst * cfg.burst_wz * self.turn_sign
        if self._logged_at is None or now - self._logged_at >= LOG_S:
            self._logged_at = now
            logger.warning("flight walk: %s, height %+.2f m, heading %+.1f deg off, pitch %.1f deg; vx %.2f, "
                           "yaw %+.2f rad/s", self.direction or "direction not known yet", dz,
                           math.degrees(off), abs(math.degrees(odom.pitch)) if math.isfinite(odom.pitch) else
                           float("nan"), vx, wz)
        return vx, wz


__all__ = ["FlightStop", "TiltFlightConfig", "TiltFlightWalk"]
