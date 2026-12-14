"""The stairs controller's drive: its velocity goes out through the bridge's
own drive channel (DRIVE_CHANNEL: /joy or gRPC), not a gRPC stream of its own
(spec 2026-12-12 section 2).

WHY. On 2026-12-11 rover-jetson ran DRIVE_CHANNEL=joy and the controller's own
gRPC `VelocityDriver` stream never moved the legs, while Nav2's walks -- which
reach the robot through `drive_channel.DriveChannel` -- walked fine. So the
controller now drives through that same DriveChannel, the one DRIVE and the
nav supervisor use: whatever channel this bridge drives with, the climb does.

WHAT IT KEEPS (the controller's rules, unchanged):
  * one held command, forward + yaw rate only: vy is ALWAYS 0 (no crab);
  * re-issued only on change (the controller quantises its yaw correction);
    the same command sent again is the keepalive -- for /joy it refreshes the
    driver's watchdog and publishes the same stick frame (/joy needs the
    frames at 22 Hz, which JoyDriver's own loop sends), for gRPC it changes
    nothing and the channel's own watchdog tops the held sequence up;
  * cancellable at once: `stop()` is DriveChannel.stop() -- rest frames on
    /joy, the gRPC stream cancelled -- with no ramp. `set_velocity(STOPPED)`
    is a stop of the walk (rest frames / a brake), the robot stays standing.

UNITS. STAIRS_VX (0.64) is what the operator held on the handheld remote on
2026-11-29: a forward STICK of 0.64 at speed ratio 10. JoyDriver maps a
velocity to a stick through joy_mapping.FORWARD_CURVE (0.64 m/s -> stick 1.0),
so on /joy the forward command is taken as a stick and handed to JoyDriver as
the speed that maps back to exactly that stick (speed_on): the robot gets the
operator's stick. On gRPC the number goes into the sequence unchanged, as
before. The yaw rate (rad/s) goes through TURN_CURVE on /joy like any DRIVE:
any correction under its first point is lifted to stick 0.3 (the remote's own
dead zone jump), so the smallest correction /joy can make is ~0.18 rad/s in
place (more while walking, WALK_TURN_CURVE) -- unverified on a flight.

ON A FLIGHT (2026-12-13, the operator's own remote drive: full forward stick,
firm turn bursts). `set_flight_velocity` takes the forward command as a SPEED:
JoyDriver maps it through FORWARD_CURVE, so STAIRS_VX 0.64 is stick 1.0 (full
stick, as the operator climbs) and a 0.2 m/s descent stick ~0.45. Through
`set_velocity` the same 0.64 is stick 0.64 -- the level-ground walks keep
that. A steering burst of 1.0 rad/s is one steady turn stick (~0.77 on
TURN_CURVE) for as long as it is held; the controller sends nothing smaller.

NO SILENT FALLBACK. A drive that cannot go on /joy under DRIVE_CHANNEL=joy
raises (DriveChannel's own rule), and a /joy drive silenced mid-flight (the
handheld remote, a lost link) is reported by `lost()`: the controller holds
standing rather than letting the next command start the walk again on gRPC.
"""
from __future__ import annotations

import logging
import math
from typing import Callable, Optional

from joy_mapping import FORWARD_CURVE, speed_on
from velocity_driver import STOPPED, Velocity

logger = logging.getLogger("robot_bridge.stairs_drive")


class ChannelStairsDrive:
    """The controller's driver (set_velocity / top_up / stop), over the
    bridge's DriveChannel. `sdk_state()` and `robot_type()` are the bridge's
    latest readings (no RPC): /joy starts only from the drive's gait or
    balance_stand."""

    def __init__(self, drive, *, sdk_state: Callable[[], Optional[str]],
                 robot_type: Callable[[], Optional[str]] = lambda: "quad",
                 forward_is_stick: bool = True) -> None:
        self._drive = drive
        self._sdk_state = sdk_state
        self._robot_type = robot_type
        self._forward_is_stick = forward_is_stick
        self._held: Optional[Velocity] = None
        self._gait: Optional[str] = None
        # The channel the current held command went out on ("joy" | "grpc").
        self._channel: Optional[str] = None

    @property
    def mode(self) -> str:
        return getattr(self._drive, "mode", "grpc")

    def refusal_for(self, gait: str) -> Optional[str]:
        """Why a climb in `gait` can never go out on this channel, or None.
        RL is the stick's alone (drive_channel._pick): with no /joy channel
        (DRIVE_CHANNEL=grpc) it is refused, with no gRPC fallback. Whether
        /joy is usable at this moment (the remote, the link) is the drive's
        own check when it starts, on level ground. A drive that cannot say
        (no `mode`) is not refused. DriveChannel has a /joy driver in every
        mode but grpc (it refuses joy/auto without one)."""
        if gait == "rl" and getattr(self._drive, "mode", None) == "grpc":
            return "RL is driven on /joy only, and this bridge has no /joy channel (DRIVE_CHANNEL=grpc)"
        return None

    def _predict_channel(self, gait: str) -> str:
        """The channel a drive starting now goes on (DriveChannel._pick's
        rule, read without starting one)."""
        current = getattr(self._drive, "channel", None)
        if current is not None:
            return current
        if self.mode == "grpc":
            return "grpc"
        joy = getattr(self._drive, "joy", None)
        if joy is None:
            return "grpc"
        try:
            reason = joy.unusable_reason(gait, self._robot_type(), self._sdk_state())
        except Exception:  # noqa: BLE001 -- unknown: DriveChannel decides (and raises under joy)
            reason = "unknown"
        if reason is None:
            return "joy"
        return "joy" if self.mode == "joy" else "grpc"

    def _command(self, velocity: Velocity, channel: str, as_speed: bool = False) -> Velocity:
        vx, _vy, vyaw = (float(c) for c in velocity)
        if not (math.isfinite(vx) and math.isfinite(vyaw)):
            raise ValueError(f"non-finite stairs velocity {velocity}")
        if channel == "joy" and self._forward_is_stick and vx != 0.0 and not as_speed:
            # The operator's stick, through the curve JoyDriver inverts.
            vx = math.copysign(speed_on(min(1.0, abs(vx)), FORWARD_CURVE), vx)
        return (vx, 0.0, vyaw)   # never a crab

    def lost(self) -> Optional[str]:
        """Why the held drive is no longer going out, or None: a /joy drive
        silenced by the handheld remote or a lost link while held."""
        if self._held is None or self._held == STOPPED or self._channel != "joy":
            return None
        if getattr(self._drive, "channel", None) is not None:
            return None
        joy = getattr(self._drive, "joy", None)
        if joy is not None and getattr(joy, "silenced_by_remote", False):
            return "the handheld remote took over /joy"
        return "the /joy drive stopped (link lost or rested)"

    async def set_flight_velocity(self, velocity: Velocity, gait: str) -> bool:
        """set_velocity with the forward command as a SPEED (ON A FLIGHT):
        on /joy it goes through FORWARD_CURVE as m/s, so 0.64 is full stick."""
        return await self.set_velocity(velocity, gait, as_speed=True)

    async def set_velocity(self, velocity: Velocity, gait: str, as_speed: bool = False) -> bool:
        """Hold `velocity` (vy dropped). The same command again is the
        keepalive. STOPPED ends the walk standing. `as_speed`: forward is a
        speed, not a stick (set_flight_velocity)."""
        if tuple(float(c) for c in velocity) == STOPPED:
            held, self._held = self._held, STOPPED
            if held in (None, STOPPED):
                return False
            return bool(await self._drive.set_velocity(STOPPED, gait, sdk_state=self._sdk_state()))
        channel = self._predict_channel(gait)
        command = self._command(velocity, channel, as_speed)
        changed = command != self._held or gait != self._gait
        self._held, self._gait = command, gait
        self._channel = channel
        sent = await self._drive.set_velocity(command, gait, sdk_state=self._sdk_state())
        actual = getattr(self._drive, "channel", None)
        if actual is not None and actual != channel:
            # Predicted wrong (auto): convert for the channel it went out on.
            self._channel = actual
            fixed = self._command(velocity, actual, as_speed)
            if fixed != command:
                self._held = fixed
                sent = await self._drive.set_velocity(fixed, gait, sdk_state=self._sdk_state())
        return bool(sent) or changed

    async def top_up(self) -> bool:
        """Nothing of its own: every tick's set_velocity is the keepalive,
        and the channel's own loops publish /joy and top the gRPC sequence up."""
        return False

    async def stop(self) -> None:
        """Cut the walk now, no ramp (DriveChannel.stop: both channels)."""
        self._held = None
        self._channel = None
        await self._drive.stop()


__all__ = ["ChannelStairsDrive"]
