"""One run part's battery picture, and the §C.2 decision (schema 0.0.46).

Spec: docs/superpowers/specs/2026-12-10-battery-return-and-resume-design.md
in the root repo, §C.2. Every number and formula comes from
shared.schemas.energy, which the backend uses too, so the bridge's decision
and the console's estimate cannot drift. This module only keeps the
readings and the run's correction `k`, and turns lengths into estimates.

  * `record(pct, upright)` on every watch tick. `pct()` is the lowest upright
    reading of the last PCT_WINDOW_S (decision_pct): the gauge's 1-4 point
    recovery when the load drops never reads as charge.
  * `before_leg(...)`: before a route leg, "can I walk this leg and then home
    with ARRIVE_MIN left?" (decide_before_leg).
  * `walking(...)`: every few seconds while walking, "is home still
    affordable?" with the hysteresis (decide_while_walking).
  * `note_used(predicted)`: the part's correction, used / predicted once
    K_MIN_USED_PCT points have gone (correction_k). It only ever grows the
    estimate.

A profile less cautious than the bounds (profile_is_cautious_enough) is
ignored for DEFAULT_PROFILE. Pure: no I/O; the clock is injected.
"""
from __future__ import annotations

import time
from collections import deque
from typing import Callable, Deque, Optional, Tuple

from clock import utc_now
from shared.schemas.energy import (
    DEFAULT_PROFILE,
    PCT_WINDOW_S,
    BatteryEstimate,
    BatteryReturnSettings,
    EnergyProfile,
    PathSource,
    correction_k,
    decide_before_leg,
    decide_while_walking,
    decision_pct,
    path_cost_pct,
    profile_is_cautious_enough,
    returns_at_pct,
)


def _iso_now() -> str:
    return utc_now().isoformat()


class BatteryWatch:
    def __init__(
        self,
        profile: Optional[EnergyProfile],
        settings: BatteryReturnSettings,
        clock: Callable[[], float] = time.monotonic,
        clock_iso: Callable[[], str] = _iso_now,
    ) -> None:
        self.profile = profile if profile is not None and profile_is_cautious_enough(profile) else DEFAULT_PROFILE
        self.settings = settings
        self._clock = clock
        self._clock_iso = clock_iso
        self._samples: Deque[Tuple[float, float, bool]] = deque()
        self._first: Optional[float] = None
        self._k = 1.0

    @property
    def k(self) -> float:
        return self._k

    # -- readings ---------------------------------------------------------------
    def record(self, pct: Optional[float], upright: bool) -> None:
        """One battery reading. None (unknown) is not a reading."""
        if pct is None:
            return
        now = self._clock()
        self._samples.append((now, float(pct), bool(upright)))
        if self._first is None:
            self._first = float(pct)
        while self._samples and self._samples[0][0] < now - PCT_WINDOW_S:
            self._samples.popleft()

    def pct(self) -> Optional[float]:
        """The reading a decision uses (decision_pct), or None."""
        return decision_pct(self._samples, self._clock())

    def note_used(self, predicted_pct: float) -> None:
        """The part's correction: `predicted_pct` is what the estimate said
        the part so far would cost; used = the part's first reading - pct()."""
        now = self.pct()
        if self._first is None or now is None:
            return
        self._k = correction_k(self._first - now, predicted_pct)

    # -- the estimate -----------------------------------------------------------
    def cost(self, length_m: float, action_s: float = 0.0) -> float:
        """A path's cost in percent, `k` applied, without the margin."""
        return path_cost_pct(self.profile, max(0.0, length_m), action_s=max(0.0, action_s), k=self._k)

    def before_leg(self, next_leg_m: Optional[float], action_s: float, home_after_leg_m: Optional[float],
                   source: PathSource) -> BatteryEstimate:
        """Before a leg: `next_leg_m` to walk it, `action_s` of its waypoint's
        actions, then `home_after_leg_m` from its end to home (`source` says
        where that length came from; None: no path home)."""
        pct = self.pct()
        s = self.settings
        next_cost = self.cost(next_leg_m, action_s) if next_leg_m is not None else None
        if home_after_leg_m is None:
            return self._estimate(pct, None, next_cost, None, None, "none", "unknown")
        home_cost = self.cost(home_after_leg_m)
        decision = decide_before_leg(pct, next_cost, home_cost, arrive_min_pct=s.arrive_min_pct,
                                     margin=s.margin)
        need = home_cost + (next_cost or 0.0)
        return self._estimate(pct, home_cost, next_cost,
                              returns_at_pct(need, arrive_min_pct=s.arrive_min_pct, margin=s.margin),
                              home_after_leg_m, source, decision)

    def walking(self, home_m: Optional[float], source: PathSource) -> BatteryEstimate:
        """While walking: `home_m` from here to home (None: no path home)."""
        pct = self.pct()
        s = self.settings
        if home_m is None:
            return self._estimate(pct, None, None, None, None, "none", "unknown")
        home_cost = self.cost(home_m)
        decision = decide_while_walking(pct, home_cost, arrive_min_pct=s.arrive_min_pct, margin=s.margin)
        return self._estimate(pct, home_cost, None,
                              returns_at_pct(home_cost, arrive_min_pct=s.arrive_min_pct, margin=s.margin),
                              home_m, source, decision)

    def _estimate(self, pct, home_cost, next_cost, returns_at, path_m, source, decision) -> BatteryEstimate:
        return BatteryEstimate(
            pct=pct, home_cost_pct=home_cost, next_leg_cost_pct=next_cost, returns_at_pct=returns_at,
            path_home_m=path_m, path_source=source, decision=decision, k=self._k, at=self._clock_iso())


__all__ = ["BatteryWatch"]
