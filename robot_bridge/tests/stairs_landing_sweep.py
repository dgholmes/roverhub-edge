"""The smallest landing per mode, per where level is confirmed (2026-12-12).

For each STAIRS_LEVEL_AT_M in 0.45-0.75 m the simulator's TRUTH is set to
match (World.straddle_m = level_at - LEVEL_CREEP_M: pitch reads out of level
until the centre is that far past the flight, and the 0.5 s hold adds the
creep), and every mode walks switchbacks and L landings of growing depth,
both ways. The first depth that walks is the minimum; the one below it must
be refused at the ENTRY (nothing on a step) with the reason.

    python tests/stairs_landing_sweep.py [--level 0.45,0.6] [--csv out.csv] [--jobs 4]

(from robot_bridge/, with PYTHONPATH carrying shared/). A few minutes with
four jobs; test_stairs_sim.py runs the same walks at a few points.
"""
from __future__ import annotations

import argparse
import asyncio
import csv
import os
import sys
from concurrent.futures import ProcessPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))

MODES = ("hybrid", "controller", "nav2")
CASES = ("switchback-up", "switchback-down", "L-up", "L-down")
DEPTHS = tuple(round(0.85 + 0.05 * k, 2) for k in range(13))       # 0.85 .. 1.45


def make_config(**overrides):
    from config import BridgeConfig
    base = dict(robot_ip="192.168.5.2:50051", cloud_mqtt_url="mqtt://localhost:1883", bridge_id="bridge-dev-01",
                site_id="site-dev", robot_id="robot-dev-01", telemetry_poll_hz=10, heartbeat_interval_s=5.0,
                safety_max_speed_ratio=80, safety_min_battery_pct=15.0, stale_telemetry_threshold_s=3.0,
                cmd_timeout_s=10.0)
    base.update(overrides)
    return BridgeConfig(**base)


def well_for(case: str, depth: float):
    import stairs_sim as S
    if case.startswith("switchback"):
        return S.switchback(depth)
    if case == "L-up":
        return S.l_landing(depth)                  # the depth ahead coming up is the landing's size
    return S.l_landing(depth, across=depth)        # coming down it is its width: a square L


async def walk_once(mode: str, case: str, depth: float, level_at: float, straddle: float | None,
                    limit_s: float = 900.0) -> dict:
    """One walk: {"outcome": walks | refused | held | error, "detail", "past"}.
    `past`: how far past the edge the body's centre stood when it held."""
    import stairs_sim as S
    down = case.endswith("down")
    well = well_for(case, depth)
    if down:
        sim = S.Sim(make_config, mode, start=S.top_of_flight_two(well=well), level=well.levels[2], floor=S.UPPER,
                    well=well, level_at_m=level_at, straddle_m=straddle)
        plan = S.plan_down(well=well)
    else:
        sim = S.Sim(make_config, mode, start=S.foot_of_flight_one(well=well), well=well, level_at_m=level_at,
                    straddle_m=straddle)
        plan = S.plan_up(well=well)
    task = sim.start(plan)
    w = sim.world
    while not task.done() and "stairs_help" not in sim.voice.said and w.t < limit_s:
        await asyncio.sleep(0)
    out = {"turned_on_flight": len(w.turned_on_flight), "collisions": len(w.collisions),
           "cut_on_flight": sum(1 for s in sim.adapter.states_on_flight if s in S.FORBIDDEN_ON_FLIGHT),
           "min_wall_clear": None if w.min_wall_clear == float("inf") else round(w.min_wall_clear, 3),
           # the body's front to the landing's far side at the furthest walk-on (true depth)
           "front_clear": None if w.max_past_onto_landing is None
           else round(depth - w.max_past_onto_landing - S.HALF_BODY, 3)}
    if not task.done():
        past = w.past_exit()
        out.update(outcome="held" if "stairs_help" in sim.voice.said else "timeout",
                   detail=str(getattr(sim.walk_obj, "finishing_reason", "") or ""),
                   past=None if past is None else round(past, 3), on_flight=w.on_flight())
        sim.stopped = True
        await sim.sender.stop_all_motion("Stop mission")
        for _ in range(20000):
            if task.done():
                break
            await asyncio.sleep(0)
        if not task.done():
            task.cancel()
        else:
            out["detail"] = out["detail"] or str(task.exception())
        return out
    err = task.exception()
    if err is None:
        # A walk counts only with nothing unsafe on the way.
        safe = not (out["turned_on_flight"] or out["collisions"] or out["cut_on_flight"])
        out.update(outcome="walks" if safe else "unsafe", detail="" if safe else f"{w.collisions[:3]}")
    elif not w.was_on_flight and "alignment refused" in str(err):
        out.update(outcome="refused", detail=str(err))
    else:
        out.update(outcome="error", detail=str(err), on_flight=w.on_flight(), was_on_flight=w.was_on_flight)
    return out


def _job(args):
    import logging
    logging.disable(logging.CRITICAL)
    mode, case, depth, level_at, straddle = args
    res = asyncio.run(walk_once(mode, case, depth, level_at, straddle))
    return (mode, case, depth, level_at, straddle, res)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--level", default="0.45,0.5,0.55,0.6,0.65,0.7,0.75")
    ap.add_argument("--csv")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--modes", default=",".join(MODES))
    ap.add_argument("--cases", default=",".join(CASES))
    ap.add_argument("--truth-offset", type=float, default=0.0,
                    help="truth level point = config + this (a mismatch: > 0 is level later than assumed)")
    a = ap.parse_args(argv)
    import stairs_sim as S
    levels = [float(x) for x in a.level.split(",")]
    jobs = []
    for lv in levels:
        truth = lv + a.truth_offset
        straddle = max(0.0, truth - S.LEVEL_CREEP_M)
        for mode in a.modes.split(","):
            for case in a.cases.split(","):
                for d in DEPTHS:
                    jobs.append((mode, case, d, lv, straddle))
    rows = []
    with ProcessPoolExecutor(max_workers=a.jobs) as pool:
        for r in pool.map(_job, jobs):
            rows.append(r)
            mode, case, d, lv, _st, res = r
            print(f"L={lv:.2f} {mode:10s} {case:16s} {d:.2f} -> {res['outcome']:8s} "
                  f"{(res.get('detail') or '')[:110]}", flush=True)
    # The table: the smallest depth that walks, and what the one below did.
    print("\nminimum landing that walks (free depth ahead, m); below it:")
    table = {}
    for lv in levels:
        for mode in a.modes.split(","):
            for case in a.cases.split(","):
                res = {d: r[5] for r in rows if r[0] == mode and r[1] == case and r[3] == lv for d in [r[2]]}
                walks = [d for d in DEPTHS if res[d]["outcome"] == "walks"]
                lo = min(walks) if walks else None
                below = res.get(round(lo - 0.05, 2)) if lo is not None else None
                table[(lv, mode, case)] = (lo, below["outcome"] if below else "-")
                bad = [d for d in DEPTHS if res[d]["turned_on_flight"] or res[d]["collisions"] or res[d]["cut_on_flight"]]
                print(f"  L={lv:.2f} {mode:10s} {case:16s} min {lo}  below: {table[(lv, mode, case)][1]}"
                      + (f"  UNSAFE at {bad}" if bad else ""))
    if a.csv:
        with open(a.csv, "w", newline="", encoding="utf-8") as f:
            wr = csv.writer(f)
            wr.writerow(["level_at_m", "truth_straddle_m", "mode", "case", "depth_m", "outcome", "past_m",
                         "turned_on_flight", "collisions", "cut_on_flight", "detail"])
            for mode, case, d, lv, st, res in rows:
                wr.writerow([lv, round(st, 3), mode, case, d, res["outcome"], res.get("past"),
                             res["turned_on_flight"], res["collisions"], res["cut_on_flight"],
                             (res.get("detail") or "")[:300]])
    return 0


if __name__ == "__main__":
    sys.exit(main())
