# planner_replay

Plans the same starts and goals with NavFn (today's planner) and Smac State
Lattice, on a saved map, in a private ROS stack (`ROS_DOMAIN_ID=77`,
localhost only) that never touches the live Nav2. Run it on the device:

    python3 replay.py --map <map.yaml> --cases office_2026-12-07.json \
        --nav2-quad ~/roverhub/roverhub-edge/nav_stack/config/nav2_quad.yaml --out out1

It writes `results.json` and `results.md`: per case and planner, success,
plan time, length, share of the path within 0.3 m of an obstacle, minimum
clearance, footprint hits, in-place turns and sharp corners. `--near N` adds
starts sampled close to walls.

The planning grid is the static map (unknown counted as occupied), not the
live costmap, so furniture that only the lidar sees is missing. Near-obstacle
share is only comparable on a live costmap capture.

## Result, office, 2026-12-07 (rover-jetson): no-go

| | NavFn | Lattice |
|---|---|---|
| Mission legs and real stuck poses (12) | 12 | 12 |
| Starts < 0.21 m from a wall (8) | 7 | 1 |
| Starts 0.21–0.29 m, body clear (9) | 9 | 7 |
| Starts ≥ 0.29 m, body clear (27) | 27 | 26 |
| Plan time, max / median | 7 ms / — | 99 ms / 8 ms |
| In-place turns on the 12 real cases | 0 | 6 |

Lattice refuses starts NavFn plans, including ones where the body touches
nothing. The spike's rule was to stop there rather than shrink the footprint
or the inflation.
