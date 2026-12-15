# 29 — Survey loop closure: one floor from a walk that came back

FAST-LIO2 has no loop closure. Over a long walk its path drifts, and when the
walk comes back through a place it already mapped, that place is drawn twice:
two floors, or one bent floor. On the 2026-12-15 COEX survey the floor height
drifted by metres across the hall. The backend's flatten
(`roverhub-backend` branch `feat/flatten-survey-floor`, `maps/survey_flatten.py`)
fixes drift only when the walk does not revisit places at different heights.
Where it does, the flatten refuses and points here.

`python -m survey_pipeline loop-close <survey>` takes the drift out of the
survey's path where the walk itself proves it, and redraws the map from the
recording along the corrected path. It is never the default:
`process <survey> --source loopclosed` uses its result only when you ask for
it by name.

Status (2026-12-15): **tested only on synthetic surveys**
(`survey_pipeline/tests/test_loop_closure.py`). It has not been run on a real
survey yet, so the thresholds below are first guesses.

## 1. What it does

1. **Base path.** It starts from the path `process` would use today
   (`sources.choose`): the rebuild's `/Odometry` when the rebuild kept up,
   otherwise the live one. A path that broke (`legs_check.find_break`) is
   refused, because loop closure cannot mend a runaway.
2. **Keyframes.** It keeps one pose for every 1 m walked or every 15° turned.
   Each keyframe holds the scans nearest it in time, deskewed per point (the
   vendored `survey_bag.scan_to_world`), voxelised at 0.2 m, in its own frame.
   This is one streaming pass over the bag. Over a few metres FAST-LIO2 is
   right; it is only wrong over a few hundred.
3. **Revisits.** A pair of keyframes is a revisit when they are at least
   15 m of walking apart and within 3 m of each other in levelled x,y.
   Height is ignored because height is what drifted. "Up" comes from the
   IMU at rest, as in `legs_check`. Each candidate's submaps (keyframe ±2) are
   registered with **small_gicp** GICP, coarse then fine. Two starting
   guesses are tried: the odometry's own, and the same with the height
   difference removed, so metres of drift still converge. A candidate counts
   as a loop only when all three hold:
   - the clouds overlap: at least 50 % of points lie within 0.25 m;
   - they fit: point-to-plane RMSE of 6 cm or less;
   - it moves height by 3 m or less. More than that is taken to be another
     floor, not drift.
4. **Pose graph.** It is solved with **GTSAM** (Levenberg–Marquardt).
   - FAST-LIO2's relative poses between consecutive keyframes are loose in
     height, roll and pitch (where it drifts) and tight in x, y and yaw (where
     it does not).
   - The loops are added on top.
   - Loops still off by more than 0.25 m or 2° after solving disagree with the
     rest. They are dropped one at a time, worst first, and the graph is solved
     again.
5. **Output.** Each of the 10 Hz poses takes its keyframes' correction,
   interpolated in time. The result is written as an `/Odometry` bag in
   **FAST-LIO2's raw frame**; the server still does the levelling. The map is
   redrawn from every scan along it, at 0.1 m voxels.

Files, in `<survey>/pipeline/loopclosed/`:

| File | What |
|---|---|
| `loopclosed.json` | The report. `used` is `"loopclosed"` or `null`, and `why` explains it. It also holds:<br>• `loops`: tried, accepted, rejected by reason, dropped as inconsistent;<br>• `loop_list`: per loop, when, overlap, RMSE, height moved;<br>• `residuals`: loop residuals before and after;<br>• `height_mismatch`: how far apart in height the same place was drawn, before and after;<br>• `correction`: how far the path moved;<br>• `base`: which path it started from. |
| `odometry/` | The corrected `/Odometry`, an MCAP bag with `metadata.yaml`. |
| `map.pcd` | The redrawn map: x y z float32, raw frame. |

**It refuses in these cases.** `used` is `null` and the map and odometry are
removed:
- the walk never came back;
- no revisit matched;
- the loops left disagree with each other;
- the base path broke.

`process --source loopclosed` then fails with that reason. It never falls
back quietly.

## 2. Why this approach

- **An established library for each hard part.** Registration is small_gicp
  (Koide's GICP, the one GLIM uses). The graph optimiser is GTSAM, the back end
  of LIO-SAM and FAST-LIO-SAM. Our code is the orchestration:
  - choosing keyframes and revisits;
  - the acceptance gates;
  - interpolating the correction;
  - redrawing the map.
- **Not FAST-LIO-SAM or GLIM run on the bag.** Both re-run the whole
  odometry. They need ROS 2 builds (GLIM also wants CUDA or a large CPU
  build) that are installed on no machine we have, so they would be a third
  SLAM stack to keep. Loop closure on top of FAST-LIO2's existing path keeps
  the map the operator already saw, and fixes only what a revisit proves.
- **Height ignored in the revisit search; floors kept apart by the gates.**
  Searching in 3-D would miss exactly the revisits that matter: the ones
  drawn metres apart. The 3 m cap and the overlap and RMSE gates stop a
  "revisit" on the floor above from being pulled down.
- **Leg odometry is not used yet.** `/foot_odom/data` could add a
  height-between-keyframes constraint, which would help on stretches walked
  only once. But its z has never been checked on a real walk (bagkit's is a
  constant), so it is left out rather than trusted blind. It is the natural
  next step: a 1-D factor on `up · (t_j − t_i)` for each consecutive keyframe
  pair. Do this once one real survey shows the legs' height holds over minutes.

## 3. Where to run it: a laptop or server, not the robot

The robot has no small_gicp or GTSAM. Nothing is pip-installed on an edge
device by hand, and the bridge never imports them. The Jetson's own wheels
are also doubtful. PyPI has small_gicp 1.0.1 for aarch64 / Python 3.10
(manylinux_2_28). GTSAM there is only **4.3a1, an alpha**. Neither has been
tried on the device. The COEX bag is about 13 GB, and the Jetson has been
killed by memory before. So run it on a laptop or server, with a copy of the
survey folder:

```bash
# once, on the laptop (from a roverhub-edge checkout)
python3 -m venv ~/venvs/loopclose
~/venvs/loopclose/bin/pip install -r survey_pipeline/requirements-loopclose.txt

# the survey: bag/ and map.pcd, and pipeline/rebuild/ if the rebuild kept up
rsync -a rover@<jetson>:~/surveys/<id>/ ~/surveys/<id>/ --exclude pipeline/replay

cd roverhub-edge
~/venvs/loopclose/bin/python -m survey_pipeline loop-close ~/surveys/<id>
#   --min-gap 15 --radius 3 --keyframe 1 --max-height-change 3
#   --min-overlap 0.5 --max-rmse 0.06                            (the defaults)
#   --fresh to redo it; exit 1 with "FAILED: <why>" when it refuses
```

Then either:

- **Process on the laptop.** It needs the cloud address and device key in the
  environment, as on the robot:
  `python -m survey_pipeline process ~/surveys/<id> --source loopclosed`.
- **Copy back and process on the robot.** Copy `pipeline/loopclosed/` to the
  same place on the robot and run the same `process` there. Processing needs
  only numpy, which the bridge's venv has.

**Time and memory are estimates, not measurements on a real bag.** On an
Apple-silicon laptop (2026-12-15), a synthetic 327 MB bag ran in 17 s with
a peak RSS of 560 MB. That bag held 1,200 scans of 20k rays, four laps with
63 loops closed: about 19 MB/s for both passes over the bag, registration
included. Scaled to the 13 GB COEX bag that is roughly 12–15 minutes. Memory is driven by three things:

- the keyframe clouds: about 1 keyframe per metre, float32, 0.2 m voxels;
- the redrawn map, at 0.1 m voxels;
- `np.unique` while merging (in 4-million-point flushes).

A keyframe's raw points are voxelised every million points, so a long standstill
stays bounded, and at most 64 registration submaps are cached. For a
hall-sized survey, expect 1–3 GB; this is a guess from those bounds, not a
measurement. Use `--keyframe 2` if memory is tight.

## 4. Limits

- **Only what was revisited is fixed.** A stretch walked once keeps a share
  of the drift; the graph spreads it along the odometry edges. Its grazing
  floor returns, which reach 20 m and more, can still land on a corrected
  floor nearby. The synthetic test shows exactly this at the far end of an
  out-and-back walk.
- **Steady drift is harder than the tests' main case.** When FAST-LIO2 drifts
  steeply all along the walk, each keyframe's own submap is smeared by the
  drift inside it. On the synthetic room, 2 m of rise over a 20 m walk
  (0.1 m per metre) closed only 2 of 10 revisits: point-to-plane RMSE sat at
  0.06–0.073 m against the 0.06 m gate, and 0.15–0.26 m of error was left
  in the path. Real drift is far gentler, about 0.002–0.005 m per metre over
  a long walk, so submaps should be crisp. If `loop_list` shows many
  revisits rejected as "do not fit closely" with RMSE just over the gate,
  try `--max-rmse 0.08`. The test with metres of drift puts the drift where
  the robot is away; only the moderate-drift test checks the written
  `map.pcd` itself for one floor.
- **Height drift versus pitch drift.** A loop says the two ends of a stretch
  are at one height. It does not say whether the stretch rose steadily or
  tilted. The graph picks the least-squares mix.
- **Corridors.** A long featureless corridor can make GICP slide along it.
  The gates check fit, not degeneracy. A revisit that slid looks like a good
  fit. If one gets through it should show as a large residual and be dropped,
  but this is untested.
- **The thresholds are synthetic-tuned.** Real Mid-360 noise, people walking
  through, and glass will move the overlap and RMSE figures. Read
  `loop_list` on the first real run before trusting the defaults.
- **The replay is not updated.** The survey replay still shows the live (or
  rebuilt) take, not the loop-closed path.
- **The 3 m height gate cuts both ways.** A revisit that drifted more than
  3 m is refused as "another floor": raise `--max-height-change` for it. A
  real floor above, 3 m or less away at the same x,y, could be merged with
  this one; the height-flattened starting guess makes that easier. In a
  building with low storeys, set `--max-height-change` below the storey
  height, and check `loop_list`'s `height_moved_m`.

## Checks

- `~/venvs/loopclose/bin/python -m pytest survey_pipeline/tests/test_loop_closure.py`
  runs all of it.
- In the bridge's venv (and CI), the end-to-end tests are skipped and the
  numpy-only ones run.
- After a real run, compare `height_mismatch.before_max_m` with
  `after_max_m`. The first is how far apart the same place was drawn; the
  second should be centimetres. Then open the map in the console and look
  at the floor where the walk crossed itself.
