"""walk_report.py on lines copied from rover-jetson's nav.log, 2026-11-19."""
import subprocess
import sys
from pathlib import Path

from nav_stack.walk_report import parse_walks

LOG = """\
[amcl-7] [INFO] [1795058388.000000000] [amcl]: Setting pose
[bt_navigator-14] [INFO] [1795059107.210466042] [bt_navigator]: Begin navigating from current location (1.23, -0.07) to (4.17, -5.03)
[bt_navigator-14] [WARN] [1795059107.233213541] [BehaviorTreeEngine]: Behavior Tree tick rate 100.00 was exceeded!
[planner_server-12] [WARN] [1795059107.241715068] [planner_server]: GridBased: failed to create plan with tolerance 0.25.
[controller_server-10] [ERROR] [1795059107.600724904] [controller_server]: RegulatedPurePursuitController detected collision ahead!
[controller_server-10] [WARN] [1795059107.601090516] [controller_server]: [follow_path] [ActionServer] Aborting handle.
[controller_server-10] [INFO] [1795059108.648760810] [controller_server]: Passing new path to controller.
[controller_server-10] [INFO] [1795059108.700922547] [local_costmap.local_costmap]: Received request to clear entirely the local_costmap
[behavior_server-13] [INFO] [1795059111.212590876] [behavior_server]: Running spin
[behavior_server-13] [WARN] [1795059111.614421707] [behavior_server]: Collision Ahead - Exiting Spin
[behavior_server-13] [INFO] [1795059111.700000000] [behavior_server]: Running wait
[bt_navigator-14] [WARN] [1795059132.861348999] [bt_navigator]: [navigate_to_pose] [ActionServer] Aborting handle.
[controller_server-10] [INFO] [1795059140.000000000] [controller_server]: Passing new path to controller.
[bt_navigator-14] [INFO] [1795059343.198279871] [bt_navigator]: Begin navigating from current location (2.47, -2.13) to (4.59, -6.00)
[controller_server-10] [INFO] [1795059344.000000000] [controller_server]: Passing new path to controller.
[controller_server-10] [INFO] [1795059345.000000000] [controller_server]: Passing new path to controller.
[bt_navigator-14] [INFO] [1795059379.082644338] [bt_navigator]: Goal succeeded
[bt_navigator-14] [INFO] [1795059398.385847449] [bt_navigator]: Begin navigating from current location (4.62, -5.88) to (1.41, -0.35)
[bt_navigator-14] [INFO] [1795059400.000000000] [bt_navigator]: Begin navigating from current location (4.60, -5.80) to (1.41, -0.35)
[bt_navigator-14] [INFO] [1795059414.813390036] [bt_navigator]: Goal canceled
"""


def test_each_walk_is_counted_until_its_outcome():
    first, second, third, fourth = parse_walks(LOG.splitlines())
    assert first.start == (1.23, -0.07) and first.goal == (4.17, -5.03)
    assert first.outcome == "aborted"
    assert round(first.duration_s, 1) == 25.7
    assert (first.controller_aborts, first.collision_ahead, first.plan_failures) == (1, 1, 1)
    assert (first.new_paths, first.clears, first.tick_overruns) == (1, 1, 1)
    assert (first.spins, first.spins_blocked, first.waits) == (1, 1, 1)
    # The new path logged after the abort belongs to no walk.
    assert second.new_paths == 2 and second.outcome == "succeeded"
    assert third.outcome == "replaced"      # a new goal before any outcome
    assert fourth.outcome == "canceled"


def test_a_log_with_no_walk_reads_none():
    assert parse_walks(["[amcl-7] [INFO] [1795058388.0] [amcl]: Setting pose"]) == []


def test_a_walk_still_running_is_open():
    (walk,) = parse_walks(LOG.splitlines()[1:5])
    assert walk.end_t is None and walk.outcome.startswith("running")
    assert walk.duration_s > 0


def test_the_script_runs_by_path(tmp_path):
    log = tmp_path / "nav.log"
    log.write_text(LOG, encoding="utf-8")
    script = Path(__file__).resolve().parents[1] / "nav_stack" / "walk_report.py"
    assert "from nav_stack" not in script.read_text(encoding="utf-8")
    r = subprocess.run([sys.executable, "-I", str(script), str(log), "--last", "2"],
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    rows = r.stdout.strip().splitlines()
    assert len(rows) == 2 and "canceled" in rows[-1]


def test_a_new_path_replacing_the_old_one_is_not_an_abort():
    # 2026-11-19 afternoon: Humble logs "Aborting handle" on every hand-over to
    # a new path; counted as aborts they read 23 and 34 where the robot really
    # stopped 4 and 7 times.
    log = """\
[bt_navigator-14] [INFO] [1795067269.98] [bt_navigator]: Begin navigating from current location (1.31, -0.45) to (4.29, -5.26)
[controller_server-10] [WARN] [1795067271.09] [controller_server]: [follow_path] [ActionServer] Aborting handle.
[controller_server-10] [INFO] [1795067271.14] [controller_server]: Passing new path to controller.
[controller_server-10] [WARN] [1795067272.14] [controller_server]: [follow_path] [ActionServer] Aborting handle.
[controller_server-10] [INFO] [1795067272.14] [controller_server]: Passing new path to controller.
[controller_server-10] [ERROR] [1795067278.64] [controller_server]: RegulatedPurePursuitController detected collision ahead!
[controller_server-10] [WARN] [1795067278.64] [controller_server]: [follow_path] [ActionServer] Aborting handle.
[controller_server-10] [INFO] [1795067278.66] [local_costmap.local_costmap]: Received request to clear entirely the local_costmap
[controller_server-10] [WARN] [1795067280.00] [controller_server]: [follow_path] [ActionServer] Aborting handle.
[controller_server-10] [WARN] [1795067280.10] [controller_server]: Control loop missed its desired rate of 10.0000Hz
[bt_navigator-14] [INFO] [1795067306.0] [bt_navigator]: Goal succeeded
"""
    (walk,) = parse_walks(log.splitlines())
    assert walk.new_paths == 2
    assert walk.collision_ahead == 1
    assert walk.controller_aborts == 2    # the collision, and the abort not followed by a new path
