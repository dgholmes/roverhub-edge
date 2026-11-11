"""nav.launch.py refuses to start on a tf2 that can deadlock the costmaps.

tf2 0.25.23 (Humble) takes two mutexes in opposite orders on the TF listener
thread and on the thread that adds a scan to a tf2_ros::MessageFilter. On
2026-11-11 that froze rover-jetson's local costmap TF 1.4 s after activation:
its last odom -> base_link stayed stamped 1794386917.08 for the rest of the run,
map -> odom (first published at 1794387089) never arrived, and every FollowPath
failed '"map" passed to lookupTransform argument target_frame does not exist'.
Fixed in 0.25.24 (ros2/geometry2 #982 / #990).

The rule is a pure function in nav_stack/launch_checks.py and is executed here;
that the launch file calls it before any node is read from its syntax tree
(launch_ros is not installed here), as test_planning_map.py does.
"""
import ast
import sys
from pathlib import Path

import pytest

NAV_STACK = Path(__file__).resolve().parents[1]
LAUNCH = NAV_STACK / "launch" / "nav.launch.py"

sys.path.insert(0, str(NAV_STACK))

from nav_stack.launch_checks import tf2_deadlock_problem, tf2_version  # noqa: E402


def _package_xml(version: str) -> str:
    return (
        '<?xml version="1.0"?>\n<package format="3">\n  <name>tf2</name>\n'
        f"  <version>{version}</version>\n</package>\n"
    )


@pytest.mark.parametrize("version", ["0.25.23", "0.25.0", "0.25.9"])
def test_humble_tf2_below_the_fix_is_refused(version):
    problem = tf2_deadlock_problem(_package_xml(version))
    assert problem is not None
    assert version in problem
    assert "sudo apt install --only-upgrade ros-humble-tf2" in problem


@pytest.mark.parametrize("version", ["0.25.24", "0.25.30", "0.46.5"])
def test_fixed_or_other_release_lines_pass(version):
    assert tf2_deadlock_problem(_package_xml(version)) is None


def test_an_unreadable_version_does_not_block_the_launch():
    assert tf2_version("<package><name>tf2</name></package>") is None
    assert tf2_deadlock_problem("<package><name>tf2</name></package>") is None


def test_version_is_compared_as_numbers_not_text():
    # "0.25.3" < "0.25.24" as numbers, > as text.
    assert tf2_version(_package_xml("0.25.3")) == (0, 25, 3)
    assert tf2_deadlock_problem(_package_xml("0.25.3")) is not None


def _opaque_functions_in_order():
    tree = ast.parse(LAUNCH.read_text(encoding="utf-8"))
    names = []
    for node in ast.walk(tree):
        if (isinstance(node, ast.Call) and getattr(node.func, "id", None) == "OpaqueFunction"):
            for kw in node.keywords:
                if kw.arg == "function" and isinstance(kw.value, ast.Name):
                    names.append((node.lineno, kw.value.id))
    return [n for _, n in sorted(names)]


def _first_node_line():
    tree = ast.parse(LAUNCH.read_text(encoding="utf-8"))
    return min(n.lineno for n in ast.walk(tree)
               if isinstance(n, ast.Call) and getattr(n.func, "id", None) == "Node")


def test_the_launch_runs_the_check_before_any_node():
    assert "_refuse_deadlocking_tf2" in _opaque_functions_in_order()
    tree = ast.parse(LAUNCH.read_text(encoding="utf-8"))
    check_line = next(
        n.lineno for n in ast.walk(tree)
        if isinstance(n, ast.Call) and getattr(n.func, "id", None) == "OpaqueFunction"
        and any(kw.arg == "function" and getattr(kw.value, "id", None) == "_refuse_deadlocking_tf2"
                for kw in n.keywords))
    assert check_line < _first_node_line()


def test_the_launch_check_calls_the_tested_rule_on_tf2s_package_xml():
    tree = ast.parse(LAUNCH.read_text(encoding="utf-8"))
    fn = next(n for n in ast.walk(tree)
              if isinstance(n, ast.FunctionDef) and n.name == "_refuse_deadlocking_tf2")
    src = ast.unparse(fn)
    assert "tf2_deadlock_problem" in src
    assert "get_package_share_directory('tf2')" in src
    assert "package.xml" in src
    assert any(isinstance(n, ast.Raise) for n in ast.walk(fn))
