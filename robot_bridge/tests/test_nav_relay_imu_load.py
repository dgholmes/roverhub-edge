"""The lidar's 200 Hz IMU stays off the relay's main executor.

rclpy rebuilds its wait set from every entity on an executor for each message,
so one 200 Hz topic beside the relay's ~50 other entities cost over a third of
a Jetson core with the robot parked (measured 2026-12-22). rclpy is not
installed where these tests run, so main() is read as source.
"""
import ast
from pathlib import Path

RELAY = Path(__file__).resolve().parent.parent / "nav_relay_process.py"


def _main() -> ast.FunctionDef:
    tree = ast.parse(RELAY.read_text(encoding="utf-8"))
    return next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "main")


def _calls(owner: str, method: str) -> list[str]:
    return [ast.unparse(c) for c in ast.walk(_main())
            if isinstance(c, ast.Call) and isinstance(c.func, ast.Attribute)
            and c.func.attr == method and ast.unparse(c.func.value) == owner]


def test_every_imu_subscription_is_on_the_imu_node_and_nothing_else_is():
    on_main = _calls("node", "create_subscription")
    on_imu = _calls("imu_node", "create_subscription")
    assert on_main and not [c for c in on_main if "IMU_TOPIC" in c]
    assert len(on_imu) == 2 and all("IMU_TOPIC" in c for c in on_imu)
    # A timer or client here would put back the cost this node exists to avoid.
    assert not _calls("imu_node", "create_timer") and not _calls("imu_node", "create_client")


def test_the_imu_node_carries_no_entities_of_its_own():
    [made] = [ast.unparse(n.value) for n in ast.walk(_main())
              if isinstance(n, ast.Assign) and ast.unparse(n.targets[0]) == "imu_node"]
    assert "enable_rosout=False" in made and "start_parameter_services=False" in made


def test_the_imu_executor_is_spun_and_closed():
    assert _calls("imu_executor", "add_node") == ["imu_executor.add_node(imu_node)"]
    assert any("target=imu_executor.spin" in c for c in _calls("threading", "Thread"))
    assert _calls("imu_executor", "shutdown") and _calls("imu_node", "destroy_node")
