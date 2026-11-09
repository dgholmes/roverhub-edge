"""perception never touches the robot: no bridge, no SDK (plan Global Constraints)."""
import ast
from pathlib import Path

FORBIDDEN = ("robot_bridge", "dobot_quad", "dobot_quad_sdk", "dds_middleware_python")
ROOT = Path(__file__).resolve().parents[1]


def _imports(tree: ast.AST):
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for a in node.names:
                yield a.name
        elif isinstance(node, ast.ImportFrom) and node.module and node.level == 0:
            yield node.module


def test_isolation():
    files = list(ROOT.rglob("*.py"))
    assert len(files) > 3
    bad = []
    for f in files:
        for mod in _imports(ast.parse(f.read_text(encoding="utf-8"), str(f))):
            if mod.split(".")[0] in FORBIDDEN:
                bad.append(f"{f.relative_to(ROOT)}: {mod}")
    assert not bad, bad
