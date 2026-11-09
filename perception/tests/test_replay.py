"""Smoke test for tools/replay.py with the real exported models (skipped without them)."""
import importlib.util
from pathlib import Path

import pytest

pytest.importorskip("cv2")
pytest.importorskip("onnxruntime")

ROOT = Path(__file__).resolve().parents[1]
MODELS = ROOT / "models"
NEEDED = ["dfine_s.onnx", "vitpose_plus_s.onnx"]


@pytest.mark.skipif(not all((MODELS / m).exists() for m in NEEDED), reason="models not exported")
def test_replay_writes_annotated_video(fixture_video, tmp_path, capsys):
    import cv2

    spec = importlib.util.spec_from_file_location("replay", ROOT / "tools" / "replay.py")
    replay = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(replay)

    out = tmp_path / "out.mp4"
    assert replay.main([str(fixture_video), "--out", str(out), "--max-seconds", "0.3"]) == 0
    cap = cv2.VideoCapture(str(out))
    assert cap.isOpened() and cap.read()[0]
    cap.release()
    assert "0 event(s)" in capsys.readouterr().out   # moving shapes are not people
