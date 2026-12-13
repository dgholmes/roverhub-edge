from pathlib import Path

import numpy as np
import pytest

from runtime import OnnxModel, select_providers


def test_select_providers_prefers_trt(tmp_path):
    got = select_providers(
        ["CPUExecutionProvider", "CUDAExecutionProvider", "TensorrtExecutionProvider"],
        str(tmp_path),
    )
    assert [p if isinstance(p, str) else p[0] for p in got] == [
        "TensorrtExecutionProvider", "CUDAExecutionProvider", "CPUExecutionProvider",
    ]
    name, opts = got[0]
    assert opts["trt_fp16_enable"] is True
    assert opts["trt_engine_cache_enable"] is True
    assert opts["trt_engine_cache_path"] == str(tmp_path)


def test_select_providers_cpu_only(tmp_path):
    assert select_providers(["AzureExecutionProvider", "CPUExecutionProvider"], str(tmp_path)) == [
        "CPUExecutionProvider",
    ]


def test_onnx_model_runs_identity(tmp_path):
    onnx = pytest.importorskip("onnx")
    pytest.importorskip("onnxruntime")
    from onnx import TensorProto, helper

    graph = helper.make_graph(
        [helper.make_node("Identity", ["x"], ["y"])], "identity",
        [helper.make_tensor_value_info("x", TensorProto.FLOAT, [1, 3])],
        [helper.make_tensor_value_info("y", TensorProto.FLOAT, [1, 3])],
    )
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid("", 17)])
    model.ir_version = 8
    path = tmp_path / "identity.onnx"
    onnx.save(model, str(path))

    m = OnnxModel(str(path), str(tmp_path / "cache"))
    x = np.array([[1.0, 2.0, 3.0]], np.float32)
    out = m.run({m.input_name: x})
    assert m.input_name == "x"
    assert m.provider == "CPUExecutionProvider"
    np.testing.assert_array_equal(out["y"], x)


# --- TensorRT engines are built by a one-off command, never by the service ------

from runtime import engines_missing, mark_engine_ready  # noqa: E402

TRT = ["TensorrtExecutionProvider", "CUDAExecutionProvider", "CPUExecutionProvider"]
VERSIONS = {"onnxruntime": "1.20.0", "tensorrt": "10.3.0"}
PROFILE = ("pixel_values", (1, 3, 256, 192), (2, 3, 256, 192), (4, 3, 256, 192))


def _models(tmp_path):
    det, pose = tmp_path / "det.onnx", tmp_path / "pose.onnx"
    det.write_bytes(b"detector-v1")
    pose.write_bytes(b"pose-v1")
    return [(str(det), None), (str(pose), PROFILE)]


def _cache(tmp_path):
    cache = tmp_path / "trt_cache"
    cache.mkdir(exist_ok=True)
    (cache / "TensorrtExecutionProvider_TRTKernel_graph_main_1_0_0_sm87.engine").write_bytes(b"e")
    return str(cache)


def test_no_tensorrt_means_nothing_to_build(tmp_path):
    assert engines_missing(_models(tmp_path), str(tmp_path / "c"), available=["CPUExecutionProvider"],
                           versions=VERSIONS) == []


def test_unbuilt_engines_are_reported_by_model(tmp_path):
    models = _models(tmp_path)
    missing = engines_missing(models, _cache(tmp_path), available=TRT, versions=VERSIONS)
    assert missing == [models[0][0], models[1][0]]


def test_marked_engines_are_ready(tmp_path):
    models, cache = _models(tmp_path), _cache(tmp_path)
    for path, profile in models:
        mark_engine_ready(path, cache, profile, versions=VERSIONS)
    assert engines_missing(models, cache, available=TRT, versions=VERSIONS) == []


def test_a_changed_model_or_runtime_needs_a_rebuild(tmp_path):
    models, cache = _models(tmp_path), _cache(tmp_path)
    for path, profile in models:
        mark_engine_ready(path, cache, profile, versions=VERSIONS)
    (tmp_path / "det.onnx").write_bytes(b"detector-v2")
    assert engines_missing(models, cache, available=TRT, versions=VERSIONS) == [models[0][0]]
    newer = {**VERSIONS, "tensorrt": "10.4.0"}
    assert len(engines_missing(models, cache, available=TRT, versions=newer)) == 2


def test_markers_without_any_engine_file_are_not_trusted(tmp_path):
    models, cache = _models(tmp_path), _cache(tmp_path)
    for path, profile in models:
        mark_engine_ready(path, cache, profile, versions=VERSIONS)
    for f in Path(cache).glob("*.engine"):
        f.unlink()
    assert len(engines_missing(models, cache, available=TRT, versions=VERSIONS)) == 2


def test_service_refuses_to_build_and_says_what_to_run(tmp_path, monkeypatch, caplog):
    import main
    import runtime

    det, pose = tmp_path / "dfine_s.onnx", tmp_path / "vitpose_plus_s.onnx"
    det.write_bytes(b"d")
    pose.write_bytes(b"p")
    built = []
    monkeypatch.setattr(runtime, "_available_providers", lambda: TRT)
    monkeypatch.setattr(runtime, "_versions", lambda: VERSIONS)
    monkeypatch.setattr(runtime, "OnnxModel", lambda *a, **k: built.append(a))
    env = {"CLOUD_MQTT_URL": "mqtt://h:1884", "SITE_ID": "s", "ROBOT_ID": "r",
           "PERCEPTION_MODELS_DIR": str(tmp_path), "PERCEPTION_SPOOL_DIR": str(tmp_path / "spool")}
    from config import PerceptionConfig
    with caplog.at_level("ERROR"):
        code = main.start(PerceptionConfig.from_env(env))
    assert code == main.ENGINES_NOT_BUILT_EXIT == 78
    assert built == []                         # no session was created, so nothing was built
    text = caplog.text
    assert "dfine_s.onnx" in text and "vitpose_plus_s.onnx" in text
    assert "start_perception.sh --build-engines" in text


def _check_env(tmp_path, cache):
    return {"CLOUD_MQTT_URL": "mqtt://h:1884", "SITE_ID": "s", "ROBOT_ID": "r",
            "PERCEPTION_MODELS_DIR": str(tmp_path), "PERCEPTION_TRT_CACHE_DIR": cache,
            "PERCEPTION_SPOOL_DIR": str(tmp_path / "spool")}


def test_check_engines_names_what_the_service_would_refuse(tmp_path, monkeypatch, capsys):
    # rover-jetson 2026-11-18: engines cached since 11-10, no markers.
    import main
    import runtime
    from config import PerceptionConfig

    (tmp_path / "dfine_s.onnx").write_bytes(b"d")
    (tmp_path / "vitpose_plus_s.onnx").write_bytes(b"p")
    monkeypatch.setattr(runtime, "_available_providers", lambda: TRT)
    monkeypatch.setattr(runtime, "_versions", lambda: VERSIONS)
    built = []
    monkeypatch.setattr(runtime, "OnnxModel", lambda *a, **k: built.append(a))
    config = PerceptionConfig.from_env(_check_env(tmp_path, _cache(tmp_path)))
    assert main.check_engines(config) == main.ENGINES_NOT_BUILT_EXIT
    assert capsys.readouterr().out.strip() == "engines not ready: dfine_s.onnx, vitpose_plus_s.onnx"
    assert built == []                         # read-only: no session, so nothing built


def test_check_engines_passes_once_the_markers_match(tmp_path, monkeypatch, capsys):
    import main
    import runtime
    from config import PerceptionConfig

    (tmp_path / "dfine_s.onnx").write_bytes(b"d")
    (tmp_path / "vitpose_plus_s.onnx").write_bytes(b"p")
    monkeypatch.setattr(runtime, "_available_providers", lambda: TRT)
    monkeypatch.setattr(runtime, "_versions", lambda: VERSIONS)
    cache = _cache(tmp_path)
    config = PerceptionConfig.from_env(_check_env(tmp_path, cache))
    for path, profile in main._engine_models(config):
        mark_engine_ready(path, cache, profile, versions=VERSIONS)
    assert main.check_engines(config) == 0
    assert capsys.readouterr().out.strip() == "engines ready"


def test_check_engines_is_a_command_line_flag(capsys):
    # update_edge.sh calls `main.py --check-engines`; a rename here would turn
    # its check into "could not check" on every deploy.
    import main

    with pytest.raises(SystemExit) as exc:
        main.main(["--help"])
    assert exc.value.code == 0
    assert "--check-engines" in capsys.readouterr().out


def test_unit_does_not_restart_a_service_that_refused_to_build():
    import configparser

    import main

    unit = configparser.ConfigParser(strict=False, interpolation=None)
    unit.read(Path(__file__).resolve().parents[2] / "deploy" / "roverhub-perception.service",
              encoding="utf-8")
    assert str(main.ENGINES_NOT_BUILT_EXIT) in unit["Service"]["RestartPreventExitStatus"].split()
