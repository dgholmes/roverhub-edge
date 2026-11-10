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
