"""The 2026-11-19 CPU saving: the detector's preprocessing on the GPU
(gpu_preprocess.py).

Not here on purpose: a videorate cap in the GStreamer pipeline. Measured on
rover-jetson 2026-11-20, videorate delivers ~8.9 fps at ANY max-rate (10, 12,
even the camera's own 15), because the RTSP timestamps arrive bunched; the
service fell from 9.97 to ~8.7 fps for ~3% of a core. Pacing alone gives 10."""
import numpy as np
import pytest

from detectors.person import PersonDetector, preprocess_detr
from frames import Frame
from test_pipeline import cfg


# --- config ------------------------------------------------------------------

def test_gpu_preprocess_flag():
    assert cfg().gpu_preprocess is True
    assert cfg(PERCEPTION_GPU_PREPROCESS="false").gpu_preprocess is False
    assert cfg(PERCEPTION_GPU_PREPROCESS="ON").gpu_preprocess is True
    with pytest.raises(ValueError, match="PERCEPTION_GPU_PREPROCESS"):
        cfg(PERCEPTION_GPU_PREPROCESS="maybe")


# --- PersonDetector with a GPU preprocessor -----------------------------------

class DeviceModel:
    input_name = "pixel_values"
    name = "m"

    def __init__(self):
        self.device_inputs, self.host_feeds = [], []
        self.outputs = {"logits": np.full((1, 3, 80), -10.0, np.float32),
                        "pred_boxes": np.zeros((1, 3, 4), np.float32)}

    def run(self, feeds):
        self.host_feeds.append(feeds)
        return self.outputs

    def run_device(self, value):
        self.device_inputs.append(value)
        return self.outputs


def _frame():
    return Frame(np.zeros((72, 128, 3), np.uint8), "front", 1000.0)


def test_detector_feeds_the_gpu_tensor_to_run_device():
    model, seen = DeviceModel(), []
    det = PersonDetector(model, "p", gpu_preprocess=lambda img: seen.append(img.shape) or "on-gpu")
    det.detect_all(_frame())
    assert seen == [(72, 128, 3)]
    assert model.device_inputs == ["on-gpu"] and model.host_feeds == []


def test_detector_falls_back_to_the_cpu_for_good_on_a_gpu_failure():
    model, calls = DeviceModel(), []

    def broken(img):
        calls.append(1)
        raise RuntimeError("CUDA out of memory")

    det = PersonDetector(model, "p", gpu_preprocess=broken)
    det.detect_all(_frame())
    det.detect_all(_frame())
    assert calls == [1]                       # tried once, then dropped
    assert det.gpu_preprocess is None
    assert len(model.host_feeds) == 2
    assert model.host_feeds[0]["pixel_values"].shape == (1, 3, 640, 640)


# --- the graph itself, run on the CPU provider ---------------------------------

def test_preprocess_graph_matches_preprocess_detr():
    pytest.importorskip("onnx")
    ort = pytest.importorskip("onnxruntime")
    pytest.importorskip("cv2")
    from gpu_preprocess import INPUT_NAME, build_detr_preprocess_model

    rng = np.random.default_rng(0)
    sess = ort.InferenceSession(build_detr_preprocess_model(640), providers=["CPUExecutionProvider"])
    for h, w in ((720, 1280), (480, 640), (1080, 1920)):
        img = rng.integers(0, 256, (h, w, 3), dtype=np.uint8)
        (got,) = sess.run(None, {INPUT_NAME: img})
        want = preprocess_detr(img)
        assert got.shape == want.shape == (1, 3, 640, 640)
        # OpenCV resizes uint8 with fixed-point weights and rounds; the graph
        # works in float. Measured on the Jetson: at most 0.69/255.
        assert float(np.abs(got - want).max()) < 1.0 / 255, (h, w)


def test_run_device_matches_run(tmp_path):
    onnx = pytest.importorskip("onnx")
    ort = pytest.importorskip("onnxruntime")
    from onnx import TensorProto, helper

    from runtime import OnnxModel

    graph = helper.make_graph(
        [helper.make_node("Mul", ["x", "two"], ["y"])], "g",
        [helper.make_tensor_value_info("x", TensorProto.FLOAT, [1, 3])],
        [helper.make_tensor_value_info("y", TensorProto.FLOAT, [1, 3])],
        initializer=[helper.make_tensor("two", TensorProto.FLOAT, [], [2.0])])
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid("", 17)])
    model.ir_version = 8
    path = tmp_path / "mul.onnx"
    onnx.save(model, str(path))
    m = OnnxModel(str(path), str(tmp_path / "trt"))
    x = np.array([[1.0, 2.0, 3.0]], np.float32)
    got = m.run_device(ort.OrtValue.ortvalue_from_numpy(x))
    np.testing.assert_allclose(got["y"], m.run({"x": x})["y"])
