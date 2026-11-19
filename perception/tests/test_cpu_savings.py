"""The 2026-11-19 CPU savings: frames dropped in GStreamer before conversion,
pacing that tolerates a source already at target_fps, and the detector's
preprocessing on the GPU (gpu_preprocess.py)."""
import numpy as np
import pytest

from detectors.person import PersonDetector, preprocess_detr
from frames import Frame, build_gst_pipeline
from test_pipeline import Clock, FakeDetector, build, cfg, run_for

URL = "rtsp://127.0.0.1:8554/front"


# --- frames dropped before conversion ------------------------------------------

def test_gst_rate_limit_sits_on_the_decoder_output_before_nvvidconv():
    p = build_gst_pipeline(URL, hw_decode=True, max_fps=10)
    assert "nvv4l2decoder ! videorate drop-only=true max-rate=10 ! nvvidconv" in p


def test_gst_rate_limit_on_the_software_path():
    p = build_gst_pipeline(URL, hw_decode=False, max_fps=10)
    assert "avdec_h264 ! videorate drop-only=true max-rate=10 ! video/x-raw,format=BGRx" in p


def test_gst_rate_limit_rounds_up_and_is_optional():
    assert "max-rate=8 " in build_gst_pipeline(URL, hw_decode=True, max_fps=7.5)
    assert "videorate" not in build_gst_pipeline(URL, hw_decode=True)
    assert "nvv4l2decoder ! nvvidconv" in build_gst_pipeline(URL, hw_decode=True)


# --- pacing ------------------------------------------------------------------

class JitterSource:
    """target_fps frames whose arrival alternates `jitter_s` early and late --
    what a videorate-limited RTSP stream looks like."""

    def __init__(self, clock, fps=10.0, jitter_s=0.008):
        self.clock, self.dt, self.jitter, self.n = clock, 1.0 / fps, jitter_s, 0

    def read(self, timeout_s):
        self.n += 1
        self.clock.t += self.dt + (-self.jitter if self.n % 2 else self.jitter)
        return Frame(np.zeros((36, 64, 3), np.uint8), "front", self.clock.t)

    def close(self):
        pass


def test_source_at_target_fps_with_jitter_is_not_halved():
    clock = Clock()
    det = FakeDetector(clock)
    p, _ = build(clock, source=JitterSource(clock), detector=det)
    run_for(p, clock, 3.0)
    assert 29 <= det.calls <= 31


def test_faster_source_is_still_paced_down_to_target():
    from test_pipeline import FakeSource

    for fps in (15.0, 30.0):
        clock = Clock()
        det = FakeDetector(clock)
        p, _ = build(clock, source=FakeSource(clock, fps=fps), detector=det)
        run_for(p, clock, 3.0)
        assert 29 <= det.calls <= 31, (fps, det.calls)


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
