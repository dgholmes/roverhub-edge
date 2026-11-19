"""The detector's preprocessing on the GPU (2026-11-19).

preprocess_detr (detectors/person.py) is the detector's whole input contract:
BGR -> RGB, a plain stretch to 640x640, /255, NCHW float32. On the CPU it cost
about 11.6 ms of CPU per frame on the Orin Nano -- the largest CPU cost in
perception, ahead of decoding the video (measured 2026-11-19). This module
does the same thing as a tiny ONNX graph run by onnxruntime's CUDA provider:
the CPU only copies the uint8 frame to the GPU, and the 640x640 tensor stays
there and goes straight into the detector's session (OnnxModel.run_device).

Why a graph and not cv2.cuda: the Jetson's system OpenCV is built without CUDA
(0 CUDA devices). Why the CUDA provider and not TensorRT: the graph's input
size follows the camera, and TensorRT would build an engine for it -- the very
thing the service may never do (runtime.py). The CUDA provider is already in
this process, as TensorRT's fallback, so this adds no library and no build.

Same result as preprocess_detr: ONNX Resize, linear with half_pixel and no
antialiasing, is the interpolation cv2.INTER_LINEAR does. The only difference
is that OpenCV resizes uint8 with fixed-point weights and rounds, where the
graph works in float: under one grey level (at most 0.69/255, measured).

`onnx` builds the graph (it is in requirements.txt). Without it, or without
the CUDA provider, main.py keeps preprocessing on the CPU.
"""
from __future__ import annotations

from typing import Any

import numpy as np

INPUT_NAME = "image"
OUTPUT_NAME = "pixel_values"
# Opset 17 and IR 8: old enough for any onnxruntime this runs under.
_OPSET, _IR_VERSION = 17, 8
CUDA_PROVIDER = "CUDAExecutionProvider"


def build_detr_preprocess_model(size: int = 640) -> bytes:
    """uint8 BGR HxWx3 (any H, W) -> float32 RGB 1x3x size x size in [0, 1]."""
    from onnx import TensorProto, helper

    nodes = [
        helper.make_node("Cast", [INPUT_NAME], ["f"], to=TensorProto.FLOAT),
        helper.make_node("Gather", ["f", "bgr_to_rgb"], ["rgb"], axis=2),
        helper.make_node("Transpose", ["rgb"], ["chw"], perm=[2, 0, 1]),
        helper.make_node("Unsqueeze", ["chw", "batch_axis"], ["nchw"]),
        helper.make_node("Resize", ["nchw", "", "", "sizes"], ["resized"], mode="linear",
                         coordinate_transformation_mode="half_pixel"),
        helper.make_node("Mul", ["resized", "inv_255"], [OUTPUT_NAME]),
    ]
    inits = [
        helper.make_tensor("bgr_to_rgb", TensorProto.INT64, [3], [2, 1, 0]),
        helper.make_tensor("batch_axis", TensorProto.INT64, [1], [0]),
        helper.make_tensor("sizes", TensorProto.INT64, [4], [1, 3, size, size]),
        helper.make_tensor("inv_255", TensorProto.FLOAT, [], [1.0 / 255.0]),
    ]
    graph = helper.make_graph(
        nodes, "detr_preprocess",
        [helper.make_tensor_value_info(INPUT_NAME, TensorProto.UINT8, ["h", "w", 3])],
        [helper.make_tensor_value_info(OUTPUT_NAME, TensorProto.FLOAT, [1, 3, size, size])],
        initializer=inits)
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid("", _OPSET)])
    model.ir_version = _IR_VERSION
    return model.SerializeToString()


class GpuDetrPreprocessor:
    """Callable: BGR uint8 frame -> an OrtValue on the GPU holding the
    detector's input. The same OrtValue is reused every frame, so the caller
    must hand it to the detector before calling again (PersonDetector does)."""

    def __init__(self, size: int = 640, device_id: int = 0) -> None:
        import onnxruntime as ort

        if CUDA_PROVIDER not in ort.get_available_providers():
            raise RuntimeError("onnxruntime here has no CUDA provider")
        self._session = ort.InferenceSession(
            build_detr_preprocess_model(size), providers=[(CUDA_PROVIDER, {"device_id": device_id})])
        if self._session.get_providers()[0] != CUDA_PROVIDER:
            raise RuntimeError(f"preprocessing session fell back to {self._session.get_providers()[0]}")
        self._out = ort.OrtValue.ortvalue_from_shape_and_type((1, 3, size, size), np.float32,
                                                              "cuda", device_id)
        self._binding = self._session.io_binding()

    def __call__(self, image_bgr: np.ndarray) -> Any:
        b = self._binding
        b.bind_cpu_input(INPUT_NAME, np.ascontiguousarray(image_bgr))
        b.bind_ortvalue_output(OUTPUT_NAME, self._out)
        # Synchronous: onnxruntime waits for the GPU before returning, so the
        # detector's session (another CUDA stream) reads a finished tensor.
        self._session.run_with_iobinding(b)
        return self._out
