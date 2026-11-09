"""ONNX Runtime wrapper: TensorRT FP16 on the Jetson, CPU anywhere else.

onnxruntime is imported lazily so the rest of the package (and its tests) work
on a host without it. TensorRT engines are built on first run and cached in
trt_cache_dir -- the first start on a device takes minutes per model; later
starts load the cache.
"""
from __future__ import annotations

import logging
import os
from pathlib import Path
from typing import Dict, List, Sequence, Tuple, Union

import numpy as np

log = logging.getLogger(__name__)

Provider = Union[str, Tuple[str, dict]]

_PREFERENCE = ("TensorrtExecutionProvider", "CUDAExecutionProvider", "CPUExecutionProvider")


def select_providers(available: Sequence[str], trt_cache_dir: str) -> List[Provider]:
    chosen: List[Provider] = []
    for name in _PREFERENCE:
        if name not in available:
            continue
        if name == "TensorrtExecutionProvider":
            chosen.append((name, {
                "trt_fp16_enable": True,
                "trt_engine_cache_enable": True,
                "trt_engine_cache_path": trt_cache_dir,
            }))
        else:
            chosen.append(name)
    return chosen


class OnnxModel:
    def __init__(self, path: str, trt_cache_dir: str) -> None:
        import onnxruntime as ort

        self.path = path
        self.name = Path(path).stem
        os.makedirs(trt_cache_dir, exist_ok=True)
        providers = select_providers(ort.get_available_providers(), trt_cache_dir)
        self._session = ort.InferenceSession(path, providers=providers)
        self.input_name: str = self._session.get_inputs()[0].name
        self._output_names = [o.name for o in self._session.get_outputs()]
        # What the session actually got, which may be less than was asked for
        # (a TensorRT provider that fails to initialise falls back silently).
        self.provider: str = self._session.get_providers()[0]
        log.info("loaded %s on %s", self.name, self.provider)

    def run(self, feeds: Dict[str, np.ndarray]) -> Dict[str, np.ndarray]:
        outs = self._session.run(self._output_names, feeds)
        return dict(zip(self._output_names, outs, strict=True))
