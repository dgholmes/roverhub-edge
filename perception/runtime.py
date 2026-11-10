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
from typing import Dict, List, Optional, Sequence, Tuple, Union

import numpy as np

log = logging.getLogger(__name__)

Provider = Union[str, Tuple[str, dict]]
# (input name, min shape, opt shape, max shape) for a dynamic-batch input.
TrtProfile = Tuple[str, Tuple[int, ...], Tuple[int, ...], Tuple[int, ...]]


def _shape(name: str, shape: Tuple[int, ...]) -> str:
    return f"{name}:{'x'.join(str(d) for d in shape)}"

_PREFERENCE = ("TensorrtExecutionProvider", "CUDAExecutionProvider", "CPUExecutionProvider")


def select_providers(available: Sequence[str], trt_cache_dir: str,
                     trt_profile: Optional[TrtProfile] = None) -> List[Provider]:
    chosen: List[Provider] = []
    for name in _PREFERENCE:
        if name not in available:
            continue
        if name == "TensorrtExecutionProvider":
            opts = {
                "trt_fp16_enable": True,
                "trt_engine_cache_enable": True,
                "trt_engine_cache_path": trt_cache_dir,
            }
            if trt_profile:
                # One engine for every batch size, built once. Without this,
                # TensorRT rebuilds (minutes on an Orin Nano) the first time a
                # new batch size appears -- mid-run (review I7).
                inp, lo, opt, hi = trt_profile
                opts.update(trt_profile_min_shapes=_shape(inp, lo), trt_profile_opt_shapes=_shape(inp, opt),
                            trt_profile_max_shapes=_shape(inp, hi))
            chosen.append((name, opts))
        else:
            chosen.append(name)
    return chosen


class OnnxModel:
    def __init__(self, path: str, trt_cache_dir: str, trt_profile: Optional[TrtProfile] = None) -> None:
        import onnxruntime as ort

        self.path = path
        self.name = Path(path).stem
        os.makedirs(trt_cache_dir, exist_ok=True)
        providers = select_providers(ort.get_available_providers(), trt_cache_dir, trt_profile)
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
