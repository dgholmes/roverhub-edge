"""ONNX Runtime wrapper: TensorRT FP16 on the Jetson, CPU anywhere else.

onnxruntime is imported lazily so the rest of the package (and its tests) work
on a host without it. TensorRT engines are built when a session is created
with no usable engine in trt_cache_dir, and cached there -- minutes per model
on an Orin Nano, and more memory than the service is allowed (guide 14 §2.2).
So the service does not build them: `main.py --build-engines`, run by hand
outside the unit, builds each one, runs it once, and leaves a marker beside
the cache (engine_marker). At start the service checks the markers
(engines_missing) and refuses, naming that command, rather than build.
A marker records what the engine was built from -- the model file's hash and
path, the TensorRT profile, and the onnxruntime and TensorRT versions -- so a
new model or a JetPack upgrade asks for a rebuild instead of building in-service.
"""
from __future__ import annotations

import hashlib
import json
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

    def run_device(self, value) -> Dict[str, np.ndarray]:
        """run() with the input already on the GPU (an OrtValue, from
        gpu_preprocess): no copy back to the host and up again. Outputs come
        back to the CPU as numpy, exactly as run() returns them."""
        binding = self._session.io_binding()
        binding.bind_ortvalue_input(self.input_name, value)
        for name in self._output_names:
            binding.bind_output(name, "cpu")
        self._session.run_with_iobinding(binding)
        return dict(zip(self._output_names, binding.copy_outputs_to_cpu(), strict=True))

    def warm_up(self, trt_profile: Optional[TrtProfile] = None) -> None:
        """Run zeros through every shape the service will use, so whatever
        TensorRT builds lazily is built now: each of the profile's shapes, or
        the input's static shape (symbolic dimensions as 1)."""
        if trt_profile:
            shapes = [trt_profile[1], trt_profile[2], trt_profile[3]]
        else:
            shapes = [tuple(d if isinstance(d, int) and d > 0 else 1
                            for d in self._session.get_inputs()[0].shape)]
        for shape in shapes:
            self.run({self.input_name: np.zeros(shape, np.float32)})


# --- engine readiness ---------------------------------------------------------

TRT_PROVIDER = "TensorrtExecutionProvider"
_MARKER_SUFFIX = ".engine-ready.json"


class EngineNotBuilt(RuntimeError):
    def __init__(self, models: Sequence[str]) -> None:
        super().__init__("TensorRT engine not built for: " + ", ".join(models))
        self.models = list(models)


def _available_providers() -> List[str]:
    import onnxruntime as ort

    return list(ort.get_available_providers())


def _versions() -> Dict[str, Optional[str]]:
    import onnxruntime as ort

    try:
        import tensorrt  # the system package on a Jetson, via --system-site-packages
        trt_version: Optional[str] = tensorrt.__version__
    except Exception:
        trt_version = None
    return {"onnxruntime": ort.__version__, "tensorrt": trt_version}


def _sha256(path: str) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for block in iter(lambda: fh.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def engine_marker(trt_cache_dir: str, model_path: str) -> Path:
    return Path(trt_cache_dir) / f"{Path(model_path).stem}{_MARKER_SUFFIX}"


def _fingerprint(model_path: str, trt_profile: Optional[TrtProfile], versions: Dict[str, Optional[str]]) -> dict:
    return {
        "model": os.path.abspath(model_path),
        "sha256": _sha256(model_path),
        "profile": [trt_profile[0], *[list(s) for s in trt_profile[1:]]] if trt_profile else None,
        "onnxruntime": versions.get("onnxruntime"),
        "tensorrt": versions.get("tensorrt"),
    }


def mark_engine_ready(model_path: str, trt_cache_dir: str, trt_profile: Optional[TrtProfile] = None,
                      versions: Optional[Dict[str, Optional[str]]] = None) -> Path:
    marker = engine_marker(trt_cache_dir, model_path)
    os.makedirs(marker.parent, exist_ok=True)
    tmp = marker.with_name(marker.name + ".tmp")
    tmp.write_text(json.dumps(_fingerprint(model_path, trt_profile, versions or _versions()), indent=1),
                   encoding="utf-8")
    os.replace(tmp, marker)
    return marker


def engines_missing(models: Sequence[Tuple[str, Optional[TrtProfile]]], trt_cache_dir: str,
                    available: Optional[Sequence[str]] = None,
                    versions: Optional[Dict[str, Optional[str]]] = None) -> List[str]:
    """Model paths whose TensorRT engine was not built by --build-engines for
    exactly this model, profile and runtime. Empty when TensorRT is not
    offered at all (a dev machine: nothing gets built)."""
    available = _available_providers() if available is None else available
    if TRT_PROVIDER not in available:
        return []
    versions = _versions() if versions is None else versions
    has_engine = any(Path(trt_cache_dir).glob("*.engine")) if Path(trt_cache_dir).is_dir() else False
    missing = []
    for path, profile in models:
        try:
            recorded = json.loads(engine_marker(trt_cache_dir, path).read_text(encoding="utf-8"))
            ready = has_engine and recorded == _fingerprint(path, profile, versions)
        except (OSError, ValueError):
            ready = False
        if not ready:
            missing.append(path)
    return missing
