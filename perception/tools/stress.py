"""Synthetic stand-in for the patrol stack (SLAM/Nav2) during phase-0 benchmarks.

On the Jetson (system python3, numpy only):

    python3 stress.py --mem-gb 2.5 --gpu --matmul-model matmul4096.onnx

  --mem-gb FLOAT  allocate that much RAM and keep every page resident
  --gpu           keep the GPU busy with back-to-back trtexec runs of a
                  4096x4096 FP16 matmul (built once, then replayed with
                  --loadEngine so the load is continuous rather than
                  interrupted by engine builds)

Runs until killed (SIGTERM/SIGINT), and kills its trtexec child on the way out.

On the dev machine (needs the `onnx` package), generate the matmul model once:

    python stress.py --make-model perception/models/matmul4096.onnx

The GPU load is deliberately a worst case: trtexec with --useSpinWait keeps the
GPU saturated, which a real SLAM/Nav2 stack will not do continuously.
"""

from __future__ import annotations

import argparse
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

TRTEXEC = "/usr/src/tensorrt/bin/trtexec"
MATMUL_N = 4096
PAGE = 4096

_child = None  # type: subprocess.Popen | None
_stop = False


def make_matmul_model(path: Path, n: int = MATMUL_N) -> None:
    """Write Y = X @ W with W a constant n x n initializer (opset 17)."""
    import numpy as np
    import onnx
    from onnx import TensorProto, helper, numpy_helper

    w = numpy_helper.from_array(np.random.rand(n, n).astype(np.float32), name="W")
    graph = helper.make_graph(
        [helper.make_node("MatMul", ["X", "W"], ["Y"])],
        "matmul_stress",
        [helper.make_tensor_value_info("X", TensorProto.FLOAT, [n, n])],
        [helper.make_tensor_value_info("Y", TensorProto.FLOAT, [n, n])],
        [w],
    )
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid("", 17)])
    onnx.checker.check_model(model)
    path.parent.mkdir(parents=True, exist_ok=True)
    onnx.save(model, str(path))
    print(f"wrote {path}")


def hold_memory(gb: float):
    """Allocate gb GiB and write one byte per page so it is really resident."""
    import numpy as np

    n = int(gb * (1 << 30))
    buf = np.empty(n, dtype=np.uint8)
    buf[::PAGE] = 1
    return buf


def _handle(signum, frame):  # noqa: ARG001
    global _stop
    _stop = True
    if _child is not None and _child.poll() is None:
        _child.terminate()


def run_gpu(model: Path, chunk_s: int) -> None:
    global _child
    engine = model.with_suffix(".fp16.engine")
    if not engine.exists():
        print(f"stress: building {engine}", flush=True)
        subprocess.run(
            [TRTEXEC, f"--onnx={model}", "--fp16", f"--saveEngine={engine}", "--iterations=1", "--duration=0"],
            check=True,
            stdout=subprocess.DEVNULL,
        )
    while not _stop:
        _child = subprocess.Popen(
            [TRTEXEC, f"--loadEngine={engine}", f"--duration={chunk_s}", "--useSpinWait"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        _child.wait()


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--mem-gb", type=float, default=2.5)
    p.add_argument("--gpu", action="store_true", default=True)
    p.add_argument("--no-gpu", dest="gpu", action="store_false")
    p.add_argument("--matmul-model", type=Path, default=Path("matmul4096.onnx"))
    p.add_argument("--chunk-s", type=int, default=60, help="duration of each trtexec run")
    p.add_argument("--make-model", type=Path, help="write the matmul ONNX model and exit (dev machine)")
    args = p.parse_args()

    if args.make_model:
        make_matmul_model(args.make_model)
        return

    signal.signal(signal.SIGTERM, _handle)
    signal.signal(signal.SIGINT, _handle)

    held = hold_memory(args.mem_gb) if args.mem_gb > 0 else None
    if held is not None:
        # Re-touch every page now and then so swap cannot quietly take it back.
        def _retouch(buf=held):
            while not _stop:
                buf[::PAGE] += 1
                time.sleep(5)

        threading.Thread(target=_retouch, daemon=True).start()
    print(f"stress: holding {args.mem_gb} GiB, gpu={'on' if args.gpu else 'off'}", flush=True)
    if args.gpu:
        run_gpu(args.matmul_model, args.chunk_s)
    else:
        while not _stop:
            time.sleep(1)
    del held
    sys.exit(0)


if __name__ == "__main__":
    main()
