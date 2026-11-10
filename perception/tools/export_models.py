"""Export the phase-0 candidate models to ONNX (runs on the dev machine).

    python perception/tools/export_models.py --out perception/models

Produces, in --out:
  rtdetr_r18.onnx                      detector, input pixel_values 1x3x640x640
  dfine_s.onnx                         detector, input pixel_values 1x3x640x640
  vitpose_plus_s.onnx                  pose, input pixel_values Nx3x256x192 (dynamic N),
                                       dataset_index fixed to 0 (COCO head)
  face_detection_yunet_2023mar.onnx    YuNet, downloaded from OpenCV Zoo as-is

After each export the file is run once in CPU onnxruntime on a random input,
and its input/output names and shapes are printed together with the
preprocessing the Hugging Face image processor applies. Those printed facts are
what docs/perception/phase0-jetson-budget.md records; the runtime decodes by
these names.

Dependencies: perception/tools/requirements-export.txt (never installed on the
Jetson).
"""

from __future__ import annotations

import argparse
import json
import urllib.request
from pathlib import Path

import numpy as np

OPSET = 17
DETECTOR_SIZE = (640, 640)  # H, W
POSE_SIZE = (256, 192)  # H, W

RTDETR_R18_ID = "PekingU/rtdetr_r18vd"
DFINE_S_ID = "ustc-community/dfine-small-coco"
VITPOSE_PLUS_S_ID = "usyd-community/vitpose-plus-small"
YUNET_URL = (
    "https://github.com/opencv/opencv_zoo/raw/main/models/"
    "face_detection_yunet/face_detection_yunet_2023mar.onnx"
)

_PREPROC_KEYS = (
    "do_resize",
    "size",
    "resample",
    "do_rescale",
    "rescale_factor",
    "do_normalize",
    "image_mean",
    "image_std",
    "do_pad",
    "do_affine_transform",
)


def _describe_processor(hf_id: str) -> dict:
    from transformers import AutoImageProcessor

    proc = AutoImageProcessor.from_pretrained(hf_id)
    info = {"class": type(proc).__name__}
    for key in _PREPROC_KEYS:
        if hasattr(proc, key):
            value = getattr(proc, key)
            info[key] = value if isinstance(value, (int, float, bool, str, list, dict, type(None))) else str(value)
    return info


def _check_onnx(path: Path, feeds: dict) -> list:
    """Run the model once in CPU onnxruntime and print its I/O contract."""
    import onnx
    import onnxruntime as ort

    onnx.checker.check_model(str(path))
    sess = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
    outs = sess.run(None, feeds)
    print(f"== {path.name} ({path.stat().st_size / 1e6:.1f} MB)")
    for i in sess.get_inputs():
        print(f"   input  {i.name}: declared {i.shape} {i.type}")
    result = []
    for o, value in zip(sess.get_outputs(), outs, strict=True):
        print(f"   output {o.name}: declared {o.shape}, ran {list(value.shape)} {value.dtype}")
        result.append((o.name, list(value.shape)))
    return result


def export_detector(hf_id: str, out: Path) -> None:
    """Export an HF object detector (RT-DETR / D-FINE) with logits + pred_boxes outputs."""
    import torch
    from transformers import AutoModelForObjectDetection

    model = AutoModelForObjectDetection.from_pretrained(hf_id).eval()

    class Wrapper(torch.nn.Module):
        def __init__(self, inner):
            super().__init__()
            self.inner = inner

        def forward(self, pixel_values):
            o = self.inner(pixel_values=pixel_values)
            return o.logits, o.pred_boxes

    dummy = torch.rand(1, 3, *DETECTOR_SIZE)
    out.parent.mkdir(parents=True, exist_ok=True)
    with torch.no_grad():
        torch.onnx.export(
            Wrapper(model),
            (dummy,),
            str(out),
            input_names=["pixel_values"],
            output_names=["logits", "pred_boxes"],
            opset_version=OPSET,
            do_constant_folding=True,
            dynamo=False,
        )
    print(f"exported {hf_id} -> {out}")
    print("   id2label[0..2]:", {k: model.config.id2label[k] for k in list(model.config.id2label)[:3]})
    print("   preprocessing:", json.dumps(_describe_processor(hf_id)))
    _check_onnx(out, {"pixel_values": np.random.rand(1, 3, *DETECTOR_SIZE).astype(np.float32)})


def export_vitpose(hf_id: str, out: Path) -> None:
    """Export ViTPose+ with dataset_index fixed to 0 (COCO), dynamic batch."""
    import torch
    from transformers import VitPoseForPoseEstimation

    model = VitPoseForPoseEstimation.from_pretrained(hf_id).eval()

    class CocoHead(torch.nn.Module):
        """One image input; the MoE expert is pinned to dataset 0 (COCO, 17 keypoints)."""

        def __init__(self, inner):
            super().__init__()
            self.inner = inner

        def forward(self, pixel_values):
            dataset_index = torch.zeros_like(pixel_values[:, 0, 0, 0], dtype=torch.long)
            return self.inner(pixel_values=pixel_values, dataset_index=dataset_index).heatmaps

    dummy = torch.rand(2, 3, *POSE_SIZE)
    out.parent.mkdir(parents=True, exist_ok=True)
    with torch.no_grad():
        torch.onnx.export(
            CocoHead(model),
            (dummy,),
            str(out),
            input_names=["pixel_values"],
            output_names=["heatmaps"],
            dynamic_axes={"pixel_values": {0: "batch"}, "heatmaps": {0: "batch"}},
            opset_version=OPSET,
            do_constant_folding=True,
            dynamo=False,
        )
    print(f"exported {hf_id} -> {out}")
    print("   preprocessing:", json.dumps(_describe_processor(hf_id)))
    for n in (1, 4):
        _check_onnx(out, {"pixel_values": np.random.rand(n, 3, *POSE_SIZE).astype(np.float32)})
    # The pinned head must match the torch model called with dataset_index=0.
    # Compare against a freshly loaded model: the one that went through
    # torch.onnx.export no longer reproduces its own outputs (seen with
    # torch 2.14 / transformers 5.20: max diff 1.7 vs 3e-7 for a fresh load).
    reference = VitPoseForPoseEstimation.from_pretrained(hf_id).eval()
    x = torch.rand(3, 3, *POSE_SIZE)
    with torch.no_grad():
        ref = reference(pixel_values=x, dataset_index=torch.zeros(3, dtype=torch.long)).heatmaps.numpy()
    import onnxruntime as ort

    got = ort.InferenceSession(str(out), providers=["CPUExecutionProvider"]).run(None, {"pixel_values": x.numpy()})[0]
    print(f"   max |onnx - torch(dataset_index=0)| = {np.abs(got - ref).max():.2e}")


def fetch_yunet(out: Path) -> None:
    """Download YuNet (OpenCV Zoo, MIT) unchanged."""
    out.parent.mkdir(parents=True, exist_ok=True)
    urllib.request.urlretrieve(YUNET_URL, str(out))
    print(f"downloaded {YUNET_URL} -> {out}")
    _check_onnx(out, {"input": np.random.rand(1, 3, 640, 640).astype(np.float32)})


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--out", type=Path, default=Path("perception/models"))
    parser.add_argument("--only", choices=["rtdetr", "dfine", "vitpose", "yunet"], action="append")
    args = parser.parse_args()
    todo = set(args.only or ["rtdetr", "dfine", "vitpose", "yunet"])
    if "rtdetr" in todo:
        export_detector(RTDETR_R18_ID, args.out / "rtdetr_r18.onnx")
    if "dfine" in todo:
        export_detector(DFINE_S_ID, args.out / "dfine_s.onnx")
    if "vitpose" in todo:
        export_vitpose(VITPOSE_PLUS_S_ID, args.out / "vitpose_plus_s.onnx")
    if "yunet" in todo:
        fetch_yunet(args.out / "face_detection_yunet_2023mar.onnx")


if __name__ == "__main__":
    main()
