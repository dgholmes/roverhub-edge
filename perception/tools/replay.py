"""Replay a video through the perception chain and see what it decides.

    python tools/replay.py clip.mp4                 # -> clip.annotated.mp4
    python tools/replay.py clip.mp4 --out out.mp4 --fps 10 --max-seconds 60

Runs person detection -> pose -> tracking -> fall/lying -> face redaction on
each sampled frame, using the VIDEO's timestamps (so the 2 s persistence and
3 s recovery rules play out as they would live), and writes:
  - an annotated MP4: faces/heads blurred, person boxes, skeletons, track id,
    posture (upright / DOWN / ?) and a banner whenever an event fires;
  - the events on stdout, one line each, with the video time they fired at.

Run from roverhub-edge/perception/ (it imports the package modules directly).
Models come from ./models (tools/export_models.py). On a dev machine this is
CPU-only, a few frames per second; it does not need the robot or the cloud.
Footage of people stays on the machine that recorded it -- never commit or
upload clips or their annotated copies.
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))

import cv2  # noqa: E402

from blur import FaceBlurrer, redact  # noqa: E402
from detectors.person import PersonDetector  # noqa: E402
from detectors.pose import PoseEstimator  # noqa: E402
from fall import FallClassifier, classify_posture  # noqa: E402
from frames import Frame  # noqa: E402
from runtime import OnnxModel  # noqa: E402
from tracking import IouTracker  # noqa: E402

SKELETON = [(5, 7), (7, 9), (6, 8), (8, 10), (5, 6), (5, 11), (6, 12), (11, 12),
            (11, 13), (13, 15), (12, 14), (14, 16), (0, 5), (0, 6)]
COLOURS = {"upright": (80, 200, 80), "down": (40, 40, 230), "unknown": (160, 160, 160)}
LABEL = {"upright": "upright", "down": "DOWN", "unknown": "?"}


def build(models: Path, cache: Path, threshold: float, detector: str):
    det = PersonDetector(OnnxModel(str(models / detector), str(cache)), "person", threshold)
    pose = PoseEstimator(OnnxModel(str(models / "vitpose_plus_s.onnx"), str(cache)))
    yunet = models / "face_detection_yunet_2023mar.onnx"
    faces = FaceBlurrer(str(yunet) if yunet.exists() else None)
    return det, pose, faces


def draw(img, tracks, aspect, kp_min=0.3):
    h, w = img.shape[:2]
    for tr in tracks:
        d = tr.detection
        posture = classify_posture(d.keypoints, d.bbox, aspect)
        c = COLOURS[posture]
        x, y, bw, bh = d.bbox
        p0, p1 = (int(x * w), int(y * h)), (int((x + bw) * w), int((y + bh) * h))
        cv2.rectangle(img, p0, p1, c, 2)
        cv2.putText(img, f"{tr.track_id} {LABEL[posture]} {d.confidence:.2f}", (p0[0], max(14, p0[1] - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, c, 2, cv2.LINE_AA)
        if d.keypoints:
            pts = [(int(k[0] * w), int(k[1] * h), k[2]) for k in d.keypoints]
            for a, b in SKELETON:
                if pts[a][2] >= kp_min and pts[b][2] >= kp_min:
                    cv2.line(img, pts[a][:2], pts[b][:2], c, 2, cv2.LINE_AA)
            for px, py, conf in pts:
                if conf >= kp_min:
                    cv2.circle(img, (px, py), 3, (255, 255, 255), -1)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("video")
    ap.add_argument("--out", help="annotated output (default: <video>.annotated.mp4)")
    ap.add_argument("--models", default=str(HERE / "models"))
    ap.add_argument("--detector", default="dfine_s.onnx")
    ap.add_argument("--threshold", type=float, default=0.5)
    ap.add_argument("--fps", type=float, default=10.0, help="sampling rate, as the live service")
    ap.add_argument("--max-seconds", type=float, default=0.0, help="stop after this much video (0 = all)")
    args = ap.parse_args(argv)

    src = Path(args.video)
    cap = cv2.VideoCapture(str(src))
    if not cap.isOpened():
        print(f"cannot open {src}", file=sys.stderr)
        return 2
    vfps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    w, h = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    out_path = Path(args.out) if args.out else src.with_suffix(".annotated.mp4")
    writer = cv2.VideoWriter(str(out_path), cv2.VideoWriter_fourcc(*"mp4v"), args.fps, (w, h))

    models = Path(args.models)
    det, pose, faces = build(models, models / "trt_cache", args.threshold, args.detector)
    tracker, falls = IouTracker(), FallClassifier(frame_aspect=w / h)
    print(f"{src.name}: {w}x{h} @ {vfps:.1f} fps, sampling {args.fps} fps, "
          f"faces {'YuNet' if faces.available else 'head regions only'}")

    step, next_t, n, events, banner = 1.0 / args.fps, 0.0, 0, [], []
    wall0 = time.time()
    idx = -1
    while True:
        ok, image = cap.read()
        if not ok:
            break
        idx += 1
        t = idx / vfps
        if args.max_seconds and t > args.max_seconds:
            break
        if t + 1e-9 < next_t:
            continue
        next_t += step
        frame = Frame(image=image, camera="front", ts=t)
        people = pose.estimate(frame, det.detect(frame))
        tracks = tracker.update(people, now=t)
        for e in falls.update(tracks, now=t):
            line = f"{t:7.2f}s  {e.label:<14} track {e.track_id}  conf {e.detection.confidence:.2f}"
            print("EVENT", line)
            events.append(line)
            banner = [f"{e.label} ({e.track_id})", t + 3.0]
        img = redact(image, [tr.detection for tr in tracks], faces)
        draw(img, tracks, w / h)
        cv2.putText(img, f"t={t:6.2f}s  people={len(tracks)}", (10, h - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2, cv2.LINE_AA)
        if banner and t <= banner[1]:
            cv2.rectangle(img, (0, 0), (w, 40), (40, 40, 230), -1)
            cv2.putText(img, f"EVENT: {banner[0]}", (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.9,
                        (255, 255, 255), 2, cv2.LINE_AA)
        writer.write(img)
        n += 1
        if n % 25 == 0:
            print(f"  {t:6.1f}s of video, {n / (time.time() - wall0):.1f} frames/s", flush=True)

    writer.release()
    cap.release()
    print(f"done: {n} frames in {time.time() - wall0:.0f} s, {len(events)} event(s) -> {out_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
