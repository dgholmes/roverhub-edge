"""Camera frames from a cameras bag (mcap) for tools/replay_stair_camera.py (2026-12-12).

    python tools/extract_camera_frames.py BAG.mcap OUT.npz HZ [FROM_S TO_S]

Depth (/camera/camera2/image_depth, 16UC1 mm) and the same module's colour
(/camera/camera2/image_compressed, kept greyscale at 320x240), at most HZ each,
between FROM_S and TO_S seconds from the bag start. K is read from
/camera/camera2/camera_info. Needs the mcap and opencv-python packages (not in
the bridge venv). Run it on a COPY of the bag, never one being recorded. CDR is
parsed by hand: no ROS needed.
"""
import struct
import sys

import cv2
import numpy as np
from mcap.reader import make_reader

DEPTH = "/camera/camera2/image_depth"
COLOUR = "/camera/camera2/image_compressed"
INFO = "/camera/camera2/camera_info"


def _string(d, o):
    n = struct.unpack_from("<I", d, o)[0]
    return d[o + 4:o + 3 + n].decode(), o + 4 + n


def _header(d):
    """(stamp, offset just past std_msgs/Header) of a CDR message (4-byte encapsulation first)."""
    sec, nsec = struct.unpack_from("<iI", d, 4)
    _frame, o = _string(d, 12)
    return sec + nsec * 1e-9, (o + 3) & ~3


def _align8(o):
    return ((o - 4 + 7) & ~7) + 4      # CDR aligns to the payload start, after the encapsulation


def camera_info_k(d):
    _st, o = _header(d)
    o += 8                              # height, width
    _model, o = _string(d, o)
    o = (o + 3) & ~3
    nd = struct.unpack_from("<I", d, o)[0]
    o = _align8(o + 4) + 8 * nd
    k = struct.unpack_from("<9d", d, o)
    return k[0], k[4], k[2], k[5]


def depth_image(d):
    _st, o = _header(d)
    h, w = struct.unpack_from("<II", d, o)
    enc, o = _string(d, o + 8)
    if enc not in ("16UC1", "mono16"):
        raise ValueError(f"depth encoding {enc!r}: only 16UC1 (mm) is handled")
    o = (o + 1 + 3) & ~3               # is_bigendian, then align
    o += 4                              # step
    n = struct.unpack_from("<I", d, o)[0]
    return np.frombuffer(d[o + 4:o + 4 + n], "<u2").reshape(h, w).copy()


def compressed_gray(d):
    _st, o = _header(d)
    _fmt, o = _string(d, o)
    o = (o + 3) & ~3
    n = struct.unpack_from("<I", d, o)[0]
    im = cv2.imdecode(np.frombuffer(d[o + 4:o + 4 + n], np.uint8), cv2.IMREAD_GRAYSCALE)
    return cv2.resize(im, (320, 240))


def main(argv):
    src, out, hz = argv[1], argv[2], float(argv[3])
    t_from = float(argv[4]) if len(argv) > 4 else -1e18
    t_to = float(argv[5]) if len(argv) > 5 else 1e18
    deps, dts, cols, cts = [], [], [], []
    last, k, t0 = {}, None, None
    with open(src, "rb") as f:
        for _schema, ch, msg in make_reader(f).iter_messages(topics=[DEPTH, COLOUR, INFO]):
            t = msg.log_time * 1e-9
            if t0 is None:
                t0 = t
            if ch.topic == INFO:
                k = k or camera_info_k(msg.data)
                continue
            if not (t_from <= t - t0 <= t_to) or t - last.get(ch.topic, -1e18) < 1.0 / hz:
                continue
            last[ch.topic] = t
            if ch.topic == DEPTH:
                deps.append(depth_image(msg.data))
                dts.append(t - t0)
            else:
                cols.append(compressed_gray(msg.data))
                cts.append(t - t0)
    if k is None:
        raise SystemExit("no camera_info in the bag: K unknown")
    np.savez_compressed(out, depth=np.stack(deps), depth_t=np.array(dts), gray=np.stack(cols),
                        gray_t=np.array(cts), K=np.array(k), t0=t0)
    print(len(deps), "depth", len(cols), "gray", "K", k)


if __name__ == "__main__":
    main(sys.argv)
