from pathlib import Path

import numpy as np
import pytest

FIXTURE_W, FIXTURE_H, FIXTURE_FPS, FIXTURE_S = 640, 360, 10, 3


def _write_video(path: Path) -> Path:
    """A short clip of moving shapes, generated rather than committed.

    H.264 ('avc1') where this OpenCV can encode it, else MPEG-4 Part 2 ('mp4v'):
    the file only has to decode, and pip's opencv-python on Windows usually
    lacks an H.264 encoder.
    """
    cv2 = pytest.importorskip("cv2")
    for fourcc in ("avc1", "mp4v"):
        writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*fourcc),
                                 FIXTURE_FPS, (FIXTURE_W, FIXTURE_H))
        if writer.isOpened():
            break
        writer.release()
    else:
        pytest.skip("this OpenCV cannot write any MP4 codec")
    for i in range(FIXTURE_FPS * FIXTURE_S):
        img = np.zeros((FIXTURE_H, FIXTURE_W, 3), np.uint8)
        cv2.rectangle(img, (20 + i * 15, 100), (80 + i * 15, 200), (0, 200, 255), -1)
        cv2.circle(img, (320, 40 + i * 8), 25, (255, 80, 0), -1)
        writer.write(img)
    writer.release()
    return path


@pytest.fixture(scope="session")
def fixture_video(tmp_path_factory) -> Path:
    return _write_video(tmp_path_factory.mktemp("data") / "shapes.mp4")
