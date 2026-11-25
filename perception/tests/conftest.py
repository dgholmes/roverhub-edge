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


@pytest.fixture(autouse=True)
def _no_real_site_choice(tmp_path_factory, monkeypatch):
    """The console's site choice (site_choice.py) is read wherever the config
    is built, from the env mapping or ~: point the default at an empty
    directory, so a choice on the machine running the tests never leaks in."""
    import site_choice

    monkeypatch.setattr(site_choice, "STATE_FILE", str(tmp_path_factory.mktemp("site-choice") / "site.json"))
    monkeypatch.delenv("SITE_CHOICE_FILE", raising=False)


@pytest.fixture(autouse=True)
def _no_real_detection_switch(tmp_path_factory, monkeypatch):
    """The same for the detection switch (detection_switch.py): a setting or a
    survey hold on the machine running the tests must never turn a test's
    detection off."""
    import detection_switch

    state = tmp_path_factory.mktemp("detection-switch")
    monkeypatch.setattr(detection_switch, "SETTING_FILE", str(state / "detection.json"))
    monkeypatch.setattr(detection_switch, "PAUSE_FILE", str(state / "detection.pause"))
    for key in ("DETECTION_SETTING_FILE", "DETECTION_PAUSE_FILE", "DETECTION_BOOT_ID_FILE"):
        monkeypatch.delenv(key, raising=False)
