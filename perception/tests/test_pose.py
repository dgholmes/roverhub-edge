import numpy as np
import pytest

pytest.importorskip("cv2")

from detectors.pose import (  # noqa: E402
    PoseEstimator, crop_for_pose, heatmaps_to_keypoints,
)
from frames import Frame  # noqa: E402
from shared.schemas.detection import Detection  # noqa: E402


def _gauss(h, w, cy, cx, sigma=2.0, peak=0.8):
    yy, xx = np.mgrid[0:h, 0:w]
    return peak * np.exp(-((yy - cy) ** 2 + (xx - cx) ** 2) / (2 * sigma ** 2))


def test_heatmap_peak_location():
    hm = np.zeros((17, 64, 48), np.float32)
    hm[3] = _gauss(64, 48, cy=10, cx=20)
    kp = heatmaps_to_keypoints(hm)
    assert kp.shape == (17, 3)
    assert kp[3, 0] == pytest.approx(20, abs=0.3)
    assert kp[3, 1] == pytest.approx(10, abs=0.3)
    assert kp[3, 2] == pytest.approx(0.8, abs=1e-3)


def test_heatmap_quarter_shift_toward_higher_neighbour():
    hm = np.zeros((17, 64, 48), np.float32)
    hm[0, 10, 20] = 1.0
    hm[0, 10, 21] = 0.5   # right neighbour higher than left
    hm[0, 11, 20] = 0.4   # lower neighbour higher than upper
    kp = heatmaps_to_keypoints(hm)
    assert kp[0, 0] == pytest.approx(20.25)
    assert kp[0, 1] == pytest.approx(10.25)


def test_crop_affine_round_trips():
    img = np.random.randint(0, 255, (360, 640, 3), np.uint8)
    crop, m = crop_for_pose(img, (200.0, 50.0, 80.0, 240.0))
    assert crop.shape == (256, 192, 3)
    assert m.shape == (2, 3)
    p_img = np.array([240.0, 170.0])           # inside the bbox
    inv = np.vstack([m, [0, 0, 1]])
    p_crop = np.linalg.solve(inv, np.append(p_img, 1.0))[:2]
    back = m @ np.append(p_crop, 1.0)
    np.testing.assert_allclose(back, p_img, atol=1e-3)
    # The bbox centre lands at the crop centre.
    centre_crop = np.linalg.solve(inv, np.array([240.0, 170.0, 1.0]))[:2]
    np.testing.assert_allclose(centre_crop, [95.5, 127.5], atol=1e-3)


def test_crop_pixels_come_from_the_box():
    img = np.zeros((360, 640, 3), np.uint8)
    img[50:290, 200:280] = 200
    crop, _ = crop_for_pose(img, (200.0, 50.0, 80.0, 240.0))
    assert crop[128, 96].tolist() == [200, 200, 200]   # centre is inside the box
    assert crop[128, 2].tolist() == [0, 0, 0]          # padding is outside it


class FakePoseModel:
    input_name = "pixel_values"
    provider = "CPUExecutionProvider"
    name = "vitpose_plus_s"

    def __init__(self):
        self.batches = []

    def run(self, feeds):
        x = feeds["pixel_values"]
        self.batches.append(x.shape)
        hm = np.zeros((x.shape[0], 17, 64, 48), np.float32)
        hm[:, :, 32, 24] = 0.9   # every joint at the heatmap centre
        return {"heatmaps": hm}


def _person(x, y, w, h):
    return Detection(label="person", confidence=0.9, bbox=(x, y, w, h), camera="front",
                     model="dfine_s", detector_id="p")


def test_pose_batches_max_people():
    model = FakePoseModel()
    pose = PoseEstimator(model, max_people=4)
    people = [_person(0.05 * i, 0.1, 0.02 + 0.02 * i, 0.3) for i in range(6)]  # widths grow with i
    frame = Frame(image=np.zeros((360, 640, 3), np.uint8), camera="front", ts=1.0)

    out = pose.estimate(frame, people)

    assert len(model.batches) == 1
    assert model.batches[0] == (4, 3, 256, 192)
    assert len(out) == 6
    assert [d.keypoints is None for d in out] == [True, True, False, False, False, False]
    assert out[0].bbox == people[0].bbox     # order and boxes kept


def test_pose_keypoints_normalised_to_frame_at_box_centre():
    pose = PoseEstimator(FakePoseModel())
    frame = Frame(image=np.zeros((360, 640, 3), np.uint8), camera="front", ts=1.0)
    out = pose.estimate(frame, [_person(0.25, 0.25, 0.25, 0.5)])
    kp = np.array(out[0].keypoints)
    assert kp.shape == (17, 3)
    # Heatmap centre -> crop centre -> bbox centre (0.375, 0.5), within a heatmap cell.
    assert kp[0, 0] == pytest.approx(0.375, abs=0.01)
    assert kp[0, 1] == pytest.approx(0.5, abs=0.02)
    assert kp[0, 2] == pytest.approx(0.9)


def test_pose_with_no_people_does_not_call_model():
    model = FakePoseModel()
    out = PoseEstimator(model).estimate(Frame(np.zeros((10, 10, 3), np.uint8), "front", 1.0), [])
    assert out == [] and model.batches == []
