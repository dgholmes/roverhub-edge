"""The dependency-free MCAP reader, and survey_bag.py running on top of it."""
from __future__ import annotations

import importlib.util

import numpy as np
import pytest

from bagkit import (LIDAR_IN_BODY, Survey, custom_msg_cdr, room_walls, there_and_back,
                    write_mcap, write_metadata)
from survey_pipeline import mcap_lite
from survey_pipeline.map_prep import load


def _messages():
    return [("/a", "x/msg/A", 10, b"one"), ("/b", "x/msg/B", 11, b"two"),
            ("/a", "x/msg/A", 12, b"three")]


@pytest.mark.parametrize("chunk_size", [1, 1 << 20])
def test_reads_messages_in_order_by_topic(tmp_path, chunk_size):
    path = tmp_path / "x.mcap"
    write_mcap(path, _messages(), chunk_size=chunk_size)
    with open(path, "rb") as handle:
        got = [(c.topic, m.log_time, m.data) for _, c, m in
               mcap_lite.make_reader(handle).iter_messages(topics=["/a"])]
    assert got == [("/a", 10, b"one"), ("/a", 12, b"three")]
    with open(path, "rb") as handle:
        reader = mcap_lite.make_reader(handle)
        assert len(list(reader.iter_messages())) == 3
        assert not reader.truncated


def test_a_bag_cut_short_reads_up_to_the_cut(tmp_path):
    whole = tmp_path / "whole.mcap"
    write_mcap(whole, _messages(), chunk_size=1, footer=False)
    data = whole.read_bytes()
    cut = tmp_path / "cut.mcap"
    cut.write_bytes(data[:-5])                 # half of the last chunk
    with open(cut, "rb") as handle:
        reader = mcap_lite.make_reader(handle)
        got = [m.data for _, _, m in reader.iter_messages()]
    assert got == [b"one", b"two"]
    assert reader.truncated


def test_not_an_mcap(tmp_path):
    path = tmp_path / "x.mcap"
    path.write_bytes(b"#ROSBAG V2.0\n")
    with open(path, "rb") as handle, pytest.raises(mcap_lite.McapError):
        list(mcap_lite.make_reader(handle).iter_messages())


@pytest.mark.skipif(importlib.util.find_spec("zstandard") is not None,
                    reason="zstandard is installed here")
def test_compressed_chunks_without_the_module_say_so(tmp_path):
    path = tmp_path / "x.mcap"
    write_mcap(path, _messages(), compression="zstd")
    with open(path, "rb") as handle, pytest.raises(mcap_lite.McapError, match="zstandard"):
        list(mcap_lite.make_reader(handle).iter_messages())


def test_bag_files_and_metadata(tmp_path):
    bag = tmp_path / "bag"
    bag.mkdir()
    for name in ("bag_10.mcap", "bag_2.mcap", "bag_0.mcap"):
        (bag / name).write_bytes(b"")
    assert [p.name for p in mcap_lite.bag_files(bag)] == ["bag_0.mcap", "bag_2.mcap", "bag_10.mcap"]
    write_metadata(bag, {"/livox/lidar": 5323, "/Odometry": 5321})
    assert mcap_lite.metadata_counts(bag) == {"/livox/lidar": 5323, "/Odometry": 5321}
    assert mcap_lite.metadata_counts(tmp_path / "nowhere") == {}


def test_survey_bag_reads_a_synthetic_bag_through_it(tmp_path):
    """The vendored survey_bag.py, on mcap_lite, puts every return where the
    scene put it -- in the raw (pitched) frame -- and the lidar where it was."""
    sb = load()["sb"]
    survey = Survey(room_walls(), there_and_back(20), pitch_deg=4.0, rays=2000)
    path = tmp_path / "bag.mcap"
    write_mcap(path, survey.messages())
    traj = sb.read_trajectory(path)
    assert len(traj.stamps) == 20
    scans = list(sb.read_scans(path, traj, np.eye(3)))
    assert len(scans) == 20
    for (index, ends, position, rotation), (_, local, raw) in zip(scans, survey.scans, strict=True):
        keep = np.einsum("ij,ij->i", local, local) >= 0.25
        assert np.allclose(ends, raw[keep], atol=1e-4)
        origin_raw = survey.P @ (np.array([*survey.path_xy[index], 0.45]))
        assert np.allclose(position, origin_raw, atol=1e-6)
        assert np.allclose(rotation, survey.P, atol=1e-9)
    assert np.allclose(LIDAR_IN_BODY, sb.LIDAR_IN_BODY)


def test_custom_msg_matches_the_root_tests_layout():
    sb = load()["sb"]
    local = np.array([[1.0, 2.0, 3.0], [-4.5, 0.25, 1.5]])
    timebase, points = sb.parse_custom_msg(custom_msg_cdr(1_794_215_441_187_266_917, local))
    assert timebase == 1_794_215_441_187_266_917
    assert np.allclose(points["x"], [1.0, -4.5]) and np.allclose(points["z"], [3.0, 1.5])


def test_bag_start_is_the_statistics_else_the_earliest_front_message(tmp_path):
    from bagkit import add_statistics
    path = tmp_path / "b.mcap"
    msgs = [("/a", "x/msg/Y", 1_000 + i, b"\x00\x01\x00\x00") for i in range(5)]
    msgs.insert(2, ("/b", "x/msg/Y", 900, b"\x00\x01\x00\x00"))   # out of order, earliest
    write_mcap(path, msgs)
    assert mcap_lite.statistics_start_time(path) is None          # no summary
    assert mcap_lite.bag_start_ns(path) == 900
    add_statistics(path, 900)
    assert mcap_lite.statistics_start_time(path) == 900 and mcap_lite.bag_start_ns(path) == 900
    # the summary does not disturb a front-to-back read
    with open(path, "rb") as handle:
        assert len(list(mcap_lite.Reader(handle).iter_messages())) == 6
    cut = tmp_path / "cut.mcap"
    cut.write_bytes(path.read_bytes()[:-20])                      # killed recorder: no footer
    assert mcap_lite.statistics_start_time(cut) is None and mcap_lite.bag_start_ns(cut) == 900
