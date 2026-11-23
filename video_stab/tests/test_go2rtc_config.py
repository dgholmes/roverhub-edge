"""deploy/go2rtc.yaml's steady streams against what runs them and what routes
to them, read as text (no YAML dependency): a renamed stream, a moved script or
an API leaving loopback fails here rather than on a device."""
import re
from pathlib import Path

import pytest

from steady_stream import parse_args

EDGE = Path(__file__).resolve().parents[2]
CONFIG = (EDGE / "deploy" / "go2rtc.yaml").read_text(encoding="utf-8")
RELAY = (EDGE / "robot_bridge" / "video_relay.py").read_text(encoding="utf-8")


def _stream(name: str) -> str:
    match = re.search(r'^  {}: "?(.*?)"?$'.format(re.escape(name)), CONFIG, re.M)
    assert match, "no {} stream in deploy/go2rtc.yaml".format(name)
    return match.group(1)


def test_steady_suffix_matches_the_bridges_routing():
    assert re.search(r'^STEADY_SUFFIX = "_steady"$', RELAY, re.M)


@pytest.mark.parametrize("camera", ["front", "back"])
def test_each_camera_has_a_steady_exec_stream_that_parses(camera):
    source = _stream(camera + "_steady")
    command, _, options = source.partition("#")
    assert command.startswith("exec:/usr/bin/python3 ")
    # go2rtc splits on spaces, with no shell: what steady_stream.py would get.
    argv = command[len("exec:"):].split()
    script = argv[1].replace("${EDGE_PATH:/home/rover/roverhub/roverhub-edge}", str(EDGE))
    assert Path(script) == EDGE / "video_stab" / "steady_stream.py"
    assert "{output}" in argv
    args = parse_args([a.replace("{output}", "rtsp://127.0.0.1:8554/abc") for a in argv[2:]])
    # From go2rtc's own loopback restream, never the robot directly: one RTSP
    # session per camera on the robot however many consumers there are.
    assert args.src == "rtsp://127.0.0.1:8554/" + camera
    assert "killsignal=15" in options.split("#")


def test_api_and_rtsp_stay_on_loopback():
    # The API is unauthenticated and can add exec: sources: never off-host.
    assert re.search(r'^api:\n(?:  #.*\n)*  listen: "127\.0\.0\.1:1984"', CONFIG, re.M)
    assert re.search(r'^rtsp:\n(?:  #.*\n)*  listen: "127\.0\.0\.1:8554"', CONFIG, re.M)
