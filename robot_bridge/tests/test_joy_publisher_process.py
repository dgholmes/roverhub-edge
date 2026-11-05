"""The /joy child process: only its pure parts run here.

The DDS half needs cyclonedds, which exists only on the edge devices, so what is
pinned is the line protocol -- above all that an unsafe frame is refused and
that importing the module never pulls cyclonedds into the bridge.
"""
import json

from joy_mapping import joy_frame
from joy_publisher_process import parse_frame_line


def test_a_valid_frame_line_parses():
    axes, buttons = joy_frame(0.3, 0.5, 0.0)
    assert parse_frame_line(json.dumps({"axes": axes, "buttons": buttons})) == (axes, buttons)


def test_an_unsafe_frame_is_refused_not_published():
    axes, buttons = joy_frame(0.3, 0.5, 0.0)
    buttons[1] = 1
    assert isinstance(parse_frame_line(json.dumps({"axes": axes, "buttons": buttons})), str)


def test_a_frame_with_a_stray_axis_is_refused():
    axes, buttons = joy_frame(0.0, 0.0, 0.0)
    axes[4] = 0.5
    assert isinstance(parse_frame_line(json.dumps({"axes": axes, "buttons": buttons})), str)


def test_garbage_is_refused():
    assert isinstance(parse_frame_line("not json"), str)
    assert isinstance(parse_frame_line(json.dumps({"axes": [0.0]})), str)
    assert isinstance(parse_frame_line(json.dumps([1, 2])), str)
    assert isinstance(parse_frame_line(json.dumps({"axes": "x", "buttons": "y"})), str)
    assert isinstance(parse_frame_line(json.dumps({"axes": [None] * 8, "buttons": [0] * 11})), str)


def test_importing_the_module_does_not_import_cyclonedds():
    import importlib
    import sys

    importlib.import_module("joy_publisher_process")
    assert "cyclonedds" not in sys.modules
