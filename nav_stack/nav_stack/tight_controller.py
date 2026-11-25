"""The TIGHT-SPACE controller, FollowPathTight (2026-11-24), kept free of ROS.

WHY TWO CONTROLLERS. On 2026-11-24 19:34 (Pictlab, rover-jetson, NAV_REVERSE
and NAV_STRAFE on) the walk completed all 7 waypoints with no takeover in
2:15, the best of the day -- but MPPI, given Omni and a negative vx_min, used
them for CRUISING: a sideways ask on 33-68 % of every leg, the angle between
heading and motion 16-47 deg on average (p90 up to 103 deg: partly
backwards), 17 s of reverse asks in a run with nothing tight, a turnaround at
a waypoint done by backing and sidestepping, and an S-shaped +-0.2 m snake in
the corridor (13 left/right switches on a 9 m leg)
(docs/research-notes/_inbox/2026-11-24-pictlab-sideways-on-completes-but-
crabs.png, root repo). The robot sees best forwards -- the lidar is pitched
nose-down and the front scan is the long one -- so crabbing is also the less
safe way to walk. Sideways and reverse are wanted in tight spots only.

So controller_server gets two MPPI instances whenever reverse:=true or
strafe:=true:
  FollowPath       controller_mppi.yaml exactly: DiffDrive, vx_min 0,
                   vy_max 0. Every walk, by default.
  FollowPathTight  the same MPPI, plus what config/reverse.yaml and
                   config/strafe.yaml switch on (they now key FollowPathTight,
                   not FollowPath): Omni, vy_max 0.25, PathAngleCritic 0.46,
                   vx_min -0.12, as switched.
The bridge chooses between them while a goal runs, on the topic
SELECTOR_TOPIC (std_msgs/String, "FollowPath" or "FollowPathTight"), read by
the ControllerSelector in both behaviour trees; it also names FollowPathTight
in the FollowPath action goals of its stuck-recovery walks. With both
switches off FollowPathTight is not loaded at all, and the stack is exactly
the one-controller stack it was.

This module writes the base of FollowPathTight: a copy of controller_mppi.yaml's
FollowPath under the new name, and controller_plugins naming both. Rendered
from controller_mppi.yaml at every launch, not kept as a second copy in
config/, so that the two cannot drift: a retune of MPPI reaches both
controllers. reverse.yaml and strafe.yaml are loaded after it.
"""
from __future__ import annotations

import copy
import os
from pathlib import Path

import yaml

NORMAL = "FollowPath"
TIGHT = "FollowPathTight"
# The bridge publishes here; the ControllerSelector in behavior_trees/ reads
# it. Humble 1.1.20's ControllerSelector subscribes KeepLast(1), RELIABLE,
# TRANSIENT_LOCAL (nav2_behavior_tree/plugins/action/controller_selector_node.cpp
# at tag 1.1.20; the installed header on rover-jetson matches): a VOLATILE or
# BEST_EFFORT publisher is QoS-incompatible and is never heard.
SELECTOR_TOPIC = "/controller_selector"
RENDERED_NAME = "controller_tight.rendered.yaml"
# FollowPath's turn-first wrapper (controller_mppi.yaml) and the keys only it
# reads -- Humble 1.1.20's libnav2_rotation_shim_controller.so, read on
# rover-jetson 2026-11-25.
SHIM_PLUGIN = "nav2_rotation_shim_controller::RotationShimController"
SHIM_KEYS = ("primary_controller", "angular_dist_threshold", "angular_disengage_threshold",
             "forward_sampling_distance", "rotate_to_heading_angular_vel",
             "max_angular_accel", "simulate_ahead_time", "rotate_to_goal_heading",
             "closed_loop")


def tight_wanted(reverse_on: bool, strafe_on: bool) -> bool:
    """FollowPathTight exists exactly when it would differ from FollowPath."""
    return reverse_on or strafe_on


def render_tight_base(mppi: dict) -> dict:
    """controller_mppi.yaml's tree -> the parameter tree that adds
    FollowPathTight to controller_server: controller_plugins [FollowPath,
    FollowPathTight] and FollowPathTight a deep copy of FollowPath. Nothing
    else: FollowPath, the checkers and controller_frequency stay where
    nav2_quad.yaml and controller_mppi.yaml put them.

    Refuses a tree whose FollowPath is not MPPI: the tight controller is
    MPPI's Omni and vx_min, which Regulated Pure Pursuit does not have.

    Since 2026-11-25 FollowPath is the rotation shim in front of MPPI
    (controller_mppi.yaml, "TURN FIRST, THEN WALK"). FollowPathTight is MPPI
    alone: its plugin is the shim's primary_controller and the shim's own
    keys are dropped. In a tight spot the turn-first check would refuse the
    very turns the sideways and reverse moves exist to avoid.
    """
    try:
        follow = mppi["controller_server"]["ros__parameters"][NORMAL]
    except (KeyError, TypeError):
        raise ValueError(f"no controller_server {NORMAL} to copy into {TIGHT}") from None
    tight = copy.deepcopy(follow)
    if SHIM_PLUGIN in str(tight.get("plugin", "")):
        tight["plugin"] = tight.get("primary_controller")
        for key in SHIM_KEYS:
            tight.pop(key, None)
    if "MPPIController" not in str(tight.get("plugin", "")):
        raise ValueError(f"{TIGHT} is MPPI; {NORMAL} here is {follow.get('plugin')!r}")
    return {"controller_server": {"ros__parameters": {
        "controller_plugins": [NORMAL, TIGHT],
        TIGHT: tight,
    }}}


def write_tight_base(mppi_path: str | os.PathLike, cache_dir: str | os.PathLike) -> str:
    """Render the FollowPathTight base from controller_mppi.yaml into
    cache_dir and return its path (rewritten on every launch, kept so it can
    be read after the fact, like the rendered obstacle overlay)."""
    mppi = yaml.safe_load(Path(mppi_path).read_text(encoding="utf-8"))
    rendered = render_tight_base(mppi)
    out = Path(cache_dir) / RENDERED_NAME
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(f"# GENERATED by nav.launch.py from {mppi_path}: {TIGHT}, the tight-space\n"
                   f"# controller (nav_stack/tight_controller.py). Do not edit.\n"
                   + yaml.safe_dump(rendered, sort_keys=False), encoding="utf-8")
    return str(out)
