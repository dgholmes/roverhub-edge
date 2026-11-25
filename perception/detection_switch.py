"""Whether AI detection runs, and which detectors.

Perception holds about 2.6 GB and part of the GPU whenever it runs (measured
on rover-jetson, 2026-11-25), so it can be off. Two files decide, both in
~/.local/state/roverhub/ beside the bridge's other state, both read here and
written by the bridge (perception may not import the bridge:
tests/test_isolation.py):

  detection.json    the operator's setting, kept across reboots:
                      {"enabled": true | false, "detectors": ["base.fall", ...]}
                    Either key may be left out: enabled defaults to true,
                    detectors to all of them. No file is "on, everything",
                    which is how perception ran before this existed.
                    (DETECTION_SETTING_FILE)
  detection.pause   a survey's hold (robot_bridge/survey_controller.py): there
                    for as long as a survey records or is being processed,
                    because FAST-LIO2 needs the memory. Its first line is
                    boot_id=<this boot>; a hold left by an earlier boot is
                    ignored, so a reboot mid-survey never keeps detection off.
                    (DETECTION_PAUSE_FILE)

Detection is on when the setting says so and no survey holds it. The hold
changes nothing in the setting, so detection comes back as it was. A Switch
keeps the two apart -- `on` (does it run) and `enabled` (what the operator
chose) -- so a status can say "on, but held by a survey" (PerceptionStatus.
enabled / selected / off_reason, schema 0.0.31).

The bridge writes detection.json when the console sends SET_DETECTION
(robot_bridge/detection_setting.py); editing it by hand still works.

What "off" does is main.py's: no model is loaded and no camera is read; the
service waits, publishing a status in which no detector is running. A change
while it runs ends the process, and the unit's Restart=always starts it in
the new state -- the only way to be sure the memory is given back.

A detector brings what it needs: a fall needs a pose, a pose needs a person.
A detector id nobody knows is ignored. A setting that names no usable
detector is off.

A setting that cannot be used (not JSON, wrong types) is logged and read as
no setting: detection runs as before. A HOLD that cannot be read still holds:
during a survey the safe side is off.

Stdlib only. Never raises.
"""
from __future__ import annotations

import json
import logging
import os
from dataclasses import dataclass
from typing import FrozenSet, Mapping, Optional

SETTING_FILE = "~/.local/state/roverhub/detection.json"
SETTING_ENV = "DETECTION_SETTING_FILE"
PAUSE_FILE = "~/.local/state/roverhub/detection.pause"
PAUSE_ENV = "DETECTION_PAUSE_FILE"
BOOT_ID_FILE = "/proc/sys/kernel/random/boot_id"
BOOT_ID_ENV = "DETECTION_BOOT_ID_FILE"

# In the order the status lists them (pipeline.DETECTORS).
ALL_DETECTORS = ("base.person", "base.pose", "base.fall")
NEEDS = {"base.fall": "base.pose", "base.pose": "base.person"}

# The reasons each detector's line in a status carries; the console shows
# them as they are.
OFF_BY_OPERATOR = "switched off"
OFF_FOR_SURVEY = "off during a survey"
# The same two as PerceptionStatus.off_reason (shared DetectionOffReason, 0.0.31).
SWITCHED_OFF = "switched_off"
HELD_FOR_SURVEY = "survey"

log = logging.getLogger("perception.detection_switch")


@dataclass(frozen=True)
class Switch:
    on: bool
    # Why it is off (OFF_BY_OPERATOR / OFF_FOR_SURVEY); None when on.
    reason: Optional[str]
    # The setting's detectors, with what each needs: the ones that run when
    # on, and the ones that will when it is on again.
    detectors: FrozenSet[str]
    # The operator's setting, apart from a survey's hold: held by a survey,
    # `on` is false but `enabled` stays what the operator chose. A setting
    # that names no usable detector is not enabled.
    enabled: bool = True
    # Why it is off, as PerceptionStatus.off_reason says it (SWITCHED_OFF /
    # HELD_FOR_SURVEY); None when on.
    off_reason: Optional[str] = None


def _path(env: Optional[Mapping[str, str]], key: str, default: str) -> str:
    env = os.environ if env is None else env
    return os.path.expanduser((env.get(key) or "").strip() or default)


def setting_path(env: Optional[Mapping[str, str]] = None) -> str:
    return _path(env, SETTING_ENV, SETTING_FILE)


def pause_path(env: Optional[Mapping[str, str]] = None) -> str:
    return _path(env, PAUSE_ENV, PAUSE_FILE)


def with_needs(chosen) -> FrozenSet[str]:
    """The known detectors among `chosen`, plus everything they need."""
    out = set()
    for detector in chosen:
        while detector in ALL_DETECTORS and detector not in out:
            out.add(detector)
            detector = NEEDS.get(detector)
    return frozenset(out)


def _setting(env: Optional[Mapping[str, str]]) -> tuple:
    """(enabled, detectors) from detection.json; (True, all) without a usable one."""
    everything = (True, frozenset(ALL_DETECTORS))
    where = setting_path(env)
    try:
        with open(where, "rb") as handle:
            raw = handle.read()
    except FileNotFoundError:
        return everything
    except OSError as exc:
        log.error("cannot read the detection setting %s (%s): detection runs as if there were none", where, exc)
        return everything
    try:
        doc = json.loads(raw.decode("utf-8"))
    except ValueError:
        log.error("the detection setting %s is not JSON: detection runs as if there were none", where)
        return everything
    enabled = doc.get("enabled", True) if isinstance(doc, dict) else None
    chosen = doc.get("detectors") if isinstance(doc, dict) else None
    if not isinstance(enabled, bool) or not (
            chosen is None or (isinstance(chosen, list) and all(isinstance(d, str) for d in chosen))):
        log.error("the detection setting %s is not {\"enabled\": bool, \"detectors\": [ids]}: "
                  "detection runs as if there were none", where)
        return everything
    return enabled, (frozenset(ALL_DETECTORS) if chosen is None else with_needs(chosen))


def _held(env: Optional[Mapping[str, str]]) -> bool:
    """A survey holds detection off: the pause file exists and is not an
    earlier boot's. Anything that cannot be read counts as held."""
    where = pause_path(env)
    try:
        with open(where, "r", encoding="utf-8", errors="replace") as handle:
            first = handle.readline().strip()
    except FileNotFoundError:
        return False
    except OSError as exc:
        log.error("cannot read the survey's detection hold %s (%s): keeping detection off", where, exc)
        return True
    if not first.startswith("boot_id="):
        return True
    try:
        with open(_path(env, BOOT_ID_ENV, BOOT_ID_FILE), "r", encoding="utf-8") as handle:
            this_boot = handle.read().strip()
    except OSError:
        return True
    written_by = first[len("boot_id="):].strip()
    return not written_by or not this_boot or written_by == this_boot


def read(env: Optional[Mapping[str, str]] = None) -> Switch:
    enabled, detectors = _setting(env)
    if not enabled or not detectors:
        return Switch(False, OFF_BY_OPERATOR, detectors, enabled=False, off_reason=SWITCHED_OFF)
    if _held(env):
        return Switch(False, OFF_FOR_SURVEY, detectors, enabled=True, off_reason=HELD_FOR_SURVEY)
    return Switch(True, None, detectors)
