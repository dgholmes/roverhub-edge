"""One log line per step of an E-Stop, stamped on CLOCK_MONOTONIC.

WHY THIS EXISTS. E-Stop's physical stop time had never been measured (M1.3):
scripts/estop_stop_time.py records rt/lower/state beside the live bridge and
needs to know, on the SAME clock as its samples, when the bridge received the
ESTOP and when it told the robot. journald's own timestamp is the time journald
read the line, and the system clock is stepped by NTP and by clock_setter, so
neither is the clock to measure on. CLOCK_MONOTONIC is one clock for every
process on the device, so a mark here and a DDS sample stamped in the script
compare directly.

The format is a contract with scripts/estop_stop_time.py (MARK_RE there); a
test parses this module's output with that regex. Change both together.

Logging only: nothing here may raise into the E-Stop path.
"""

from __future__ import annotations

import logging
import time

ESTOP_MARK_FORMAT = "estop timing: %s mono=%.6f id=%s"

# The marks, in the order an E-Stop normally passes them.
RECEIVED = "received"                    # main.py, MQTT thread, on receipt
HANDLED = "handled"                      # command_sender, event loop picked it up
EARLY_CUTS_DONE = "early_cuts_done"      # tracked motions cancelled + drive stopped
SDK_EMERGENCY_SENT = "sdk_emergency_sent"          # adapter, just before set_target_state
# Since 2026-12-10 the Nav2 cancel starts once `emergency` has been handed to
# the stop executor, so nav2_cancel_done normally lands a few ms after
# sdk_emergency_sent and before sdk_emergency_returned (it used to wait for
# set_state's 2 s settle). Never before sdk_emergency_sent.
NAV2_CANCEL_DONE = "nav2_cancel_done"    # the Nav2 goal cancel went to the relay
SDK_EMERGENCY_RETURNED = "sdk_emergency_returned"  # the robot reported the state reached
SDK_EMERGENCY_FAILED = "sdk_emergency_failed"      # the call raised or reported failure


def mark(logger: logging.Logger, name: str, command_id: str = "-") -> None:
    try:
        logger.info(ESTOP_MARK_FORMAT, name, time.monotonic(), command_id or "-")
    except Exception:  # noqa: BLE001 -- a log line must never cost an E-Stop
        pass
