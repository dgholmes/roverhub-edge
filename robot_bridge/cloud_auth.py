"""The bridge's device key, for the cloud's REST endpoints and its broker.

With sign-in on, the backend accepts a bridge only by the key listed for its
robot in the backend's DEVICE_KEYS (`robot_id:key`). The bridge sends the same
key as CLOUD_API_KEY: as a Bearer token on its three REST calls (snapshots, run
events, Speak clips) and as its broker password, with its robot_id as the
username. Empty means sign-in is off and nothing is sent, as before.
"""
from __future__ import annotations

from typing import Dict


def auth_headers(api_key: str) -> Dict[str, str]:
    return {"Authorization": f"Bearer {api_key}"} if api_key else {}


def describe_refusal(code: int) -> str:
    """A readable reason for a 401/403 from the cloud, which otherwise reads as
    a broken backend rather than a missing or wrong key."""
    if code == 401:
        return "the cloud wants a device key: set CLOUD_API_KEY to this robot's key in the backend's DEVICE_KEYS"
    if code == 403:
        return "the cloud refused this device key: CLOUD_API_KEY does not match this robot's entry in DEVICE_KEYS"
    return ""
