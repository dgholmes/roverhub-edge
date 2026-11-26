"""Each processed frame's tracked people, to the bridge on this device, for
Greeter mode (robot_bridge/greeter.py, schema 0.0.36, guide 19).

Perception may not import the bridge (tests/test_isolation.py), and its MQTT
goes to the cloud broker, which Greeter mode must not depend on. So: one JSON
datagram per processed frame to 127.0.0.1:PERCEPTION_PEOPLE_FEED_PORT (default
47811, the bridge's GREETER_PEOPLE_PORT), loopback only, fire and forget --
also when nobody is seen, so the bridge reads silence as "perception is not
running", never as "nobody there":

    {"v": 1, "source": "<per-process id>", "at": <frame time, unix s>,
     "camera": "front",
     "people": [{"track_id": "t3", "bbox": [x, y, w, h], "confidence": 0.9,
                 "keypoints": [[x, y, conf] x 17] | null}]}

`source` changes with every process start, because the tracker's ids start
again at t1: the bridge keys its cooldowns on (source, track_id). Nothing here
ever blocks or raises into the pipeline: with no bridge listening the datagram
is simply dropped.
"""
from __future__ import annotations

import json
import logging
import socket
import uuid
from typing import Iterable, Optional

log = logging.getLogger(__name__)

DEFAULT_PORT = 47811
VERSION = 1
# The pose batch tops out at 4 people, and a datagram stays far under 64 KB.
MAX_PEOPLE = 16


def encode(source: str, at: float, camera: str, people: Iterable) -> bytes:
    """`people`: shared.schemas.detection.Detection with track_id set."""
    out = []
    for det in list(people)[:MAX_PEOPLE]:
        out.append({
            "track_id": det.track_id or "",
            "bbox": [round(float(v), 5) for v in det.bbox],
            "confidence": round(float(det.confidence), 4),
            "keypoints": None if det.keypoints is None
            else [[round(float(x), 5), round(float(y), 5), round(float(c), 4)] for x, y, c in det.keypoints],
        })
    return json.dumps({"v": VERSION, "source": source, "at": float(at), "camera": camera,
                       "people": out}, separators=(",", ":")).encode("utf-8")


class PeopleFeed:
    def __init__(self, port: int = DEFAULT_PORT, host: str = "127.0.0.1", sock: Optional[object] = None) -> None:
        self.address = (host, port)
        self.source = uuid.uuid4().hex[:12]
        self._sock = sock if sock is not None else socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._warned = False

    def send(self, at: float, camera: str, people: Iterable) -> None:
        try:
            self._sock.sendto(encode(self.source, at, camera, people), self.address)
        except OSError as exc:
            # ECONNREFUSED from a previous datagram nobody received, and the
            # like: the bridge is not listening. Said once.
            if not self._warned:
                self._warned = True
                log.info("people feed to %s:%s not delivered (%s); carrying on", *self.address, exc)

    def close(self) -> None:
        try:
            self._sock.close()
        except OSError:
            pass
