"""The run's spoken lines (door prompts, schema 0.0.43): which clip each line
plays, and the rules for speaking one.

THE CLIPS. A run carries the backend's clip id for each line it has ready
(START_MISSION `voice_lines`: {"door_ask" | "door_thanks" | "excuse_me" |
"battery_return" | "battery_swap" | "resume_warning": clip_id}). `prefetch` fetches them in the background through
audio_clips.fetch_clip_pcm (cached on the device, so after the first run a
clip is a disk read), offloaded, never delaying the run's first step. A line
with no clip, or whose clip has not arrived or failed, plays the built-in:
robot_bridge/voice_lines/<key>.pcm (24 kHz s16le mono, rendered by the root
repo's tools/voice_lines/render.py). A missing built-in is skipped with a
warning, never raised. `clear` (run end) goes back to the built-ins.

SPEAKING (§6.5). DobotAdapter.speak_pcm streams; a second call would end the
first (its generation). So a line:
  * is never said under the E-Stop latch;
  * finding speech already playing (a SPEAK step, an announcement, a
    greeting) waits up to `wait_s` for it to end, then plays -- or, still
    playing, is skipped (False). wait_s 0 skips at once (excuse_me);
  * plays with its own cancel token, so `stop` -- the end of a door wait --
    cuts only this line, never someone else's clip (stop_speaking would).
Lines play at the robot's speak volume (the last SPEAK / SET_SPEAK_VOLUME).
"""
from __future__ import annotations

import asyncio
import logging
import os
import time
from typing import Awaitable, Callable, Dict, Optional, Set

from audio_clips import CLIP_ID_RE

logger = logging.getLogger("robot_bridge.voice_lines")

# shared.schemas.sites.VOICE_LINE_KEYS, kept here so a device whose shared/ is
# older still imports this module.
# "stairs_help" (the stairs controller's call for help, 2026-12-10) is this
# bridge's own until shared/schemas/sites.py learns it: a run may carry a clip
# for it like the door lines, and the built-in plays otherwise.
# Battery return (0.0.46) adds battery_return (walking home), battery_swap (at
# home) and resume_warning (before a continued part).
VOICE_LINE_KEYS = ("door_ask", "door_thanks", "excuse_me", "stairs_help", "battery_return", "battery_swap", "resume_warning")
DEFAULT_BUILTIN_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "voice_lines")
# How often a line waiting for other speech looks again.
SPEECH_POLL_S = 0.1
# The spec's SPEECH_WAIT_S: how long a door line waits for other speech.
SPEECH_WAIT_S = 3.0


class VoiceLines:
    def __init__(
        self,
        adapter,
        fetch: Optional[Callable[[str], bytes]],
        builtin_dir: str = DEFAULT_BUILTIN_DIR,
        clock: Callable[[], float] = time.monotonic,
        estop_active: Callable[[], bool] = lambda: False,
        volume: Callable[[], float] = lambda: 1.0,
        sleep: Callable[[float], Awaitable[None]] = asyncio.sleep,
    ) -> None:
        self._adapter = adapter
        self._fetch = fetch
        self._builtin_dir = builtin_dir
        self._clock = clock
        self._estop_active = estop_active
        self._volume = volume
        self._sleep = sleep
        self._clips: Dict[str, bytes] = {}
        self._builtins: Dict[str, bytes] = {}
        self._missing_logged: Set[str] = set()
        # Bumped by clear(): a fetch for an earlier run lands nowhere.
        self._generation = 0
        self._fetches: Set[asyncio.Task] = set()
        # The cancel token of the line being said (or waiting to be), if any.
        self._token: Optional[asyncio.Event] = None

    # -- the clips -----------------------------------------------------------

    def prefetch(self, clip_ids) -> None:
        """Fetch the run's clips in the background. Bad input is logged and
        ignored: every line then plays its built-in."""
        if clip_ids is None:
            return
        if not isinstance(clip_ids, dict):
            logger.warning("the run's voice_lines are not an object; the built-in lines will play")
            return
        if self._fetch is None:
            return
        generation = self._generation
        for key, clip_id in clip_ids.items():
            if key not in VOICE_LINE_KEYS:
                logger.info("voice line %r is not one this bridge speaks; ignored", key)
                continue
            if not isinstance(clip_id, str) or not CLIP_ID_RE.match(clip_id):
                logger.warning("voice line %s: bad clip id %r; the built-in will play", key, clip_id)
                continue
            task = asyncio.ensure_future(self._fetch_one(generation, key, clip_id))
            self._fetches.add(task)
            task.add_done_callback(self._fetches.discard)

    async def _fetch_one(self, generation: int, key: str, clip_id: str) -> None:
        try:
            pcm = await asyncio.to_thread(self._fetch, clip_id)
        except Exception as exc:  # noqa: BLE001 -- a missing clip is the built-in, never an error
            logger.warning("voice line %s: clip %s could not be fetched (%s); the built-in will play",
                           key, clip_id, exc)
            return
        if generation != self._generation:
            return  # the run has ended
        if not pcm:
            logger.warning("voice line %s: clip %s is empty; the built-in will play", key, clip_id)
            return
        self._clips[key] = bytes(pcm)
        logger.info("voice line %s: clip %s ready (%.1f s)", key, clip_id, len(pcm) / 48000.0)

    async def wait_prefetched(self) -> None:
        """For tests and shutdown: every fetch in flight has finished."""
        while self._fetches:
            await asyncio.gather(*list(self._fetches), return_exceptions=True)

    def clear(self) -> None:
        """Back to the built-ins (a run has ended)."""
        self._generation += 1
        self._clips = {}

    def _builtin(self, key: str) -> bytes:
        cached = self._builtins.get(key)
        if cached is not None:
            return cached
        path = os.path.join(self._builtin_dir, f"{key}.pcm")
        try:
            with open(path, "rb") as handle:
                data = handle.read()
        except OSError as exc:
            if key not in self._missing_logged:
                self._missing_logged.add(key)
                logger.warning("voice line %s: no built-in clip at %s (%s); it is skipped", key, path, exc)
            return b""
        self._builtins[key] = data
        return data

    def clip_for(self, key: str) -> bytes:
        return self._clips.get(key) or self._builtin(key)

    # -- speaking --------------------------------------------------------------

    @property
    def playing(self) -> bool:
        """A line is being said, or waiting for other speech to end."""
        return self._token is not None

    async def say(self, key: str, *, wait_s: float = 0.0, ignore_estop: bool = False,
                  pcm: Optional[bytes] = None) -> bool:
        """Say line `key`. True once it has played to the end; False when it
        was not said (E-Stop, no clip, other speech still playing after
        `wait_s`, the speaker failing) or was stopped.

        `ignore_estop`: the stairs controller's call for help, which must be
        heard exactly while an E-Stop is latched on a flight (spec 2026-12-10
        section 7). Nothing else passes it.

        `pcm`: a clip taken earlier (clip_for), said even after clear()."""
        def stopped_by_estop() -> bool:
            return not ignore_estop and self._estop_active()

        if stopped_by_estop():
            return False
        pcm = pcm if pcm else self.clip_for(key)
        if not pcm:
            return False
        token = asyncio.Event()
        if self._token is not None:
            self._token.set()  # one line at a time: the newer one speaks
        self._token = token
        try:
            if getattr(self._adapter, "speaking", False):
                deadline = self._clock() + max(0.0, wait_s)
                while getattr(self._adapter, "speaking", False):
                    if token.is_set():
                        return False
                    if not self._clock() < deadline:
                        logger.info("voice line %s skipped: other speech is still playing", key)
                        return False
                    await self._sleep(SPEECH_POLL_S)
            if token.is_set() or stopped_by_estop():
                return False
            try:
                await self._adapter.speak_pcm(pcm, volume=self._volume_now(), cancel=token)
            except Exception:  # noqa: BLE001 -- a line never breaks the walk
                logger.exception("voice line %s could not be said", key)
                return False
            return not token.is_set()
        finally:
            if self._token is token:
                self._token = None

    def _volume_now(self) -> float:
        try:
            return float(self._volume())
        except Exception:  # noqa: BLE001
            return 1.0

    def stop(self) -> None:
        """Cut the line being said (or about to be), and nothing else."""
        if self._token is not None:
            self._token.set()


__all__ = ["DEFAULT_BUILTIN_DIR", "SPEECH_WAIT_S", "VOICE_LINE_KEYS", "VoiceLines"]
