"""voice_lines.py (door prompts, 0.0.43): the run's clips, the built-ins they
fall back to, and the speech rules (never over another clip, never under the
E-Stop, stop() cuts only its own line)."""
import asyncio
import os


import voice_lines
from voice_lines import VoiceLines

CLIP = "voice-12345678-1234-1234-1234-123456789abc.pcm"


class FakeSpeaker:
    """speak_pcm/speaking as DobotAdapter has them: a clip plays until its
    `release` event is set, or its cancel token is."""

    def __init__(self):
        self.played = []
        self.cancelled = []
        self._playing = 0
        self.release = asyncio.Event()
        self.release.set()  # by default a clip ends at once
        self.volume = None

    @property
    def speaking(self):
        return self._playing > 0

    async def speak_pcm(self, pcm, volume=1.0, cancel=None):
        if cancel is not None and cancel.is_set():
            return 0
        self.played.append(pcm)
        self.volume = volume
        self._playing += 1
        try:
            while not self.release.is_set():
                if cancel is not None and cancel.is_set():
                    self.cancelled.append(pcm)
                    return 1
                await asyncio.sleep(0)
            return 3
        finally:
            self._playing -= 1


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def _lines(tmp_path, speaker=None, fetch=None, **kwargs):
    for key in ("door_ask", "door_thanks", "excuse_me"):
        (tmp_path / f"{key}.pcm").write_bytes(f"builtin-{key}".encode())
    clock = Clock()

    async def sleep(seconds):
        clock.t += seconds
        await asyncio.sleep(0)

    lines = VoiceLines(speaker or FakeSpeaker(), fetch or (lambda clip_id: b"fetched-" + clip_id.encode()),
                       builtin_dir=str(tmp_path), clock=clock, sleep=sleep, **kwargs)
    return lines, clock


async def _settle():
    for _ in range(20):
        await asyncio.sleep(0)


async def test_the_built_in_plays_without_a_prefetch(tmp_path):
    speaker = FakeSpeaker()
    lines, _ = _lines(tmp_path, speaker)
    assert await lines.say("door_ask") is True
    assert speaker.played == [b"builtin-door_ask"]


async def test_a_prefetched_clip_is_preferred(tmp_path):
    speaker = FakeSpeaker()
    lines, _ = _lines(tmp_path, speaker)
    lines.prefetch({"door_ask": CLIP})
    await lines.wait_prefetched()
    assert await lines.say("door_ask") is True
    assert await lines.say("door_thanks") is True
    assert speaker.played == [b"fetched-" + CLIP.encode(), b"builtin-door_thanks"]


async def test_a_fetch_error_keeps_the_built_in(tmp_path):
    def broken(_clip_id):
        raise OSError("cloud down")

    speaker = FakeSpeaker()
    lines, _ = _lines(tmp_path, speaker, fetch=broken)
    lines.prefetch({"door_ask": CLIP})
    await lines.wait_prefetched()
    assert await lines.say("door_ask") is True
    assert speaker.played == [b"builtin-door_ask"]


async def test_bad_ids_and_unknown_keys_are_ignored(tmp_path):
    fetched = []
    lines, _ = _lines(tmp_path, fetch=lambda c: fetched.append(c) or b"x")
    lines.prefetch({"door_ask": "../../etc/passwd", "sing": CLIP, "excuse_me": 3})
    lines.prefetch("not a dict")
    await lines.wait_prefetched()
    assert fetched == []


async def test_clear_goes_back_to_the_built_ins_and_drops_a_late_fetch(tmp_path):
    speaker = FakeSpeaker()
    gate = asyncio.Event()
    loop = asyncio.get_running_loop()

    def slow(clip_id):
        asyncio.run_coroutine_threadsafe(gate.wait(), loop).result()
        return b"late"

    lines, _ = _lines(tmp_path, speaker, fetch=slow)
    lines.prefetch({"door_ask": CLIP})
    lines.clear()
    gate.set()
    await lines.wait_prefetched()
    assert await lines.say("door_ask") is True
    assert speaker.played == [b"builtin-door_ask"]


async def test_say_waits_for_other_speech_then_plays(tmp_path):
    speaker = FakeSpeaker()
    speaker.release.clear()
    lines, clock = _lines(tmp_path, speaker)
    other = asyncio.ensure_future(speaker.speak_pcm(b"SPEAK step"))
    await asyncio.sleep(0)
    said = asyncio.ensure_future(lines.say("door_ask", wait_s=3.0))
    await _settle()
    assert not said.done() and speaker.played == [b"SPEAK step"]
    speaker.release.set()                      # the SPEAK step ends inside 3 s
    assert await said is True
    assert speaker.played == [b"SPEAK step", b"builtin-door_ask"]
    assert await other == 3


async def test_say_gives_up_when_other_speech_outlasts_the_wait(tmp_path):
    speaker = FakeSpeaker()
    speaker.release.clear()
    lines, clock = _lines(tmp_path, speaker)
    other = asyncio.ensure_future(speaker.speak_pcm(b"SPEAK step"))
    await asyncio.sleep(0)
    assert await lines.say("door_ask", wait_s=3.0) is False
    assert clock.t >= 3.0
    assert await lines.say("excuse_me") is False   # wait_s 0: simply skipped
    assert speaker.played == [b"SPEAK step"] and not other.done()
    speaker.release.set()
    await other


async def test_stop_cancels_its_own_clip_and_leaves_another_playing(tmp_path):
    speaker = FakeSpeaker()
    lines, _ = _lines(tmp_path, speaker)
    speaker.release.clear()
    said = asyncio.ensure_future(lines.say("door_ask"))
    await _settle()
    assert lines.playing
    # A SPEAK step that started meanwhile (the arbiter would not, but the
    # adapter allows it): stop() must not touch it.
    other_token = asyncio.Event()
    other = asyncio.ensure_future(speaker.speak_pcm(b"SPEAK step", cancel=other_token))
    await asyncio.sleep(0)
    lines.stop()
    assert await said is False
    assert speaker.cancelled == [b"builtin-door_ask"]
    assert not other.done() and not other_token.is_set()
    speaker.release.set()
    assert await other == 3


async def test_stop_while_waiting_for_other_speech_plays_nothing(tmp_path):
    speaker = FakeSpeaker()
    speaker.release.clear()
    lines, _ = _lines(tmp_path, speaker)
    other = asyncio.ensure_future(speaker.speak_pcm(b"SPEAK step"))
    await asyncio.sleep(0)
    said = asyncio.ensure_future(lines.say("door_ask", wait_s=3.0))
    await asyncio.sleep(0)
    lines.stop()
    speaker.release.set()
    assert await said is False
    assert speaker.played == [b"SPEAK step"]
    await other


async def test_nothing_is_said_under_the_e_stop(tmp_path):
    speaker = FakeSpeaker()
    latched = {"on": True}
    lines, _ = _lines(tmp_path, speaker, estop_active=lambda: latched["on"])
    assert await lines.say("door_ask") is False
    assert speaker.played == []
    latched["on"] = False
    assert await lines.say("door_ask") is True


async def test_a_missing_built_in_is_skipped_with_a_warning(tmp_path, caplog):
    speaker = FakeSpeaker()
    lines, _ = _lines(tmp_path, speaker)
    os.remove(tmp_path / "excuse_me.pcm")
    assert await lines.say("excuse_me") is False
    assert "excuse_me" in caplog.text
    assert speaker.played == []


async def test_lines_play_at_the_robots_speak_volume(tmp_path):
    speaker = FakeSpeaker()
    lines, _ = _lines(tmp_path, speaker, volume=lambda: 0.4)
    await lines.say("door_thanks")
    assert speaker.volume == 0.4


async def test_a_speaker_that_fails_is_logged_not_raised(tmp_path):
    class Broken(FakeSpeaker):
        async def speak_pcm(self, pcm, volume=1.0, cancel=None):
            raise RuntimeError("dds down")

    lines, _ = _lines(tmp_path, Broken())
    assert await lines.say("door_ask") is False


def test_the_shipped_built_ins_exist_and_are_24k_s16_mono():
    for key in ("door_ask", "door_thanks", "excuse_me"):
        path = os.path.join(voice_lines.DEFAULT_BUILTIN_DIR, f"{key}.pcm")
        size = os.path.getsize(path)
        assert size % 2 == 0 and 1.0 < size / 48000 < 10.0, (key, size)


def test_battery_lines_are_known_and_have_built_ins():
    """Battery return (0.0.46): its three lines are keys a run may carry,
    and each has a rendered built-in, matching the shared schema."""
    import os
    from voice_lines import DEFAULT_BUILTIN_DIR, VOICE_LINE_KEYS
    for key in ("battery_return", "battery_swap", "resume_warning"):
        assert key in VOICE_LINE_KEYS
        assert os.path.getsize(os.path.join(DEFAULT_BUILTIN_DIR, f"{key}.pcm")) > 24000 * 2
    try:
        from shared.schemas.sites import VOICE_LINE_KEYS as SHARED_KEYS
    except ImportError:
        return
    # stairs_help is this bridge's own until shared learns it (voice_lines.py).
    assert set(SHARED_KEYS) == set(VOICE_LINE_KEYS) - {"stairs_help"}
