"""DobotAdapter's speech arbitration (door prompts, 0.0.43): `speaking` is true
while any speak_pcm streams, and `speak_pcm(cancel=...)` stops one clip at its
next chunk without stop_speaking's generation bump, so a later clip is never
cut by it."""
import asyncio
from array import array

import pytest

from dobot_adapter import DobotAdapter
from fake_dds_middleware import FakePyDDSMiddleware
from fake_robot_client import FakeRobotClient
from test_dobot_adapter import _FakeDdsMessages


async def _yield_sleep(_seconds):
    await asyncio.sleep(0)


def _adapter(middleware):
    return DobotAdapter(lambda: FakeRobotClient(), dds_middleware_factory=lambda: middleware,
                        dds_messages=_FakeDdsMessages, sleep=_yield_sleep)


@pytest.mark.asyncio
async def test_speaking_is_true_only_while_a_clip_streams():
    middleware = FakePyDDSMiddleware(0)
    adapter = _adapter(middleware)
    await adapter.connect()
    assert adapter.speaking is False
    seen = []
    original = adapter._sleep

    async def watch(seconds):
        seen.append(adapter.speaking)
        await original(seconds)

    adapter._sleep = watch
    await adapter.speak_pcm(bytes(4800 * 4))
    assert seen and all(seen[1:])  # the first sleep is the writer's discovery settle
    assert adapter.speaking is False


@pytest.mark.asyncio
async def test_speaking_clears_when_the_stream_raises():
    middleware = FakePyDDSMiddleware(0)
    adapter = _adapter(middleware)
    await adapter.connect()
    await adapter.speak_pcm(bytes(4800))  # writer created

    def boom(_cmd):
        raise RuntimeError("dds down")

    middleware.publishVoiceCmd = boom
    with pytest.raises(RuntimeError):
        await adapter.speak_pcm(bytes(4800 * 3))
    assert adapter.speaking is False


@pytest.mark.asyncio
async def test_a_cancel_token_stops_its_own_clip_with_a_stream_end():
    middleware = FakePyDDSMiddleware(0)
    adapter = _adapter(middleware)
    await adapter.connect()
    token = asyncio.Event()
    count = {"n": 0}
    original = adapter._sleep

    async def cancel_partway(seconds):
        count["n"] += 1
        if count["n"] == 3:
            token.set()
        await original(seconds)

    adapter._sleep = cancel_partway
    pcm = array("h", [1000] * (4800 * 10)).tobytes()  # 20 chunks
    sent = await adapter.speak_pcm(pcm, cancel=token)
    assert sent < 20
    last = middleware.published["rt/voice/cmd"][-1]
    assert last.flag() is True and last.data() == []
    assert adapter.speaking is False


@pytest.mark.asyncio
async def test_a_set_token_before_the_start_plays_nothing():
    middleware = FakePyDDSMiddleware(0)
    adapter = _adapter(middleware)
    await adapter.connect()
    token = asyncio.Event()
    token.set()
    assert await adapter.speak_pcm(bytes(4800 * 3), cancel=token) == 0


@pytest.mark.asyncio
async def test_a_cancel_token_never_cuts_another_clip():
    """Cancelling the door line's token leaves a SPEAK step playing."""
    middleware = FakePyDDSMiddleware(0)
    adapter = _adapter(middleware)
    await adapter.connect()
    await adapter.speak_pcm(bytes(4800))  # writer created
    token = asyncio.Event()
    token.set()  # an old door line's token, already cancelled
    speak_step = asyncio.ensure_future(adapter.speak_pcm(bytes(4800 * 6)))
    await asyncio.sleep(0)
    assert adapter.speaking is True
    assert await speak_step == 6


@pytest.mark.asyncio
async def test_stop_speaking_still_stops_a_tokened_clip():
    middleware = FakePyDDSMiddleware(0)
    adapter = _adapter(middleware)
    await adapter.connect()
    await adapter.speak_pcm(bytes(4800))
    token = asyncio.Event()
    play = asyncio.ensure_future(adapter.speak_pcm(bytes(4800 * 20), cancel=token))
    await asyncio.sleep(0)
    await asyncio.sleep(0)
    await adapter.stop_speaking()
    assert await play < 20


@pytest.mark.asyncio
async def test_speak_volume_is_the_last_one_set():
    middleware = FakePyDDSMiddleware(0)
    adapter = _adapter(middleware)
    await adapter.connect()
    assert adapter.speak_volume == 1.0
    adapter.set_speak_volume(0.3)
    assert adapter.speak_volume == 0.3
