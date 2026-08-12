import os

import pytest

import audio_clips
from audio_clips import AudioClipError, fetch_clip_pcm

VALID_ID = "robot-dev-02-b7f17c68-3988-45ae-99f0-3727ff029ea1.pcm"


@pytest.fixture
def cache(tmp_path):
    return str(tmp_path / "audio-cache")


def _fake_urlopen(payload, calls):
    class _Response:
        def read(self, _n):
            return payload

        def __enter__(self):
            return self

        def __exit__(self, *_a):
            return False

    def _open(url, timeout=None):
        calls.append(url)
        return _Response()

    return _open


# --- clip_id validation ----------------------------------------------------


@pytest.mark.parametrize("bad", [
    "", "nope", "../../etc/passwd", "robot/../x.pcm",
    "robot-dev-02-b7f17c68.pcm", VALID_ID + "/extra",
])
def test_rejects_ids_that_are_not_the_shape_upload_produces(bad, cache):
    # clip_id is interpolated into a URL and a cache path, so anything with a
    # separator or traversal must never get that far.
    with pytest.raises(AudioClipError):
        fetch_clip_pcm("http://cloud:8000", bad, cache_dir=cache)


# --- fetching --------------------------------------------------------------


def test_fetches_from_the_cloud_and_returns_the_bytes(monkeypatch, cache):
    calls = []
    monkeypatch.setattr(audio_clips.urllib.request, "urlopen", _fake_urlopen(b"PCM", calls))

    assert fetch_clip_pcm("http://cloud:8000", VALID_ID, cache_dir=cache) == b"PCM"
    assert calls == [f"http://cloud:8000/audio-clips/{VALID_ID}"]


def test_strips_a_trailing_slash_from_the_base_url(monkeypatch, cache):
    calls = []
    monkeypatch.setattr(audio_clips.urllib.request, "urlopen", _fake_urlopen(b"PCM", calls))

    fetch_clip_pcm("http://cloud:8000/", VALID_ID, cache_dir=cache)

    assert "//audio-clips" not in calls[0]


def test_an_unreachable_cloud_raises_rather_than_returning_silence(monkeypatch, cache):
    def _boom(_url, timeout=None):
        raise OSError("connection refused")

    monkeypatch.setattr(audio_clips.urllib.request, "urlopen", _boom)

    with pytest.raises(AudioClipError, match="could not reach"):
        fetch_clip_pcm("http://cloud:8000", VALID_ID, cache_dir=cache)


def test_an_empty_clip_is_an_error(monkeypatch, cache):
    monkeypatch.setattr(audio_clips.urllib.request, "urlopen", _fake_urlopen(b"", []))

    with pytest.raises(AudioClipError, match="empty"):
        fetch_clip_pcm("http://cloud:8000", VALID_ID, cache_dir=cache)


def test_an_oversized_clip_is_refused(monkeypatch, cache):
    oversized = b"x" * (audio_clips.MAX_CLIP_BYTES + 1)
    monkeypatch.setattr(audio_clips.urllib.request, "urlopen", _fake_urlopen(oversized, []))

    with pytest.raises(AudioClipError, match="exceeds"):
        fetch_clip_pcm("http://cloud:8000", VALID_ID, cache_dir=cache)


# --- the edge-side cache ---------------------------------------------------
#
# The realistic use is repeated site announcements: a handful of clips played
# over and over. Re-downloading each time wastes the uplink and makes playback
# depend on the cloud being reachable at the exact moment someone presses play.


def test_a_second_play_is_served_from_the_cache_without_another_request(monkeypatch, cache):
    calls = []
    monkeypatch.setattr(audio_clips.urllib.request, "urlopen", _fake_urlopen(b"PCM", calls))

    first = fetch_clip_pcm("http://cloud:8000", VALID_ID, cache_dir=cache)
    second = fetch_clip_pcm("http://cloud:8000", VALID_ID, cache_dir=cache)

    assert first == second == b"PCM"
    assert len(calls) == 1


def test_a_cached_clip_plays_even_when_the_cloud_is_down(monkeypatch, cache):
    calls = []
    monkeypatch.setattr(audio_clips.urllib.request, "urlopen", _fake_urlopen(b"PCM", calls))
    fetch_clip_pcm("http://cloud:8000", VALID_ID, cache_dir=cache)

    def _boom(_url, timeout=None):
        raise OSError("cloud gone")

    monkeypatch.setattr(audio_clips.urllib.request, "urlopen", _boom)

    assert fetch_clip_pcm("http://cloud:8000", VALID_ID, cache_dir=cache) == b"PCM"


def test_the_cache_survives_a_new_process(monkeypatch, cache):
    # Nothing is held in memory -- a bridge restart or reboot keeps the clips.
    calls = []
    monkeypatch.setattr(audio_clips.urllib.request, "urlopen", _fake_urlopen(b"PCM", calls))
    fetch_clip_pcm("http://cloud:8000", VALID_ID, cache_dir=cache)

    assert os.path.isfile(os.path.join(cache, VALID_ID))


def test_no_partial_files_are_left_behind(monkeypatch, cache):
    calls = []
    monkeypatch.setattr(audio_clips.urllib.request, "urlopen", _fake_urlopen(b"PCM", calls))
    fetch_clip_pcm("http://cloud:8000", VALID_ID, cache_dir=cache)

    # Written via temp-file-plus-rename so power loss cannot leave a truncated
    # clip that then plays as noise on every later request.
    assert [n for n in os.listdir(cache) if n.startswith(".partial-")] == []


def test_a_truncated_or_empty_cache_entry_is_refetched(monkeypatch, cache):
    os.makedirs(cache, exist_ok=True)
    open(os.path.join(cache, VALID_ID), "wb").close()  # zero bytes
    calls = []
    monkeypatch.setattr(audio_clips.urllib.request, "urlopen", _fake_urlopen(b"PCM", calls))

    assert fetch_clip_pcm("http://cloud:8000", VALID_ID, cache_dir=cache) == b"PCM"
    assert len(calls) == 1


def test_caching_can_be_disabled(monkeypatch, cache):
    calls = []
    monkeypatch.setattr(audio_clips.urllib.request, "urlopen", _fake_urlopen(b"PCM", calls))

    fetch_clip_pcm("http://cloud:8000", VALID_ID, cache_dir=None)
    fetch_clip_pcm("http://cloud:8000", VALID_ID, cache_dir=None)

    assert len(calls) == 2
    assert not os.path.exists(cache)


def test_the_cache_is_bounded_and_evicts_the_oldest(monkeypatch, cache):
    # An unbounded cache would eventually fill a small SD card and take the
    # bridge down with it.
    os.makedirs(cache, exist_ok=True)
    old = os.path.join(cache, "robot-dev-01-aaaaaaaa-1111-2222-3333-444444444444.pcm")
    with open(old, "wb") as f:
        f.write(b"y" * 800)
    os.utime(old, (1, 1))  # far in the past

    monkeypatch.setattr(audio_clips.urllib.request, "urlopen", _fake_urlopen(b"z" * 800, []))
    fetch_clip_pcm("http://cloud:8000", VALID_ID, cache_dir=cache, max_cache_bytes=1000)

    assert not os.path.exists(old), "the least-recently-used clip should have been evicted"
    assert os.path.isfile(os.path.join(cache, VALID_ID))


def test_an_unwritable_cache_still_plays_audio(monkeypatch, cache):
    # Caching is an optimisation; failing to cache must degrade to re-downloading
    # rather than break playback.
    calls = []
    monkeypatch.setattr(audio_clips.urllib.request, "urlopen", _fake_urlopen(b"PCM", calls))

    def _refuse(*_a, **_k):
        raise OSError("read-only filesystem")

    monkeypatch.setattr(audio_clips.os, "makedirs", _refuse)

    assert fetch_clip_pcm("http://cloud:8000", VALID_ID, cache_dir=cache) == b"PCM"
