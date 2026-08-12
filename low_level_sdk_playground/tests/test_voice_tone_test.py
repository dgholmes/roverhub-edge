import struct

from voice_tone_test import (
    CHANNELS,
    CHUNK_MS,
    SAMPLE_RATE_HZ,
    SAMPLE_WIDTH_BYTES,
    chunk_pcm,
    generate_tone_pcm,
    publish_tone,
)


class _FakeVoicePriority:
    kNormal = "kNormal"


class _FakeStamp:
    def sec(self, *_a):
        return 0

    def nanosec(self, *_a):
        return 0


class _FakeHeader:
    def stamp(self, *_a):
        return None

    def frame_id(self, *_a):
        return None


class _FakeVoiceCmd:
    def __init__(self):
        self.recorded = {}

    def header(self, v):
        self.recorded["header"] = v

    def priority(self, v):
        self.recorded["priority"] = v

    def task_id(self, v):
        self.recorded["task_id"] = v

    def type(self, v):
        self.recorded["type"] = v

    def path(self, v):
        self.recorded["path"] = v

    def data(self, v):
        self.recorded["data"] = v

    def flag(self, v):
        self.recorded["flag"] = v


class _FakeDds:
    VoicePriority = _FakeVoicePriority

    def __init__(self):
        self.created = []

    def Header(self):
        return _FakeHeader()

    def Time(self):
        return _FakeStamp()

    def VoiceCmd(self):
        cmd = _FakeVoiceCmd()
        self.created.append(cmd)
        return cmd


class _FakeMiddleware:
    def __init__(self):
        self.published = []

    def publishVoiceCmd(self, cmd):
        self.published.append(cmd)


# --- tone synthesis ---------------------------------------------------------


def test_tone_length_matches_requested_duration():
    pcm = generate_tone_pcm(440.0, 0.5)
    expected_frames = int(SAMPLE_RATE_HZ * 0.5)
    assert len(pcm) == expected_frames * SAMPLE_WIDTH_BYTES * CHANNELS


def test_tone_is_whole_16bit_samples():
    pcm = generate_tone_pcm(440.0, 0.2)
    assert len(pcm) % SAMPLE_WIDTH_BYTES == 0


def test_samples_stay_within_int16_range():
    # Amplitude scales to 32767, not 32768: +32768 is unrepresentable in int16
    # and struct.pack would raise at the peak of the wave.
    pcm = generate_tone_pcm(440.0, 0.3, volume=1.0)
    samples = struct.unpack(f"<{len(pcm) // 2}h", pcm)
    assert max(samples) <= 32767
    assert min(samples) >= -32768


def test_volume_is_clamped_and_scales_amplitude():
    quiet = generate_tone_pcm(440.0, 0.3, volume=0.1)
    loud = generate_tone_pcm(440.0, 0.3, volume=1.0)
    peak = lambda p: max(abs(s) for s in struct.unpack(f"<{len(p) // 2}h", p))
    assert peak(quiet) < peak(loud)
    # Out-of-range values must not produce overflow or silence.
    assert peak(generate_tone_pcm(440.0, 0.3, volume=5.0)) == peak(loud)
    assert peak(generate_tone_pcm(440.0, 0.3, volume=-1.0)) == 0


def test_tone_fades_in_and_out_to_avoid_a_click():
    # A hard start/stop clicks, and on a small speaker the click can be louder
    # than the tone -- easy to mistake for "something played".
    pcm = generate_tone_pcm(440.0, 0.5, volume=1.0)
    samples = struct.unpack(f"<{len(pcm) // 2}h", pcm)
    assert abs(samples[0]) < 100
    assert abs(samples[-1]) < 100


def test_zero_duration_produces_no_audio():
    assert generate_tone_pcm(440.0, 0) == b""
    assert generate_tone_pcm(440.0, -1) == b""


# --- chunking --------------------------------------------------------------


def test_chunks_never_split_a_sample():
    # A boundary landing mid-sample shifts every later byte by one and turns the
    # rest of the stream into noise.
    pcm = generate_tone_pcm(440.0, 1.0)
    for chunk in chunk_pcm(pcm):
        assert len(chunk) % SAMPLE_WIDTH_BYTES == 0


def test_chunks_reassemble_to_the_original():
    pcm = generate_tone_pcm(440.0, 0.75)
    assert b"".join(chunk_pcm(pcm)) == pcm


def test_chunk_size_is_the_documented_100ms():
    pcm = generate_tone_pcm(440.0, 1.0)
    chunks = chunk_pcm(pcm)
    expected = int(SAMPLE_RATE_HZ * CHUNK_MS / 1000) * SAMPLE_WIDTH_BYTES
    assert len(chunks[0]) == expected
    assert len(chunks) == 10


def test_empty_pcm_yields_no_chunks():
    assert chunk_pcm(b"") == []


# --- publishing ------------------------------------------------------------


def test_publishes_streaming_mode_with_empty_path():
    # Streaming mode is the whole point: it carries the audio bytes, so it needs
    # no file on the robot's own filesystem.
    dds, middleware = _FakeDds(), _FakeMiddleware()
    publish_tone(middleware, dds, generate_tone_pcm(440.0, 0.2), pace=False)

    assert middleware.published
    for cmd in middleware.published:
        assert cmd.recorded["type"] == "streaming"
        assert cmd.recorded["path"] == ""
        assert cmd.recorded["data"]


def test_only_the_final_chunk_sets_the_stream_end_flag():
    dds, middleware = _FakeDds(), _FakeMiddleware()
    count = publish_tone(middleware, dds, generate_tone_pcm(440.0, 0.5), pace=False)

    flags = [c.recorded["flag"] for c in middleware.published]
    assert count == len(flags) == 5
    assert flags[-1] is True
    assert not any(flags[:-1])


def test_published_data_is_a_list_of_byte_values():
    # The binding takes a list of ints, not a bytes object (e7 passes list(audio)).
    dds, middleware = _FakeDds(), _FakeMiddleware()
    publish_tone(middleware, dds, generate_tone_pcm(440.0, 0.1), pace=False)

    data = middleware.published[0].recorded["data"]
    assert isinstance(data, list)
    assert all(isinstance(v, int) and 0 <= v <= 255 for v in data)


def test_reassembled_published_data_equals_the_source_pcm():
    dds, middleware = _FakeDds(), _FakeMiddleware()
    pcm = generate_tone_pcm(440.0, 0.3)
    publish_tone(middleware, dds, pcm, pace=False)

    joined = bytes(b for c in middleware.published for b in c.recorded["data"])
    assert joined == pcm
