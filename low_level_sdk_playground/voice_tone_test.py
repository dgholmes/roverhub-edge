#!/usr/bin/env python3
"""E7 voice playback: does this robot make any sound at all?

Why this exists
---------------
Playing an operator-uploaded clip through RoverHub does nothing, and there are
two independent reasons, so a single "it didn't work" tells us nothing:

1. **The path never resolves.** The clip is uploaded to the *cloud backend's*
   filesystem, and `VoiceCmd(type="file")` asks the **robot** to open that path
   on its own disk. The vendored docs are explicit: "Audio files must exist on
   the robot host, not on the development machine!" So the bytes never leave the
   dev PC. Fixing that means either putting files on the robot (we have no
   credentials for it) or switching to streaming mode.

2. **Playback itself is unproven.** `docs/07-tracker.md` records E7 as a
   confirmed negative: the vendor's own example produced no audible sound on
   this hardware. Nobody has established whether the robot can emit sound at
   all.

Building a full upload -> decode -> stream pipeline before answering (2) risks
a lot of work that ends in silence anyway. This script answers (2) alone, with
no dependency on (1): it synthesises PCM in memory and streams it over DDS, so
it needs no robot filesystem access, no upload, and no audio decoding.

Outcome is judged by ear -- a human has to listen to the robot. There is no
return channel that reports whether audio actually played (`rt/voice/state`
reports the robot's voice *state*, not acoustic output).

Audio contract (vendored low_level.md "Streaming Mode", and e7/e8's constants):
24 kHz, 16-bit signed little-endian, mono.

Usage (must run ON an edge device with DDS reachable to the robot):

    cd ~/roverhub/roverhub-edge/low_level_sdk_playground
    python3 voice_tone_test.py                    # 3s 440Hz A
    python3 voice_tone_test.py --seconds 5 --hz 880
    python3 voice_tone_test.py --volume 1.0       # loudest, if unsure

CYCLONEDDS_URI must be set in the environment -- it is NOT read from any .env,
and an unset value gives a process that runs cleanly and reaches nothing.
"""
from __future__ import annotations

import math
import struct
import time

from low_level_shared import build_arg_parser, config_from_args, connect

VOICE_CMD_TOPIC = "rt/voice/cmd"

SAMPLE_RATE_HZ = 24_000
SAMPLE_WIDTH_BYTES = 2  # 16-bit
CHANNELS = 1

# e7_voice_pub.py streams 100ms chunks; matching it keeps us on a path the
# vendor's own code exercises.
CHUNK_MS = 100

# The vendored docs mandate this pause between creating the writer and the first
# publish: DDS entity discovery is a network handshake taking 100-1000ms, and
# publishing inside that window silently loses the message. robot_bridge's
# dobot_adapter.speak() does NOT do this -- it creates the writer and publishes
# in the same call, so its first SPEAK after a bridge start is dropped outright.
# That is a separate bug from the path problem above; noted here because this
# script deliberately does the right thing and so isolates it.
DISCOVERY_SETTLE_S = 1.5

QOS = {
    "reliability": "reliable",
    "history_kind": "keep_last",
    "history_depth": 5,
    "durability": "volatile",
}


def generate_tone_pcm(
    frequency_hz: float,
    duration_s: float,
    sample_rate_hz: int = SAMPLE_RATE_HZ,
    volume: float = 0.6,
) -> bytes:
    """A mono 16-bit signed little-endian PCM sine wave.

    Amplitude is scaled to 32767 rather than 32768: +32768 is not representable
    in int16 and would overflow struct.pack at the wave's peak.

    A short linear fade in and out avoids the click a hard start/stop produces,
    which on a small speaker can be the loudest part of the sound and is easy to
    mistake for "it played something".
    """
    if duration_s <= 0:
        return b""
    volume = max(0.0, min(1.0, volume))
    total = int(sample_rate_hz * duration_s)
    fade = min(int(0.01 * sample_rate_hz), total // 2)  # 10ms, or half if shorter

    out = bytearray()
    for i in range(total):
        envelope = 1.0
        if fade > 0:
            if i < fade:
                envelope = i / fade
            elif i >= total - fade:
                envelope = (total - 1 - i) / fade
        sample = volume * envelope * math.sin(2.0 * math.pi * frequency_hz * i / sample_rate_hz)
        out += struct.pack("<h", int(sample * 32767))
    return bytes(out)


def chunk_pcm(pcm: bytes, chunk_ms: int = CHUNK_MS, sample_rate_hz: int = SAMPLE_RATE_HZ) -> list:
    """Split PCM into chunk_ms slices, never splitting a sample across chunks.

    A chunk boundary landing mid-sample would shift every subsequent byte by one
    and turn the rest of the stream into noise, so the chunk size is forced to a
    whole number of frames.
    """
    frames = int(sample_rate_hz * chunk_ms / 1000)
    size = frames * SAMPLE_WIDTH_BYTES * CHANNELS
    if size <= 0:
        return [pcm] if pcm else []
    return [pcm[i:i + size] for i in range(0, len(pcm), size)]


def _make_header(dds_module):
    header = dds_module.Header()
    stamp = dds_module.Time()
    now = time.time()
    stamp.sec(int(now))
    stamp.nanosec(int((now - int(now)) * 1e9))
    header.stamp(stamp)
    header.frame_id("voice_cmd")
    return header


def publish_tone(middleware, dds_module, pcm: bytes, pace: bool = True) -> int:
    """Streams pcm as VoiceCmd chunks. Returns the number of chunks published.

    The final chunk carries flag=True, the stream-end marker: without it the
    robot may hold the tail of the audio waiting for more.
    """
    chunks = chunk_pcm(pcm)
    for index, chunk in enumerate(chunks):
        is_last = index == len(chunks) - 1
        voice = dds_module.VoiceCmd()
        voice.header(_make_header(dds_module))
        voice.priority(dds_module.VoicePriority.kNormal)
        voice.task_id("roverhub_tone_test")
        voice.type("streaming")
        voice.path("")
        voice.data(list(chunk))
        voice.flag(is_last)
        middleware.publishVoiceCmd(voice)
        if pace and not is_last:
            # Real-time pacing, as e7 does when streaming from a microphone.
            # Dumping every chunk at once can overrun a fixed playback buffer.
            time.sleep(CHUNK_MS / 1000.0)
    return len(chunks)


def main() -> int:
    parser = build_arg_parser(__doc__.split("\n")[0])
    parser.add_argument("--hz", type=float, default=440.0, help="Tone frequency (default 440).")
    parser.add_argument("--seconds", type=float, default=3.0, help="Tone duration (default 3).")
    parser.add_argument("--volume", type=float, default=0.6, help="0.0-1.0 (default 0.6).")
    parser.add_argument(
        "--repeat", type=int, default=1,
        help="Play the tone this many times, 1s apart. Useful when you are not "
             "sure whether you missed it.",
    )
    args = parser.parse_args()

    import dds_middleware_python as dds

    pcm = generate_tone_pcm(args.hz, args.seconds, volume=args.volume)
    chunks = chunk_pcm(pcm)
    print(f"Tone: {args.hz:g}Hz for {args.seconds:g}s at volume {args.volume:g}")
    print(f"PCM:  {len(pcm)} bytes = {len(chunks)} chunks of {CHUNK_MS}ms "
          f"({SAMPLE_RATE_HZ}Hz/16-bit/mono)")

    middleware = connect(config_from_args(args))
    middleware.createVoiceCmdWriter(VOICE_CMD_TOPIC, QOS)
    print(f"Writer created on {VOICE_CMD_TOPIC}; waiting {DISCOVERY_SETTLE_S}s for DDS discovery")
    time.sleep(DISCOVERY_SETTLE_S)

    for attempt in range(1, args.repeat + 1):
        print(f"--> publishing tone {attempt}/{args.repeat} -- LISTEN TO THE ROBOT NOW")
        sent = publish_tone(middleware, dds, pcm)
        print(f"    published {sent} chunks, stream-end flag sent")
        if attempt < args.repeat:
            time.sleep(1.0)

    print()
    print("Done. Nothing here can confirm the robot actually emitted sound --")
    print("rt/voice/state reports voice state, not acoustic output. Judge by ear.")
    print("If silent: the robot's speaker path is unverified (E7 remains a")
    print("confirmed negative) and building an upload->stream pipeline would not")
    print("have produced audio either.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
