"""Survey recordings copied to the server, and fetched back (recording_upload.py, 2026-12-10).

The server here is a fake transport that keeps the backend's contract:
PUT manifest / PUT file chunks (Content-Range; 409 wrong_offset; 422
sha256_mismatch on the last chunk) / GET status / GET file with Range."""
from __future__ import annotations

import asyncio
import hashlib
import json
import threading
import time
import urllib.parse
from pathlib import Path
from types import SimpleNamespace

import pytest

import recording_upload as ru
import survey_controller as sc
from shared.schemas import survey as schema
retention = ru._retention()
from tests.test_survey_reprocess import RecordingPipeline, recorded, reprocess_params
from tests.test_survey_controller import FakeRunner

BASE = "http://cloud:8000"


class FakeServer:
    """The backend's recording routes, in memory."""

    def __init__(self, api_key=""):
        self.api_key = api_key
        self.copies = {}            # survey_id -> {"robot_id", "files": {path: {...}}}
        self.down = False
        self.corrupt = {}           # (survey_id, path) -> times left to corrupt
        self.calls = []
        self.after_chunk = None     # callable(survey_id, path, received)
        self.lie_complete = False   # the final GET says incomplete
        self.lie_sha = False        # the final GET reports another sha256
        self.refuse_manifest = None  # (status, code)
        self.manifests = []

    # -- helpers --
    def status(self, sid):
        copy = self.copies[sid]
        files = []
        for path, f in sorted(copy["files"].items()):
            sha = f["sha256"]
            if self.lie_sha:
                sha = "0" * 64
            files.append({"path": path, "size": f["size"], "sha256": sha, "received": len(f["data"]),
                          "complete": f["complete"]})
        complete = all(f["complete"] for f in files) and not self.lie_complete
        return {"survey_id": sid, "robot_id": copy["robot_id"], "files": files,
                "bytes_total": sum(f["size"] for f in files),
                "bytes_received": sum(f["received"] for f in files), "complete": complete,
                "started_at": "2026-12-10T00:00:00Z", "completed_at": None}

    def seed(self, sid, robot_id, files, partial=None):
        """A copy the server already has: `files` {path: bytes}; `partial` {path: n received}."""
        self.copies[sid] = {"robot_id": robot_id, "files": {}}
        for path, data in files.items():
            n = (partial or {}).get(path, len(data))
            self.copies[sid]["files"][path] = {
                "size": len(data), "sha256": hashlib.sha256(data).hexdigest(),
                "data": bytearray(data[:n]), "complete": n == len(data)}

    def _json(self, code, doc):
        return code, json.dumps(doc).encode()

    def __call__(self, method, url, headers, body, timeout, max_bytes):
        rng = headers.get("Content-Range") or headers.get("Range")
        self.calls.append((method, url, rng))
        if self.down:
            raise ru.Unreachable("could not reach the server: connection refused")
        if self.api_key and headers.get("Authorization") != "Bearer " + self.api_key:
            return self._json(401, {"detail": "no device key"})
        path = urllib.parse.urlsplit(url).path
        parts = path.split("/")
        assert parts[1] == "surveys" and parts[3] == "recording", path
        sid = urllib.parse.unquote(parts[2])
        tail = parts[4:]
        if method == "PUT" and tail == ["manifest"]:
            doc = json.loads(body)
            self.manifests.append(doc)
            if self.refuse_manifest:
                code, name = self.refuse_manifest
                return self._json(code, {"detail": {"code": name, "message": "refused"}})
            copy = self.copies.setdefault(sid, {"robot_id": doc["robot_id"], "files": {}})
            new = {}
            for f in doc["files"]:
                old = copy["files"].get(f["path"])
                if old and old["size"] == f["size"] and old["sha256"] == f["sha256"]:
                    new[f["path"]] = old
                else:
                    new[f["path"]] = {"size": f["size"], "sha256": f["sha256"], "data": bytearray(),
                                      "complete": False}
            copy["files"] = new
            return self._json(200, self.status(sid))
        if method == "GET" and tail == []:
            if sid not in self.copies:
                return self._json(404, {"detail": "no recording"})
            return self._json(200, self.status(sid))
        rel = urllib.parse.unquote("/".join(tail[1:]))
        assert tail[0] == "files"
        f = self.copies[sid]["files"][rel]
        if method == "PUT":
            spec, total = rng.split(" ")[1].split("/")
            start, end = (int(x) for x in spec.split("-"))
            assert int(total) == f["size"] and end - start + 1 == len(body)
            if f["complete"]:
                return self._json(409, {"detail": {"code": "wrong_offset", "message": "complete",
                                                   "received": f["size"], "complete": True}})
            if start != len(f["data"]):
                return self._json(409, {"detail": {"code": "wrong_offset", "received": len(f["data"])}})
            f["data"] += body
            if len(f["data"]) == f["size"]:
                data = bytes(f["data"])
                left = self.corrupt.get((sid, rel), 0)
                if left:
                    self.corrupt[(sid, rel)] = left - 1
                    data = b"!" + data[1:]
                if hashlib.sha256(data).hexdigest() != f["sha256"]:
                    f["data"] = bytearray()
                    return self._json(422, {"detail": {"code": "sha256_mismatch"}})
                f["complete"] = True
            if self.after_chunk:
                self.after_chunk(sid, rel, len(f["data"]))
            return self._json(200, {"path": rel, "received": len(f["data"]), "complete": f["complete"]})
        if method == "GET":
            assert f["complete"]
            start, end = (int(x) for x in rng.split("=")[1].split("-"))
            data = bytes(f["data"][start:end + 1])
            left = self.corrupt.get((sid, rel), 0)
            if left and end + 1 >= f["size"]:
                self.corrupt[(sid, rel)] = left - 1
                data = data[:-1] + b"?"
            return 206, data
        raise AssertionError((method, url))


@pytest.fixture(autouse=True)
def small_chunks(monkeypatch):
    monkeypatch.setattr(ru, "CHUNK_BYTES", 64)
    monkeypatch.setattr(ru, "HASH_BLOCK", 16)


def make_survey(root: Path, sid="sv-1", bag=300, cameras=0, started="2026-12-01T00:00:00+00:00"):
    d = root / sid
    (d / "bag").mkdir(parents=True)
    (d / "bag" / "bag_0.mcap").write_bytes(bytes(range(256)) * (bag // 256) + b"b" * (bag % 256))
    (d / "bag" / "metadata.yaml").write_bytes(b"rosbag2_bagfile_information: {}\n")
    (d / "map.pcd").write_bytes(b"PCD" * 20)
    if cameras:
        (d / "cameras").mkdir()
        (d / "cameras" / "cameras_0.mcap").write_bytes(b"c" * cameras)
    (d / "survey.json").write_text(json.dumps({"survey_id": sid, "started_at": started}))
    return d


def local_files(d: Path) -> dict:
    return {rel: p.read_bytes() for rel, p in retention.copy_files(d).items()}


def client(server, key=""):
    return ru.RecordingClient(BASE, key, transport=server)


def upload(server, d, halt=None, **kw):
    return ru.SurveyUpload(client(server), d, "robot-x", halt or threading.Event(), **kw).run()


def marker(d):
    return json.loads((d / retention.COPIED_FILE).read_text())


# ---- one survey -------------------------------------------------------------------------------

def test_a_whole_upload_writes_the_marker_with_every_sha(tmp_path):
    server = FakeServer(api_key="k1")
    d = make_survey(tmp_path, cameras=100)
    assert ru.SurveyUpload(client(server, "k1"), d, "robot-x", threading.Event()).run() == "copied"
    stored = {p: bytes(f["data"]) for p, f in server.copies["sv-1"]["files"].items()}
    assert stored == local_files(d)
    assert set(stored) == {"bag/bag_0.mcap", "bag/metadata.yaml", "cameras/cameras_0.mcap", "map.pcd"}
    doc = marker(d)
    assert doc["server"] == BASE and doc["survey_id"] == "sv-1" and doc["completed_at"]
    assert {f["path"]: f["sha256"] for f in doc["files"]} == {
        p: hashlib.sha256(b).hexdigest() for p, b in stored.items()}
    # 8 MiB chunks in real life; 64 bytes here: 300 bytes is five PUTs.
    puts = [c for c in server.calls if c[0] == "PUT" and "bag_0.mcap" in c[1]]
    assert [c[2] for c in puts] == ["bytes 0-63/300", "bytes 64-127/300", "bytes 128-191/300",
                                    "bytes 192-255/300", "bytes 256-299/300"]
    # Retention may now free it -- and only now.
    assert retention.copied_files_to_delete(d) is not None
    # Again: nothing to do, nothing sent.
    server.calls.clear()
    assert upload(server, d) == "copied"
    assert server.calls == []


def test_it_resumes_from_what_the_server_already_has(tmp_path):
    server = FakeServer()
    d = make_survey(tmp_path)
    server.seed("sv-1", "robot-x", local_files(d), partial={"bag/bag_0.mcap": 128})
    assert upload(server, d) == "copied"
    ranges = [c[2] for c in server.calls if c[0] == "PUT" and "bag_0.mcap" in c[1]]
    assert ranges[0] == "bytes 128-191/300"
    assert not any("map.pcd" in c[1] for c in server.calls if c[0] == "PUT" and "/files/" in c[1])


def test_a_409_wrong_offset_resumes_from_received(tmp_path):
    server = FakeServer()
    d = make_survey(tmp_path)
    upload_client = client(server)
    real_put = upload_client.put_manifest

    def stale_manifest(sid, robot_id, files, about=None):
        # The server's status says 0 received, but it has 192 bytes (a chunk
        # it received while the answer was lost).
        doc = real_put(sid, robot_id, files, about)
        server.copies[sid]["files"]["bag/bag_0.mcap"]["data"] += d.joinpath("bag/bag_0.mcap").read_bytes()[:192]
        return doc

    upload_client.put_manifest = stale_manifest
    assert ru.SurveyUpload(upload_client, d, "robot-x", threading.Event()).run() == "copied"
    ranges = [c[2] for c in server.calls if c[0] == "PUT" and "bag_0.mcap" in c[1]]
    assert ranges[:2] == ["bytes 0-63/300", "bytes 192-255/300"]
    assert bytes(server.copies["sv-1"]["files"]["bag/bag_0.mcap"]["data"]) == (d / "bag/bag_0.mcap").read_bytes()


def test_a_sha256_mismatch_sends_the_file_again_once(tmp_path):
    server = FakeServer()
    d = make_survey(tmp_path)
    server.corrupt[("sv-1", "bag/bag_0.mcap")] = 1
    assert upload(server, d) == "copied"
    ranges = [c[2] for c in server.calls if c[0] == "PUT" and "bag_0.mcap" in c[1]]
    assert ranges.count("bytes 0-63/300") == 2
    assert (d / retention.COPIED_FILE).exists()


def test_a_second_mismatch_gives_up_without_a_marker(tmp_path):
    server = FakeServer()
    d = make_survey(tmp_path)
    server.corrupt[("sv-1", "bag/bag_0.mcap")] = 2
    with pytest.raises(ru.RecordingError, match="did not match twice"):
        upload(server, d)
    assert not (d / retention.COPIED_FILE).exists()


@pytest.mark.parametrize("lie", ["lie_complete", "lie_sha"])
def test_no_marker_unless_the_server_confirms_complete_with_the_same_sha(tmp_path, lie):
    server = FakeServer()
    d = make_survey(tmp_path)
    setattr(server, lie, True)
    with pytest.raises(ru.RecordingError, match="did not confirm"):
        upload(server, d)
    assert not (d / retention.COPIED_FILE).exists()
    assert retention.copied_files_to_delete(d) is None


def test_a_file_that_changes_mid_upload_gets_no_marker(tmp_path):
    server = FakeServer()
    d = make_survey(tmp_path)

    def grow(sid, rel, received):
        if rel == "bag/bag_0.mcap" and received == 64:
            with open(d / "bag" / "bag_0.mcap", "ab") as f:
                f.write(b"more")

    server.after_chunk = grow
    with pytest.raises(ru.RecordingError, match="changed"):
        upload(server, d)
    assert not (d / retention.COPIED_FILE).exists()


def test_a_marker_that_no_longer_matches_is_removed_and_the_copy_redone(tmp_path):
    server = FakeServer()
    d = make_survey(tmp_path)
    assert upload(server, d) == "copied"
    (d / "map.pcd").write_bytes(b"PCD" * 30)                     # the recording changed
    assert retention.copied_files_to_delete(d) is None
    assert upload(server, d) == "copied"
    assert {f["path"]: f["size"] for f in marker(d)["files"]}["map.pcd"] == 90
    assert retention.copied_files_to_delete(d) is not None


def test_hashes_are_cached_by_size_and_mtime(tmp_path, monkeypatch):
    d = make_survey(tmp_path)
    hashed = []
    real = ru.sha256_file
    monkeypatch.setattr(ru, "sha256_file", lambda p, halt=None: hashed.append(Path(p).name) or real(p, halt))
    first = ru.file_hashes(d, retention.copy_files(d))
    assert sorted(hashed) == ["bag_0.mcap", "map.pcd", "metadata.yaml"]
    assert (d / "pipeline" / ru.CACHE_NAME).exists()
    hashed.clear()
    assert ru.file_hashes(d, retention.copy_files(d)) == first
    assert hashed == []
    (d / "map.pcd").write_bytes(b"other")
    ru.file_hashes(d, retention.copy_files(d))
    assert hashed == ["map.pcd"]


def test_halt_stops_between_chunks_and_the_next_run_resumes(tmp_path):
    server = FakeServer()
    d = make_survey(tmp_path)
    halt = threading.Event()
    server.after_chunk = lambda sid, rel, n: halt.set() if n == 128 else None
    with pytest.raises(ru.Halted):
        upload(server, d, halt=halt)
    assert not (d / retention.COPIED_FILE).exists()
    server.after_chunk = None
    server.calls.clear()
    assert upload(server, d) == "copied"
    ranges = [c[2] for c in server.calls if c[0] == "PUT" and "bag_0.mcap" in c[1]]
    assert ranges[0] == "bytes 128-191/300"


def test_the_rate_cap_spaces_chunks_out(tmp_path):
    waits = []

    class Halt(threading.Event):
        def wait(self, timeout=None):
            waits.append(timeout)
            return False

    server = FakeServer()
    d = make_survey(tmp_path)
    job = ru.SurveyUpload(client(server), d, "robot-x", Halt(), rate_mbps=0.001, clock=lambda: 0.0)
    assert job.run() == "copied"
    # 64 bytes at 1000 bit/s: 0.512 s a full chunk
    assert waits and max(waits) == pytest.approx(0.512)


def test_401_says_what_to_do(tmp_path):
    server = FakeServer(api_key="right")
    d = make_survey(tmp_path)
    with pytest.raises(ru.HttpError, match="CLOUD_API_KEY"):
        ru.SurveyUpload(client(server, "wrong"), d, "robot-x", threading.Event()).run()


def test_an_unreachable_cloud_address_is_unreachable():
    c = ru.RecordingClient("http://127.0.0.1:9", timeout_s=2)
    with pytest.raises(ru.Unreachable):
        c.status("sv-1")


# ---- the uploader --------------------------------------------------------------------------

def uploader(server, root, paused=lambda: False, active=lambda: None, **kw):
    kw = {"initial_delay_s": 0, "interval_s": 3600, "backoff_min_s": 0.01, "backoff_max_s": 0.02,
          "pause_poll_s": 0.01, **kw}
    return ru.RecordingUploader(root, client(server), "robot-x", paused, active, **kw)


async def test_a_pass_copies_newest_first_and_skips_the_active_and_running(tmp_path):
    server = FakeServer()
    make_survey(tmp_path, "old", started="2026-11-01T00:00:00+00:00")
    make_survey(tmp_path, "new", started="2026-12-01T00:00:00+00:00")
    make_survey(tmp_path, "busy", started="2026-12-02T00:00:00+00:00")
    run_dir = make_survey(tmp_path, "cli", started="2026-12-03T00:00:00+00:00")
    with retention.Running(run_dir):
        up = uploader(server, tmp_path, active=lambda: "busy")
        done = await up.pass_once(asyncio.Event())
    assert list(done) == ["new", "old"]
    assert set(server.copies) == {"new", "old"}
    assert (tmp_path / "new" / retention.COPIED_FILE).exists()
    assert not (tmp_path / "busy" / retention.COPIED_FILE).exists()
    assert not (tmp_path / "cli" / retention.COPIED_FILE).exists()


async def test_a_queued_or_processing_survey_is_copied_only_once_processed(tmp_path):
    """Process first, upload second (spec 6.4): the survey queue's waiting
    and running recordings are skipped; a processed one, one with no queue
    file and one whose queue file is corrupt are copied."""
    server = FakeServer()
    for sid, state in (("queued", "queued"), ("running", "processing"), ("done", "processed"),
                       ("plain", None), ("corrupt", "corrupt")):
        d = make_survey(tmp_path, sid)
        (d / "pipeline").mkdir(exist_ok=True)
        if state == "corrupt":
            (d / "pipeline" / "queue.json").write_text("{not json")
        elif state is not None:
            (d / "pipeline" / "queue.json").write_text(json.dumps({"survey_id": sid, "state": state}))
    done = await uploader(server, tmp_path).pass_once(asyncio.Event())
    assert set(done) == {"done", "plain", "corrupt"}
    assert set(server.copies) == {"done", "plain", "corrupt"}
    # Auto on, said explicitly: the same.
    done = await uploader(server, tmp_path, queue_auto=lambda: True).pass_once(asyncio.Event())
    assert "queued" not in done and "running" not in done
    # Once processed, the next pass copies it.
    (tmp_path / "queued" / "pipeline" / "queue.json").write_text(json.dumps({"state": "processed"}))
    done = await uploader(server, tmp_path).pass_once(asyncio.Event())
    assert "queued" in done and "queued" in server.copies


async def test_busy_is_true_only_while_a_file_is_being_copied(tmp_path, monkeypatch):
    """The survey queue waits on `busy` before its next recording (spec 6.4)."""
    server = FakeServer()
    make_survey(tmp_path, "one", started="2026-12-01T00:00:00+00:00")
    up = uploader(server, tmp_path)
    seen = []
    real_run = ru.SurveyUpload.run

    def spy_run(job):
        seen.append(up.busy)
        return real_run(job)

    monkeypatch.setattr(ru.SurveyUpload, "run", spy_run)
    assert up.busy is False
    await up.pass_once(asyncio.Event())
    assert seen == [True]
    assert up.busy is False


async def test_paused_uploads_nothing_then_goes_on_when_unpaused(tmp_path):
    server = FakeServer()
    make_survey(tmp_path)
    paused = [True]
    up = uploader(server, tmp_path, paused=lambda: paused[0])
    stop = asyncio.Event()
    task = asyncio.ensure_future(up.run(stop))
    await asyncio.sleep(0.1)
    assert server.calls == []
    paused[0] = False
    for _ in range(200):
        if (tmp_path / "sv-1" / retention.COPIED_FILE).exists():
            break
        await asyncio.sleep(0.01)
    stop.set()
    await asyncio.wait_for(task, 2)
    assert (tmp_path / "sv-1" / retention.COPIED_FILE).exists()


async def test_a_pause_mid_file_stops_the_upload_before_its_next_chunk(tmp_path):
    server = FakeServer()
    make_survey(tmp_path, bag=64 * 20)
    paused = [False]
    seen = [0]                      # times the watcher read the pause as True
    gate = threading.Event()

    def chunk(sid, rel, n):
        if n == 128:
            paused[0] = True        # a mission run started
            gate.wait(10)           # hold the worker until the watcher has seen it

    def is_paused():
        if paused[0]:
            seen[0] += 1
        return paused[0]

    server.after_chunk = chunk
    up = uploader(server, tmp_path, paused=is_paused)

    async def release():
        # Not a fixed delay: a loaded machine missed 0.1 s (2026-12-10).
        while not seen[0]:
            await asyncio.sleep(0.01)
        await asyncio.sleep(0.05)   # the watcher sets halt right after it reads True
        gate.set()

    asyncio.ensure_future(release())
    done = await up.pass_once(asyncio.Event())
    assert done == {"sv-1": "halted"}
    received = len(server.copies["sv-1"]["files"]["bag/bag_0.mcap"]["data"])
    assert received == 128
    assert not (tmp_path / "sv-1" / retention.COPIED_FILE).exists()


async def test_a_survey_becoming_active_halts_its_upload(tmp_path):
    server = FakeServer()
    make_survey(tmp_path, bag=64 * 20)
    active = [None]
    seen = [0]
    gate = threading.Event()

    def chunk(sid, rel, n):
        if n == 64:
            active[0] = "sv-1"
            gate.wait(10)

    def which():
        if active[0]:
            seen[0] += 1
        return active[0]

    server.after_chunk = chunk
    up = uploader(server, tmp_path, active=which)

    async def release():            # once the watcher has seen it, not after 0.1 s
        while not seen[0]:
            await asyncio.sleep(0.01)
        await asyncio.sleep(0.05)
        gate.set()

    asyncio.ensure_future(release())
    assert await up.pass_once(asyncio.Event()) == {"sv-1": "halted"}


async def test_the_uploader_survives_the_backend_being_down(tmp_path):
    server = FakeServer()
    server.down = True
    make_survey(tmp_path)
    up = uploader(server, tmp_path)
    stop = asyncio.Event()
    task = asyncio.ensure_future(up.run(stop))
    for _ in range(500):            # not a fixed 0.1 s: a loaded machine missed it
        if up.last_error:
            break
        await asyncio.sleep(0.01)
    assert up.last_error and "could not reach" in up.last_error
    assert not task.done()
    server.down = False
    for _ in range(1000):
        if (tmp_path / "sv-1" / retention.COPIED_FILE).exists():
            break
        await asyncio.sleep(0.01)
    stop.set()
    await asyncio.wait_for(task, 2)
    assert (tmp_path / "sv-1" / retention.COPIED_FILE).exists() and up.last_error is None


async def test_hashing_and_http_run_off_the_event_loop(tmp_path):
    loop_thread = threading.get_ident()
    seen = set()
    server = FakeServer()

    def spy(*a):
        seen.add(threading.get_ident())
        return server(*a)

    make_survey(tmp_path)
    up = ru.RecordingUploader(tmp_path, ru.RecordingClient(BASE, transport=spy), "robot-x",
                              lambda: False, initial_delay_s=0)
    await up.pass_once(asyncio.Event())
    assert seen and loop_thread not in seen


def test_build_honours_recording_upload_off(tmp_path):
    cfg = SimpleNamespace(cloud_api_url=BASE, cloud_api_key="", robot_id="r", recording_upload=False,
                          recording_upload_mbps=0.0)
    up, fetcher = ru.build_recording_upload(cfg, tmp_path, lambda: False, lambda: None)
    assert up is None and fetcher is not None
    up, _ = ru.build_recording_upload(SimpleNamespace(**{**vars(cfg), "recording_upload": True}), tmp_path,
                                      lambda: False, lambda: None)
    assert up is not None


def test_bridge_config_reads_the_env(monkeypatch):
    from config import BridgeConfig

    monkeypatch.setenv("RECORDING_UPLOAD", "false")
    monkeypatch.setenv("RECORDING_UPLOAD_MBPS", "20")
    cfg = BridgeConfig.from_env()
    assert cfg.recording_upload is False and cfg.recording_upload_mbps == 20.0
    monkeypatch.delenv("RECORDING_UPLOAD")
    monkeypatch.delenv("RECORDING_UPLOAD_MBPS")
    cfg = BridgeConfig.from_env()
    assert cfg.recording_upload is True and cfg.recording_upload_mbps == 0.0
    monkeypatch.setenv("RECORDING_UPLOAD_MBPS", "-1")
    with pytest.raises(ValueError, match="RECORDING_UPLOAD_MBPS"):
        BridgeConfig.from_env()


# ---- fetch back ------------------------------------------------------------------------------

def bagless(root: Path, sid="sv-1"):
    """A survey whose recording retention took; the server has it."""
    d = make_survey(root, sid, cameras=70)
    files = local_files(d)
    import shutil
    shutil.rmtree(d / "bag")
    shutil.rmtree(d / "cameras")
    (d / "map.pcd").unlink()
    return d, files


def test_fetch_brings_every_file_back_checked_and_writes_the_marker(tmp_path):
    server = FakeServer()
    d, files = bagless(tmp_path)
    server.seed("sv-1", "robot-x", files)
    seen = []
    got = ru.fetch_recording(client(server), d, server.status("sv-1"), lambda a, b: seen.append((a, b)))
    assert got == sum(len(b) for b in files.values())
    assert local_files(d) == files
    assert not (d / ru.FETCH_DIR).exists()
    assert seen[-1] == (got, got)
    assert {f["path"] for f in marker(d)["files"]} == set(files)
    assert all(c[2].startswith("bytes=") for c in server.calls if c[0] == "GET" and "/files/" in c[1])


def test_fetch_resumes_from_what_is_staged(tmp_path):
    server = FakeServer()
    d, files = bagless(tmp_path)
    server.seed("sv-1", "robot-x", files)
    part = d / ru.FETCH_DIR / "bag" / "bag_0.mcap"
    part.parent.mkdir(parents=True)
    part.write_bytes(files["bag/bag_0.mcap"][:200])
    assert ru.bytes_to_fetch(d, server.status("sv-1")) == sum(len(b) for b in files.values()) - 200
    ru.fetch_recording(client(server), d, server.status("sv-1"))
    first = [c[2] for c in server.calls if "bag_0.mcap" in c[1]][0]
    assert first == "bytes=200-263"
    assert local_files(d) == files


def test_a_fetch_that_fails_its_sha_twice_puts_nothing_in_place(tmp_path):
    server = FakeServer()
    d, files = bagless(tmp_path)
    server.seed("sv-1", "robot-x", files)
    server.corrupt[("sv-1", "bag/bag_0.mcap")] = 2
    with pytest.raises(ru.RecordingError, match="did not match its sha256"):
        ru.fetch_recording(client(server), d, server.status("sv-1"))
    assert not (d / "bag").exists() and not sc.has_recording(d)
    assert not (d / retention.COPIED_FILE).exists()


def test_a_fetch_mismatch_once_is_fetched_again(tmp_path):
    server = FakeServer()
    d, files = bagless(tmp_path)
    server.seed("sv-1", "robot-x", files)
    server.corrupt[("sv-1", "bag/bag_0.mcap")] = 1
    ru.fetch_recording(client(server), d, server.status("sv-1"))
    assert local_files(d) == files


def test_a_fetch_refuses_paths_that_would_leave_the_survey(tmp_path):
    d, _ = bagless(tmp_path)
    bad = {"complete": True, "files": [{"path": "../evil", "size": 1, "sha256": "a" * 64}]}
    with pytest.raises(ru.RecordingError):
        ru.fetch_recording(client(FakeServer()), d, bad)


# ---- REPROCESS_SURVEY with the fetch -----------------------------------------------------------

def rig(tmp_path, fetcher, free_gb=50.0):
    published = []
    pipeline = RecordingPipeline()
    controller = sc.SurveyController(
        schema=schema, robot_id="robot-x", site_id="site-x", runner=FakeRunner(),
        nav_pause=sc.NavPause(tmp_path / "state" / "nav.pause", boot_id=lambda: "boot-1"),
        survey_root=tmp_path / "surveys", state_file=tmp_path / "state" / "survey-active.json",
        publish_status=published.append, publish_map=lambda _f: None, map_spawner=None,
        pipeline=pipeline, lidar_processes=lambda: [], disk_free_gb=lambda _p: free_gb,
        poll_s=0.01, recording_fetcher=fetcher)
    return SimpleNamespace(c=controller, published=published, pipeline=pipeline, root=tmp_path / "surveys")


def server_with_copy(root):
    """The survey as test_survey_reprocess records it, its bag on the server only."""
    sdir = recorded(root)
    files = local_files(sdir)
    server = FakeServer()
    server.seed("sv-1", "robot-x", files)
    import shutil
    shutil.rmtree(sdir / "bag")
    (sdir / "map.pcd").unlink()
    (sdir / "pipeline").mkdir()
    (sdir / "pipeline" / "cloud.pcd").write_bytes(b"PCD")
    return sdir, files, server


async def test_reprocess_fetches_the_recording_back_then_processes(tmp_path):
    r0 = rig(tmp_path, None)
    sdir, files, server = server_with_copy(r0.root)
    r = rig(tmp_path, ru.RecordingFetcher(client(server)))
    result = await r.c.reprocess(reprocess_params(floor_index=0), "operator-1")
    assert result["map_id"] == "map-draft-1"
    assert local_files(sdir) == files and sc.has_recording(sdir)
    assert r.pipeline.kwargs == [{"rebuild": False, "reprocess": True}]
    stages = [s.stage for s in r.published if s.stage]
    assert sc.FETCH_STAGE in stages
    assert any(s.startswith(sc.FETCH_STAGE + " (") and s.endswith(" GB)") for s in stages)
    assert all(s.state == "processing" for s in r.published if s.stage and s.stage.startswith(sc.FETCH_STAGE))
    assert (sdir / retention.COPIED_FILE).exists()


async def test_reprocess_without_a_server_copy_is_refused_no_recording(tmp_path):
    r = rig(tmp_path, ru.RecordingFetcher(client(FakeServer())))
    sdir = recorded(r.root, bag=False)
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.reprocess(reprocess_params())
    assert err.value.code == "REJECTED_SURVEY_NO_RECORDING"
    assert "server has no complete copy" in str(err.value)
    assert not (sdir / "pipeline" / "params.json").exists()


async def test_reprocess_with_an_incomplete_server_copy_is_refused(tmp_path):
    r0 = rig(tmp_path, None)
    _, files, server = server_with_copy(r0.root)
    server.seed("sv-1", "robot-x", files, partial={"bag/bag_0.mcap": 10})
    r = rig(tmp_path, ru.RecordingFetcher(client(server)))
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.reprocess(reprocess_params())
    assert err.value.code == "REJECTED_SURVEY_NO_RECORDING"


async def test_reprocess_with_the_server_down_is_refused_saying_so(tmp_path):
    r0 = rig(tmp_path, None)
    _, _, server = server_with_copy(r0.root)
    server.down = True
    r = rig(tmp_path, ru.RecordingFetcher(client(server)))
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.reprocess(reprocess_params())
    assert err.value.code == "REJECTED_SURVEY_NO_RECORDING"
    assert "could not be asked" in str(err.value)


async def test_reprocess_fetch_refused_when_the_disk_lacks_room(tmp_path):
    r0 = rig(tmp_path, None)
    _, _, server = server_with_copy(r0.root)
    r = rig(tmp_path, ru.RecordingFetcher(client(server)), free_gb=2.0)   # min free is 2 GB
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.reprocess(reprocess_params())
    assert err.value.code == "REJECTED_DISK_FULL"
    assert r.pipeline.calls == []


async def test_a_failed_fetch_fails_the_run_and_keeps_what_was_fetched(tmp_path):
    r0 = rig(tmp_path, None)
    sdir, _, server = server_with_copy(r0.root)
    r = rig(tmp_path, ru.RecordingFetcher(client(server)))
    calls = [0]
    real = server.__call__

    def flaky(*a):
        if a[0] == "GET" and "/files/" in a[1]:
            calls[0] += 1
            if calls[0] == 3:
                raise ru.Unreachable("could not reach the server: reset")
        return real(*a)

    r.c._recording_fetcher = ru.RecordingFetcher(ru.RecordingClient(BASE, transport=flaky))
    result = await r.c.reprocess(reprocess_params())
    assert "could not fetch the recording from the server" in result["error"]
    assert r.pipeline.calls == []
    assert (sdir / ru.FETCH_DIR).exists() and not sc.has_recording(sdir)
    # Process again goes on from there.
    result = await r.c.reprocess(reprocess_params())
    assert result["map_id"] == "map-draft-1" and sc.has_recording(sdir)


async def test_reprocess_with_the_bag_here_never_asks_the_server(tmp_path):
    server = FakeServer()
    r = rig(tmp_path, ru.RecordingFetcher(client(server)))
    recorded(r.root)
    await r.c.reprocess(reprocess_params())
    assert server.calls == []


# ---- the server copy can be deleted: markers are asked again -----------------------------------

def test_reverify_refreshes_verified_at_when_the_server_confirms(tmp_path):
    server = FakeServer()
    d = make_survey(tmp_path)
    assert upload(server, d) == "copied"
    doc = marker(d)
    doc["verified_at"] = 1000.0
    (d / retention.COPIED_FILE).write_text(json.dumps(doc))
    assert retention.copied_files_to_delete(d) is None              # too old to license a delete
    assert ru.reverify_marker(client(server), d, now=5000.0) == "verified"
    assert marker(d)["verified_at"] == 5000.0
    assert retention.copied_files_to_delete(d, now=5001.0) is not None


@pytest.mark.parametrize("how", ["deleted", "incomplete", "different"])
def test_a_marker_the_server_no_longer_confirms_is_removed_and_reuploaded(tmp_path, how):
    server = FakeServer()
    d = make_survey(tmp_path)
    assert upload(server, d) == "copied"
    if how == "deleted":
        del server.copies["sv-1"]
    elif how == "incomplete":
        server.copies["sv-1"]["files"]["map.pcd"]["data"] = bytearray(b"PC")
        server.copies["sv-1"]["files"]["map.pcd"]["complete"] = False
    else:
        server.copies["sv-1"]["files"]["map.pcd"]["sha256"] = "f" * 64
    assert ru.reverify_marker(client(server), d) == "removed"
    assert not (d / retention.COPIED_FILE).exists()
    assert retention.copied_files_to_delete(d) is None


async def test_a_pass_reverifies_then_copies_again_what_the_server_lost(tmp_path):
    server = FakeServer()
    d = make_survey(tmp_path)
    up = uploader(server, tmp_path)
    await up.pass_once(asyncio.Event())
    assert (d / retention.COPIED_FILE).exists()
    del server.copies["sv-1"]                                     # someone deleted the server copy
    server.calls.clear()
    assert await up.pass_once(asyncio.Event()) == {"sv-1": "copied"}
    assert "sv-1" in server.copies and server.status("sv-1")["complete"]
    assert any(c[0] == "PUT" and c[1].endswith("/manifest") for c in server.calls)
    assert (d / retention.COPIED_FILE).exists()


async def test_a_server_that_cannot_be_asked_leaves_the_marker_to_age(tmp_path):
    server = FakeServer()
    d = make_survey(tmp_path)
    up = uploader(server, tmp_path)
    await up.pass_once(asyncio.Event())
    before = marker(d)["verified_at"]
    server.down = True
    with pytest.raises(ru.Unreachable):
        await up.pass_once(asyncio.Event())
    assert marker(d)["verified_at"] == before
    assert retention.copied_files_to_delete(d, now=before + 3601) is None



# ---- the backend's own answers ------------------------------------------------------------------

def test_the_manifest_carries_the_surveys_name_start_and_floor(tmp_path):
    server = FakeServer()
    d = make_survey(tmp_path)
    doc = json.loads((d / "survey.json").read_text())
    doc.update(name="PictSquare 2F", floor_label="2F", floor_index=1)
    (d / "survey.json").write_text(json.dumps(doc))
    upload(server, d)
    sent = server.manifests[0]
    assert sent["name"] == "PictSquare 2F" and sent["floor_label"] == "2F"
    assert sent["started_at"] == "2026-12-01T00:00:00+00:00" and sent["robot_id"] == "robot-x"
    assert "floor_index" not in sent


def test_a_chunk_to_a_file_already_complete_counts_as_done():
    server = FakeServer()
    server.seed("sv-1", "robot-x", {"map.pcd": b"x" * 10})
    answer = client(server).put_chunk("sv-1", "map.pcd", 0, b"x" * 10, 10)
    assert answer == {"path": "map.pcd", "received": 10, "complete": True}


@pytest.mark.parametrize("refusal", [(404, "no_survey"), (400, "robot_mismatch")])
async def test_a_survey_the_server_refuses_is_skipped_not_retried_in_a_loop(tmp_path, refusal):
    server = FakeServer()
    make_survey(tmp_path, "a", started="2026-12-02T00:00:00+00:00")
    make_survey(tmp_path, "b", started="2026-12-01T00:00:00+00:00")
    server.refuse_manifest = refusal
    now = [0.0]
    up = uploader(server, tmp_path, clock=lambda: now[0], skip_survey_s=3600)
    assert await up.pass_once(asyncio.Event()) == {"a": "skipped", "b": "skipped"}
    server.manifests.clear()
    assert await up.pass_once(asyncio.Event()) == {}
    assert server.manifests == []
    server.refuse_manifest = None
    now[0] = 3601
    assert await up.pass_once(asyncio.Event()) == {"a": "copied", "b": "copied"}


async def test_a_full_server_disk_backs_off_an_hour(tmp_path, monkeypatch):
    server = FakeServer()
    make_survey(tmp_path)
    server.refuse_manifest = (507, "disk_full")
    up = uploader(server, tmp_path, disk_full_backoff_s=3600)
    slept = []
    stop = asyncio.Event()

    async def fake_sleep(stop_, seconds, wake=True):
        if seconds:
            slept.append(seconds)
            stop.set()

    monkeypatch.setattr(up, "_sleep", fake_sleep)
    await up.run(stop)
    assert slept[-1] == 3600 and "507" in up.last_error


async def test_a_wrong_key_backs_off_the_whole_pass(tmp_path):
    server = FakeServer(api_key="right")
    make_survey(tmp_path)
    up = ru.RecordingUploader(tmp_path, client(server, "wrong"), "robot-x", lambda: False)
    with pytest.raises(ru.HttpError):
        await up.pass_once(asyncio.Event())


async def test_a_survey_from_another_site_is_skipped_and_the_rest_copy(tmp_path):
    """2026-12-15: a site-dev survey's 403 stopped every COEX recording."""
    server = FakeServer()
    make_survey(tmp_path, "old", started="2026-11-20T00:00:00+00:00")
    make_survey(tmp_path, "new", started="2026-12-15T00:00:00+00:00")
    real = server.__call__

    def guarded(method, url, headers, body, timeout, max_bytes):
        if "/surveys/old/" in url:
            return server._json(403, {"detail": "this device key belongs to robot-x at site coex, not site site-dev"})
        return real(method, url, headers, body, timeout, max_bytes)

    up = uploader(guarded, tmp_path, skip_survey_s=3600)
    done = await up.pass_once(asyncio.Event())
    assert done == {"new": "copied", "old": "skipped"}


def test_a_403_reports_the_server_s_own_words(tmp_path):
    def refuse(method, url, headers, body, timeout, max_bytes):
        return 403, json.dumps({"detail": "this device key belongs to robot-x at site coex, not site site-dev"}).encode()
    with pytest.raises(ru.HttpError, match="not site site-dev"):
        client(refuse).status("old")


async def test_a_copy_made_at_another_site_does_not_stop_the_pass(tmp_path):
    """The site-dev survey had been copied before the robot moved: the
    re-check of its marker got the 403 and stopped every pass."""
    server = FakeServer()
    old = make_survey(tmp_path, "old", started="2026-11-20T00:00:00+00:00")
    upload(server, old)
    assert (old / retention.COPIED_FILE).exists()
    make_survey(tmp_path, "new", started="2026-12-15T00:00:00+00:00")
    real = server.__call__

    def moved(method, url, headers, body, timeout, max_bytes):
        if "/surveys/old/" in url:
            return server._json(403, {"detail": "this device key belongs to robot-x at site coex, not site site-dev"})
        return real(method, url, headers, body, timeout, max_bytes)

    up = uploader(moved, tmp_path, skip_survey_s=3600)
    done = await up.pass_once(asyncio.Event())
    assert done.get("new") == "copied"
    assert (old / retention.COPIED_FILE).exists()


# ---- while the survey queue's auto is paused (0.0.60 fix wave) -----------------------------

def _queued_survey(root, sid, state):
    d = make_survey(root, sid)
    (d / "pipeline").mkdir(exist_ok=True)
    (d / "pipeline" / "queue.json").write_text(json.dumps({"survey_id": sid, "state": state}))
    return d


async def test_while_auto_is_paused_a_queued_recording_is_copied_but_never_a_processing_one(tmp_path):
    server = FakeServer()
    _queued_survey(tmp_path, "queued", "queued")
    _queued_survey(tmp_path, "running", "processing")
    done = await uploader(server, tmp_path, queue_auto=lambda: False).pass_once(asyncio.Event())
    assert set(done) == {"queued"} and set(server.copies) == {"queued"}


async def test_a_broken_queue_setting_reads_as_auto_on(tmp_path):
    server = FakeServer()
    _queued_survey(tmp_path, "queued", "queued")

    def broken():
        raise OSError("unreadable survey-queue.json")

    done = await uploader(server, tmp_path, queue_auto=broken).pass_once(asyncio.Event())
    assert done == {}


async def test_queue_setting_files_drive_the_uploader(tmp_path):
    """main hands the uploader QueueSetting.auto: a missing or corrupt
    survey-queue.json means the default (SURVEY_QUEUE_AUTO, on)."""
    from survey_queue import QueueSetting

    state = tmp_path / "state"
    root = tmp_path / "surveys"
    root.mkdir()
    _queued_survey(root, "queued", "queued")
    setting = QueueSetting(state, default=True)
    server = FakeServer()
    assert await uploader(server, root, queue_auto=lambda: setting.auto).pass_once(asyncio.Event()) == {}
    state.mkdir()
    (state / "survey-queue.json").write_text("{corrupt")
    assert await uploader(server, root, queue_auto=lambda: setting.auto).pass_once(asyncio.Event()) == {}
    setting.set(False, "operator")
    done = await uploader(server, root, queue_auto=lambda: setting.auto).pass_once(asyncio.Event())
    assert set(done) == {"queued"}


def test_main_hands_the_uploader_the_queue_setting():
    import inspect

    import main

    assert "queue_auto=lambda: survey_queue_setting.auto" in inspect.getsource(main)


# ---- never over LTE (2026-12-17) ------------------------------------------------------------

@pytest.mark.parametrize("kind,blocked", [
    ("wifi", False), ("wired", False), ("lte", True), ("hotspot", True), ("unknown", True), (None, True),
])
def test_uplink_gate_allows_only_wifi_and_wired(kind, blocked):
    report = None if kind is None else {"in_use": kind}
    assert ru.UplinkGate(lambda: report).blocked() is blocked


@pytest.mark.parametrize("kind", ["lte", "hotspot", "unknown", None])
def test_over_lte_allows_every_uplink(kind):
    report = None if kind is None else {"in_use": kind}
    assert ru.UplinkGate(lambda: report, over_lte=True).blocked() is False


def test_uplink_gate_logs_once_per_change(caplog):
    kind = ["lte"]
    gate = ru.UplinkGate(lambda: {"in_use": kind[0]})
    with caplog.at_level("INFO", logger="robot_bridge.recording_upload"):
        for _ in range(5):
            gate.blocked()
        kind[0] = "wifi"
        for _ in range(3):
            gate.blocked()
        kind[0] = "lte"
        gate.blocked()
    said = [r.getMessage() for r in caplog.records]
    assert sum("on LTE" in m for m in said) == 2
    assert sum("allows copying again" in m for m in said) == 1
    assert gate.reason == "the robot is on LTE"


def test_a_broken_report_is_an_unknown_uplink():
    def broken():
        raise RuntimeError("no report")

    gate = ru.UplinkGate(broken)
    assert gate.blocked() is True and gate.reason == "the robot's uplink is unknown"


def test_over_lte_comes_from_the_environment(monkeypatch):
    from config import BridgeConfig

    monkeypatch.delenv("RECORDING_UPLOAD_OVER_LTE", raising=False)
    assert BridgeConfig.from_env().recording_upload_over_lte is False
    monkeypatch.setenv("RECORDING_UPLOAD_OVER_LTE", "true")
    assert BridgeConfig.from_env().recording_upload_over_lte is True
    monkeypatch.setenv("RECORDING_UPLOAD_OVER_LTE", "0")
    assert BridgeConfig.from_env().recording_upload_over_lte is False


async def test_on_lte_nothing_is_copied_and_wifi_resumes_mid_file(tmp_path):
    """A file going up when the robot moves onto LTE stops before its next
    chunk; back on WiFi the copy goes on from where the server got to."""
    server = FakeServer()
    make_survey(tmp_path, bag=64 * 20)
    kind = ["wifi"]
    gate_hit = threading.Event()
    hold = threading.Event()

    def chunk(sid, rel, n):
        if n == 128 and not gate_hit.is_set():
            kind[0] = "lte"
            gate_hit.set()
            hold.wait(10)

    server.after_chunk = chunk
    gate = ru.UplinkGate(lambda: {"in_use": kind[0]})
    seen_blocked = threading.Event()

    def paused():
        blocked = gate.blocked()
        if blocked and gate_hit.is_set():
            seen_blocked.set()
        return blocked

    up = uploader(server, tmp_path, copy_blocked=paused)

    async def release():
        # Release the held chunk only once the watcher has read LTE as a
        # pause -- never on a fixed sleep, which a loaded machine misses.
        for _ in range(500):
            if seen_blocked.is_set():
                break
            await asyncio.sleep(0.01)
        hold.set()

    asyncio.ensure_future(release())
    stop = asyncio.Event()
    task = asyncio.ensure_future(up.run(stop))
    for _ in range(300):
        if hold.is_set():
            break
        await asyncio.sleep(0.01)
    await asyncio.sleep(0.1)
    received = len(server.copies["sv-1"]["files"]["bag/bag_0.mcap"]["data"])
    assert received == 128
    assert not (tmp_path / "sv-1" / retention.COPIED_FILE).exists()
    kind[0] = "wifi"
    for _ in range(300):
        if (tmp_path / "sv-1" / retention.COPIED_FILE).exists():
            break
        await asyncio.sleep(0.01)
    stop.set()
    await asyncio.wait_for(task, 2)
    assert (tmp_path / "sv-1" / retention.COPIED_FILE).exists()
    assert len(server.copies["sv-1"]["files"]["bag/bag_0.mcap"]["data"]) == 64 * 20


def test_main_pauses_the_uploader_on_the_uplink():
    import inspect

    import main

    src = inspect.getsource(main)
    assert "UplinkGate(network_status.report" in src
    assert "copy_blocked=upload_uplink.blocked" in src
    assert "upload_uplink.blocked()" not in src      # never the whole pause: re-checks go on


# ---- on LTE: copies wait, re-checks of copies already on the server go on ----

class _CountingServer(FakeServer):
    """Counts what the robot sends: request bodies and the request line + headers."""

    def __init__(self):
        super().__init__()
        self.sent_bodies = 0
        self.sent_header_bytes = 0

    def __call__(self, method, url, headers, body, timeout, max_bytes):
        self.sent_bodies += len(body or b"")
        self.sent_header_bytes += len(f"{method} {url} HTTP/1.1\r\n") + sum(
            len(f"{k}: {v}\r\n") for k, v in headers.items())
        return super().__call__(method, url, headers, body, timeout, max_bytes)


async def test_on_lte_a_copied_recording_is_reverified_and_retention_may_free_it_but_nothing_is_copied(tmp_path):
    server = _CountingServer()
    done = make_survey(tmp_path, "sv-done")
    assert upload(server, done) == "copied"
    doc = marker(done)
    doc["verified_at"] = time.time() - 7200          # two hours on LTE: too old to free
    (done / retention.COPIED_FILE).write_text(json.dumps(doc))
    assert retention.copied_files_to_delete(done) is None
    new = make_survey(tmp_path, "sv-new")             # waiting to be copied
    server.calls.clear()
    server.sent_bodies = 0
    server.sent_header_bytes = 0

    gate = ru.UplinkGate(lambda: {"in_use": "lte"})
    up = uploader(server, tmp_path, copy_blocked=gate.blocked)
    stop = asyncio.Event()
    task = asyncio.ensure_future(up.run(stop))
    for _ in range(300):
        if retention.copied_files_to_delete(done) is not None:
            break
        await asyncio.sleep(0.01)
    await asyncio.sleep(0.1)
    stop.set()
    await asyncio.wait_for(task, 2)

    assert retention.copied_files_to_delete(done) is not None      # re-verified: retention may free it
    assert "sv-new" not in server.copies                           # nothing copied
    assert not (new / retention.COPIED_FILE).exists()
    assert all(c[0] == "GET" for c in server.calls), server.calls  # only status queries
    assert server.sent_bodies == 0                                 # no file bytes at all
    # One GET per copied recording: the request line and headers only.
    assert server.sent_header_bytes < 300 * len(server.calls)


async def test_on_lte_wifi_resumes_copying_promptly(tmp_path):
    server = FakeServer()
    d = make_survey(tmp_path)
    kind = ["lte"]
    gate = ru.UplinkGate(lambda: {"in_use": kind[0]})
    up = uploader(server, tmp_path, copy_blocked=gate.blocked)    # interval_s 3600
    stop = asyncio.Event()
    task = asyncio.ensure_future(up.run(stop))
    await asyncio.sleep(0.1)
    assert "sv-1" not in server.copies
    kind[0] = "wifi"
    for _ in range(300):
        if (d / retention.COPIED_FILE).exists():
            break
        await asyncio.sleep(0.01)
    stop.set()
    await asyncio.wait_for(task, 2)
    assert (d / retention.COPIED_FILE).exists()


async def test_other_pauses_still_stop_the_reverify(tmp_path):
    """Only the uplink lets re-checks through: a survey or mission running
    (paused()) still holds the whole pass, as before."""
    server = FakeServer()
    d = make_survey(tmp_path)
    assert upload(server, d) == "copied"
    server.calls.clear()
    up = uploader(server, tmp_path, paused=lambda: True)
    stop = asyncio.Event()
    task = asyncio.ensure_future(up.run(stop))
    await asyncio.sleep(0.1)
    stop.set()
    await asyncio.wait_for(task, 2)
    assert server.calls == []
