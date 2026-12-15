"""The HTTP client: the streamed multipart body, errors in plain words, retries."""
from __future__ import annotations

import json

import pytest

from fake_backend import FakeBackend, parse_multipart
from survey_pipeline import backend as b


def test_multipart_length_is_what_is_sent(tmp_path):
    big = tmp_path / "cloud.pcd"
    big.write_bytes(bytes(range(256)) * 5000)
    form = b.Multipart({"site_id": "site-a", "name": "Öffice"}, [("cloud", big, "s.pcd", "application/octet-stream")])
    sent = []
    body = b"".join(form.chunks(sent.append))
    assert len(body) == len(form) == sum(sent)
    parts = parse_multipart(form.content_type, body)
    assert parts["cloud"]["data"] == big.read_bytes()
    assert parts["name"]["data"].decode() == "Öffice"


def test_refusals_carry_the_servers_reason():
    assert "CLOUD_API_KEY" in b.describe_refusal(401, "sign in to continue")
    unregistered = "the cloud does not know which site rover-1 is at yet: ..."
    assert "try again" in b.describe_refusal(403, unregistered)
    other_site = "this device key belongs to rover-1 at site a, not site b"
    assert other_site in b.describe_refusal(403, other_site)


def test_http_errors_are_not_retried_and_404_map_is_none():
    with FakeBackend(api_key="k") as server:
        client = b.BackendClient(server.url, "k", sleep=lambda s: None)
        assert client.get_map("map-x") is None
        with pytest.raises(b.BackendError) as caught:
            b.BackendClient(server.url, "wrong").get_map("map-x")
        assert caught.value.status == 401 and "sign in to continue" in str(caught.value)
        assert server.requests.count(("GET", "/maps/map-x")) == 2


def test_connection_failures_are_retried_then_named():
    dead = FakeBackend()
    url = dead.url
    dead.server.server_close()
    waits = []
    client = b.BackendClient(url, sleep=waits.append, timeout_s=1.0)
    with pytest.raises(b.BackendError, match="could not reach the cloud"):
        client.get_job("job-1")
    assert len(waits) == b.ATTEMPTS - 1


def test_wait_job_reports_a_failed_job_with_its_reason():
    with FakeBackend() as server:
        server.jobs["j"] = {"job_id": "j", "status": "running", "final": "failed",
                            "error": "cannot find the floor", "polls": 0}
        client = b.BackendClient(server.url, sleep=lambda s: None)
        updates = []
        with pytest.raises(b.BackendError, match="cannot find the floor"):
            client.wait_job("j", timeout_s=10, poll_s=0, on_update=updates.append)
        assert [u["status"] for u in updates] == ["running", "failed"]


def test_wait_job_names_a_failed_merge_fit_as_a_fit():
    """E5: a failed merge_fit job is not "could not make a map"."""
    with FakeBackend() as server:
        server.jobs["j"] = {"job_id": "j", "kind": "merge_fit", "status": "running", "final": "failed",
                            "error": "the floor is gone", "polls": 0}
        client = b.BackendClient(server.url, sleep=lambda s: None)
        with pytest.raises(b.BackendError) as caught:
            client.wait_job("j", timeout_s=10, poll_s=0)
        message = str(caught.value)
        assert "could not fit the survey onto the map" in message and "the floor is gone" in message
        assert "make a map" not in message


def test_wait_job_times_out():
    with FakeBackend() as server:
        server.jobs["j"] = {"job_id": "j", "status": "running", "final": "running",
                            "stage": "levelling", "polls": 0}
        ticks = iter(range(0, 10000, 100))
        client = b.BackendClient(server.url, sleep=lambda s: None)
        with pytest.raises(b.BackendError, match="did not finish"):
            client.wait_job("j", timeout_s=150, poll_s=0, clock=lambda: next(ticks))


def test_no_cloud_address():
    with pytest.raises(b.BackendError, match="CLOUD_API_URL"):
        b.BackendClient("")


def test_put_moved_is_multipart_in_the_survey_frame(tmp_path):
    moved = tmp_path / "moved.json"
    moved.write_text(json.dumps({"version": 1, "blobs": [{"id": "b001"}]}))
    pcd = tmp_path / "moved.pcd"
    pcd.write_bytes(b"PCD")
    with FakeBackend() as server:
        server.maps["m"] = {"site_map": {}, "files": {0: {}}}
        answer = b.BackendClient(server.url).put_moved("m", 0, moved, pcd)
    assert answer["moved_cloud_replaced"] is True and answer["added"] == ["b001"]
    assert server.moved_puts[0]["frame"] == "survey" and server.moved_puts[0]["cloud"] == b"PCD"


# --------------------------------------------------------------------------
# the merge routes (roverhub-backend maps/merge_routes.py), on the wire
# --------------------------------------------------------------------------

class _Answer:
    def __init__(self, status, body, headers=None):
        self.status, self._body = status, body
        self.headers = _Headers(headers or {})

    def read(self):
        return self._body

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False


class _Headers(dict):
    def items(self):
        return list(super().items())


def test_merge_routes_round_trip_on_the_wire(tmp_path, monkeypatch):
    import re
    import urllib.parse as up
    import urllib.request as ur

    from survey_pipeline.backend import BackendClient

    sent = []
    answers = [
        _Answer(202, b'{"job": {"job_id": "j1", "status": "queued"}, "merge_id": "mrg-1"}'),
        _Answer(200, b'{"merge_id": "mrg-1", "state": "ready"}',
                {"X-Origin-XY-M": "-3.25,1.5", "X-Size-Cells": "120,80", "X-Resolution-M": "0.05"}),
        _Answer(200, b'{"merge_id": "mrg-1", "has_planning": true}'),
    ]

    def urlopen(request, timeout=None):
        data = request.data
        if data is not None and not isinstance(data, (bytes, bytearray)):
            data = b"".join(data)
        sent.append((request.get_method(), request.full_url, dict(request.header_items()), data))
        return answers.pop(0)

    monkeypatch.setattr(ur, "urlopen", urlopen)
    cloud, track = tmp_path / "c.pcd", tmp_path / "t.csv"
    cloud.write_bytes(b"PCDDATA")
    track.write_bytes(b"t,x,y,z\n")
    client = BackendClient("http://cloud.test", "key-1")

    posted = client.post_merge("map office/1", 0, {"survey_id": "srv-test", "kind": "tail"},
                               [("cloud", cloud, "srv-test.pcd", "application/octet-stream"),
                                ("track", track, "track.csv", "text/csv")])
    assert posted["merge_id"] == "mrg-1"
    method, url, headers, body = sent[0]
    assert method == "POST" and url == "http://cloud.test/maps/map%20office%2F1/floors/0/merges"
    assert headers["Authorization"] == "Bearer key-1"
    assert headers["Content-type"].startswith("multipart/form-data; boundary=")
    assert int(headers["Content-length"]) == len(body)
    names = re.findall(rb'name="([^"]+)"(?:; filename="([^"]+)")?', body)
    assert names == [(b"survey_id", b""), (b"kind", b""), (b"cloud", b"srv-test.pcd"),
                     (b"track", b"track.csv")]
    assert b"PCDDATA" in body and b"\r\ntail\r\n" in body

    pending = client.get_pending_merge("map office/1", 0)
    assert sent[1][0] == "GET" and sent[1][1].endswith("/floors/0/merges/pending")
    assert pending["canvas"] == {"origin_xy_m": [-3.25, 1.5], "size_cells": [120, 80],
                                 "resolution_m": 0.05}

    T = [0.9396926207859084, -0.3420201433256687, 0.0, 3.0000000000000004,
         0.3420201433256687, 0.9396926207859084, 0.0, -2.0, 0.0, 0.0, 1.0, 1e-17,
         0.0, 0.0, 0.0, 1.0]
    client.put_merge_planning("map office/1", 0, "mrg/1", b"P5\n2 1\n255\n\x00\xfe",
                              origin_xy_m=(-3.2, 1.55), resolution_m=0.05, T_map_survey=T)
    method, url, headers, body = sent[2]
    path, _, query = url.partition("?")
    assert method == "PUT" and path.endswith("/floors/0/merges/mrg%2F1/planning")
    assert headers["Content-type"] == "image/x-portable-graymap" and body.startswith(b"P5")
    q = {k: v[0] for k, v in up.parse_qs(query, strict_parsing=True).items()}
    assert set(q) == {"origin_x_m", "origin_y_m", "resolution_m", "T_map_survey"}
    assert (float(q["origin_x_m"]), float(q["origin_y_m"]), float(q["resolution_m"])) == (-3.2, 1.55, 0.05)
    # the stamp: 16 comma-separated numbers that read back to exactly the fit's
    stamp = q["T_map_survey"].split(",")
    assert len(stamp) == 16 and [float(v) for v in stamp] == T
