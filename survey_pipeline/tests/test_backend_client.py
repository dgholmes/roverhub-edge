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
