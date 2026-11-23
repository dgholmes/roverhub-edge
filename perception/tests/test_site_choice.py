"""Perception follows "Move to site" (SET_SITE, 0.0.29): it reads the
bridge's site choice over its own SITE_ID at start, and while it runs it
notices a move and stops, so Restart=always starts it under the new site."""
import json
import threading
from types import SimpleNamespace

import pytest

import site_choice
from config import PerceptionConfig
from main import watch_site

BASE = {"CLOUD_MQTT_URL": "mqtt://10.0.0.5:1884", "SITE_ID": "site-dev", "ROBOT_ID": "robot-dev-01"}


@pytest.fixture
def choice(tmp_path):
    path = tmp_path / "state" / "site.json"
    env = {**BASE, "SITE_CHOICE_FILE": str(path)}

    def write(raw):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(raw if isinstance(raw, bytes) else json.dumps(raw).encode())

    return SimpleNamespace(env=env, write=write, path=path)


def test_config_reads_the_site_choice_over_site_id(choice):
    assert PerceptionConfig.from_env(choice.env).site_id == "site-dev"
    choice.write({"site_id": "site-mall"})
    assert PerceptionConfig.from_env(choice.env).site_id == "site-mall"


def test_the_default_path_is_the_bridges(monkeypatch, tmp_path):
    monkeypatch.setattr(site_choice, "STATE_FILE", str(tmp_path / "site.json"))
    (tmp_path / "site.json").write_text('{"site_id": "site-yard"}', encoding="utf-8")
    assert PerceptionConfig.from_env(BASE).site_id == "site-yard"
    assert site_choice.STATE_FILE.endswith("site.json")


@pytest.mark.parametrize("raw", [b"{broken", b"\xff\xfe\x00garbage\x80", b"", b"[]", b'{"site_id": "a/b"}'])
def test_an_unusable_choice_keeps_site_id(choice, raw):
    choice.write(raw)
    assert PerceptionConfig.from_env(choice.env).site_id == "site-dev"


def test_site_id_is_still_required(choice):
    choice.write({"site_id": "site-mall"})
    env = {k: v for k, v in choice.env.items() if k != "SITE_ID"}
    with pytest.raises(ValueError, match="SITE_ID"):
        PerceptionConfig.from_env(env)


def _watch(choice, config):
    stop, moved = threading.Event(), threading.Event()
    thread = threading.Thread(target=watch_site, args=(config, stop, moved, choice.env, 0.01), daemon=True)
    thread.start()
    return stop, moved, thread


def test_a_move_stops_perception_so_systemd_restarts_it_there(choice):
    config = PerceptionConfig.from_env(choice.env)
    stop, moved, thread = _watch(choice, config)
    assert not moved.wait(0.1)
    choice.write({"site_id": "site-mall"})
    assert moved.wait(2.0) and stop.is_set()
    thread.join(1.0)
    # Started again, it runs at the new site.
    assert PerceptionConfig.from_env(choice.env).site_id == "site-mall"


def test_a_padded_site_id_never_reads_as_a_move(choice):
    """config and the watcher work the site out the same way: "site-a " in
    .env is "site-a" to both, so perception does not restart for ever."""
    env = {**choice.env, "SITE_ID": "site-a "}
    choice.env.update(env)
    config = PerceptionConfig.from_env(choice.env)
    assert config.site_id == "site-a"
    stop, moved, thread = _watch(choice, config)
    assert not moved.wait(0.2)
    stop.set()
    thread.join(1.0)
    assert not moved.is_set()


def test_no_move_no_stop(choice):
    choice.write({"site_id": "site-mall"})
    config = PerceptionConfig.from_env(choice.env)
    stop, moved, thread = _watch(choice, config)
    assert not moved.wait(0.1)
    stop.set()
    thread.join(1.0)
    assert not moved.is_set()
