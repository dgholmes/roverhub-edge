"""GO2RTC SELF-HEAL (video_relay.py, 2026-12-13): go2rtc up without its
/api/webrtc route is restarted by the bridge, and nothing else is."""
from __future__ import annotations

import pytest

from video_relay import GO2RTC_ROUTE_MISSING, HEAL_BACKOFF_S, HEAL_MAX_QUICK, HEAL_MIN_INTERVAL_S, \
    Go2rtcHealer, WebRtcSignalProxy, go2rtc_route_missing

OFFER = b"v=0\r\no=- 1 1 IN IP4 0.0.0.0\r\n"


class Clock:
    def __init__(self) -> None:
        self.t = 1000.0

    def __call__(self) -> float:
        return self.t


def healer(get=None, pid=891, clock=None):
    ended = []
    h = Go2rtcHealer("http://127.0.0.1:1984", get=get or (lambda url, timeout: (405, b"")),
                     find_pid=lambda: pid, end=ended.append, clock=clock or Clock())
    return h, ended


def test_the_fingerprint_is_only_a_missing_route():
    # Measured on rover-jetson: a missing route, and a healthy route's bare GET.
    assert go2rtc_route_missing(404, b"404 page not found\n")
    assert not go2rtc_route_missing(405, b"")
    # go2rtc's own refusals say what is wrong.
    assert not go2rtc_route_missing(404, b"stream not found")
    assert not go2rtc_route_missing(500, GO2RTC_ROUTE_MISSING)


def test_a_missing_route_restarts_go2rtc_once_a_minute_at_most():
    clock = Clock()
    h, ended = healer(clock=clock)
    assert h.notice(404, b"404 page not found\n")
    assert ended == [891]
    clock.t += 5
    assert not h.notice(404, b"404 page not found\n")  # the back camera's offer, same moment
    clock.t += HEAL_MIN_INTERVAL_S
    assert h.notice(404, b"404 page not found\n")
    assert ended == [891, 891]


def test_other_refusals_never_restart_it():
    h, ended = healer()
    assert not h.notice(404, b"stream not found")
    assert not h.notice(500, b"something else")
    assert ended == []


def test_it_backs_off_after_restarts_that_did_not_help():
    clock = Clock()
    h, ended = healer(clock=clock)
    for _ in range(HEAL_MAX_QUICK):
        assert h.notice(404, GO2RTC_ROUTE_MISSING)
        clock.t += HEAL_MIN_INTERVAL_S
    assert not h.notice(404, GO2RTC_ROUTE_MISSING)
    clock.t += HEAL_BACKOFF_S
    assert h.notice(404, GO2RTC_ROUTE_MISSING)
    assert len(ended) == HEAL_MAX_QUICK + 1


def test_the_probe_heals_before_anyone_opens_a_camera_and_resets_when_the_route_is_back():
    answers = [(404, b"404 page not found\n"), (405, b"")]
    clock = Clock()
    h, ended = healer(get=lambda url, timeout: answers.pop(0), clock=clock)
    assert h.probe()
    assert ended == [891]
    assert not h.probe()  # back: the run of quick restarts starts again
    clock.t += HEAL_MIN_INTERVAL_S
    for _ in range(HEAL_MAX_QUICK):
        assert h.notice(404, GO2RTC_ROUTE_MISSING)
        clock.t += HEAL_MIN_INTERVAL_S


def test_a_go2rtc_that_does_not_answer_is_left_to_systemd():
    def down(url, timeout):
        raise ConnectionRefusedError("go2rtc down")
    h, ended = healer(get=down)
    assert not h.probe()
    assert ended == []


@pytest.mark.parametrize("pid,end_error", [(None, None), (891, PermissionError("not ours"))])
def test_it_says_how_to_restart_by_hand_when_it_cannot(caplog, pid, end_error):
    def end(p):
        raise end_error
    h = Go2rtcHealer("http://x", get=lambda u, t: (405, b""), find_pid=lambda: pid,
                     end=end if end_error else (lambda p: None), clock=Clock())
    assert not h.notice(404, GO2RTC_ROUTE_MISSING)
    assert "sudo systemctl restart roverhub-go2rtc.service" in caplog.text


def test_the_proxy_tells_the_browser_to_try_again_while_go2rtc_restarts():
    h, ended = healer()
    proxy = WebRtcSignalProxy("http://127.0.0.1:1984", post=lambda *a: (404, b"404 page not found\n"), healer=h)
    assert proxy.answer("front", OFFER) == (503, b"go2rtc is restarting")
    assert ended == [891]
    # Within the minute: a plain refusal, no second restart.
    assert proxy.answer("back", OFFER) == (502, b"go2rtc refused the offer")
    assert ended == [891]


def test_a_proxy_without_a_healer_is_unchanged():
    proxy = WebRtcSignalProxy("http://x", post=lambda *a: (404, b"404 page not found\n"))
    assert proxy.answer("front", OFFER) == (502, b"go2rtc refused the offer")
