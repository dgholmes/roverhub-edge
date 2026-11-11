"""seen_ids: the bounded memory of command ids the bridge has already taken."""
import threading

import pytest

from seen_ids import MAX_AGE_S, MAX_IDS, SeenIds


class Mono:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def test_first_sight_is_none_and_a_repeat_says_how_long_ago():
    mono = Mono()
    seen = SeenIds(monotonic=mono)
    assert seen.check_and_remember("a") is None
    mono.t += 2.5
    assert seen.check_and_remember("a") == pytest.approx(2.5)
    assert seen.check_and_remember("b") is None
    assert len(seen) == 2


def test_a_repeat_does_not_keep_an_id_alive():
    mono = Mono()
    seen = SeenIds(max_age_s=10.0, monotonic=mono)
    seen.check_and_remember("a")
    for _ in range(3):
        mono.t += 3.0
        assert seen.check_and_remember("a") is not None
    # 10.5 s after it was first seen it is gone, however often it repeated.
    mono.t += 1.5
    assert seen.check_and_remember("a") is None


def test_forgets_by_age():
    mono = Mono()
    seen = SeenIds(max_age_s=60.0, monotonic=mono)
    seen.check_and_remember("a")
    mono.t += 60.0
    assert seen.check_and_remember("a") is not None  # exactly at the edge: still held
    mono.t += 0.1
    assert seen.check_and_remember("a") is None


def test_forgets_the_oldest_past_the_count():
    seen = SeenIds(max_ids=3, monotonic=Mono())
    for cid in ("a", "b", "c", "d"):
        seen.check_and_remember(cid)
    assert len(seen) == 3
    assert seen.check_and_remember("b") is not None
    assert seen.check_and_remember("a") is None  # evicted by "d"


def test_memory_stays_bounded_under_a_long_drive():
    # A DRIVE keepalive at 1 Hz for a day.
    mono = Mono()
    seen = SeenIds(monotonic=mono)
    for i in range(86_400):
        mono.t += 1.0
        seen.check_and_remember(f"drive-{i}")
    assert len(seen) <= MAX_IDS


def test_defaults_cover_the_redelivery_window():
    assert MAX_IDS >= 1024 and MAX_AGE_S >= 15 * 60.0


@pytest.mark.parametrize("kw", [{"max_ids": 0}, {"max_age_s": 0.0}])
def test_a_memory_that_holds_nothing_is_refused(kw):
    with pytest.raises(ValueError):
        SeenIds(**kw)


def test_two_threads_offering_the_same_id_run_it_once():
    seen = SeenIds()
    firsts = []
    barrier = threading.Barrier(8)

    def offer():
        barrier.wait()
        if seen.check_and_remember("same") is None:
            firsts.append(1)

    threads = [threading.Thread(target=offer) for _ in range(8)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    assert firsts == [1]
