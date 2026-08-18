import http.client

import time



import pytest



from stream_manager import _FrameBuffer, MJPEG_BOUNDARY, StreamManager





@pytest.fixture

def manager():

    m = StreamManager(host="127.0.0.1", port=0)

    m.start()

    yield m

    m.stop()





def test_frame_handler_updates_the_named_camera_buffer(manager):

    handler = manager.frame_handler("front")

    assert manager._buffers["front"].latest() is None



    handler(b"\xff\xd8fakejpeg", "camera2_optical_frame")



    assert manager._buffers["front"].latest() == b"\xff\xd8fakejpeg"





def test_unknown_camera_returns_404(manager):

    conn = http.client.HTTPConnection("127.0.0.1", manager.port, timeout=2)

    conn.request("GET", "/video/nonexistent")

    resp = conn.getresponse()

    assert resp.status == 404

    conn.close()





def test_bad_path_returns_404(manager):

    conn = http.client.HTTPConnection("127.0.0.1", manager.port, timeout=2)

    conn.request("GET", "/not-video")

    resp = conn.getresponse()

    assert resp.status == 404

    conn.close()





def test_mjpeg_stream_relays_the_latest_frame_byte_for_byte(manager):

    """Regression-shaped test for the core promise of stream_manager: a

    frame handed to frame_handler() must show up, unmodified, in the HTTP

    multipart response -- no re-encoding, since frames already arrive

    JPEG-compressed from the robot's own camera stack (E1)."""

    handler = manager.frame_handler("front")

    handler(b"\xff\xd8\xff\xe0firstframe", "camera2_optical_frame")



    conn = http.client.HTTPConnection("127.0.0.1", manager.port, timeout=2)

    conn.request("GET", "/video/front")

    resp = conn.getresponse()



    assert resp.status == 200

    assert f"boundary={MJPEG_BOUNDARY}".encode() in resp.getheader("Content-Type").encode()



    # Read until we've seen the frame bytes appear in the stream, bounded by

    # a real wall-clock timeout so a bug can never hang the test suite.

    deadline = time.monotonic() + 3

    collected = b""

    while b"firstframe" not in collected and time.monotonic() < deadline:

        chunk = resp.read1(4096)  # read1: whatever is available, don't block for a full buffer

        if not chunk:

            break

        collected += chunk



    assert b"firstframe" in collected

    assert MJPEG_BOUNDARY.encode() in collected

    conn.close()





def test_updated_frame_replaces_the_relayed_content(manager):

    handler = manager.frame_handler("front")

    handler(b"\xff\xd8oldframe", "camera2_optical_frame")



    conn = http.client.HTTPConnection("127.0.0.1", manager.port, timeout=2)

    conn.request("GET", "/video/front")

    resp = conn.getresponse()



    handler(b"\xff\xd8newframe", "camera2_optical_frame")



    deadline = time.monotonic() + 3

    collected = b""

    while b"newframe" not in collected and time.monotonic() < deadline:

        chunk = resp.read1(4096)  # read1: whatever is available, don't block for a full buffer

        if not chunk:

            break

        collected += chunk



    assert b"newframe" in collected

    conn.close()





def test_each_frame_is_sent_exactly_once(manager):
    """The relay used to poll the latest-frame slot every 50ms and re-send
    whatever was in it, so a camera publishing slower than the poll rate had its
    frames transmitted repeatedly -- wasted bandwidth on exactly the link most
    likely to be constrained, and worse the slower the camera ran (measured
    against the real robot: ~18fps camera vs 20fps poll duplicated ~10% of
    frames; a 5fps camera would go out 4x over)."""
    handler = manager.frame_handler("front")
    handler(b"onlyonce", "camera2_optical_frame")

    conn = http.client.HTTPConnection("127.0.0.1", manager.port, timeout=2)
    conn.request("GET", "/video/front")
    resp = conn.getresponse()
    assert resp.status == 200

    deadline = time.monotonic() + 3
    collected = b""
    while b"onlyonce" not in collected and time.monotonic() < deadline:
        chunk = resp.read1(4096)
        if not chunk:
            break
        collected += chunk

    assert collected.count(b"onlyonce") == 1

    # Give the old polling behaviour ample time to re-send it, then confirm
    # nothing more arrived.
    time.sleep(0.4)
    extra = b""
    try:
        resp.fp.raw._sock.settimeout(0.3)
        extra = resp.read1(4096)
    except (OSError, AttributeError):
        pass
    assert b"onlyonce" not in extra
    conn.close()


def test_a_new_frame_wakes_the_stream():
    buffer = _FrameBuffer()
    buffer.update(b"jpeg1")

    jpeg, seq = buffer.wait_for_frame(0, timeout=5)

    assert jpeg == b"jpeg1"
    assert seq == 1


def test_wait_for_frame_reports_no_change_on_timeout():
    buffer = _FrameBuffer()
    buffer.update(b"jpeg1")

    # The caller already sent seq 1. It must be told nothing changed rather than
    # handed the same frame again to re-transmit.
    _, seq = buffer.wait_for_frame(1, timeout=0.05)

    assert seq == 1


def test_sequence_increments_per_update():
    buffer = _FrameBuffer()
    assert buffer.sequence() == 0
    buffer.update(b"a")
    buffer.update(b"b")
    assert buffer.sequence() == 2
    assert buffer.latest() == b"b"


def test_a_disconnected_client_is_reaped_even_while_the_camera_is_silent(manager):
    """The leak this fixes: the relay only noticed a dead client when it tried to
    write, and it only writes when a new frame arrives. A camera that has gone
    quiet -- robot powered down, DDS link pulled -- produces no writes at all, so
    every client that walked away stayed parked in wait_for_frame forever, one
    ThreadingHTTPServer thread each, holding its buffers.

    Measured on the Jetson after the robot was unplugged for four days: 22 live
    threads and a CLOSE-WAIT socket the bridge never closed.
    """
    import socket

    manager.frame_handler("front")(b"\xff\xd8seed", "f")
    port = manager.port

    sock = socket.create_connection(("127.0.0.1", port), timeout=5)
    sock.sendall(b"GET /video/front HTTP/1.1\r\nHost: x\r\n\r\n")
    # Read the seed frame so the stream is genuinely established, not merely
    # accepted -- otherwise the test could pass on a connection that never
    # entered the wait loop.
    sock.recv(64)
    deadline = time.time() + 3
    while manager.active_streams == 0 and time.time() < deadline:
        time.sleep(0.05)
    assert manager.active_streams == 1

    # Client goes away. No further frames are published, so nothing will ever
    # attempt a write on this connection.
    sock.close()

    deadline = time.time() + 6
    while manager.active_streams > 0 and time.time() < deadline:
        time.sleep(0.1)
    assert manager.active_streams == 0, "the relay never reaped the dead connection"


def test_active_streams_returns_to_zero_after_a_normal_disconnect(manager):
    import socket

    manager.frame_handler("front")(b"\xff\xd8seed", "f")
    sock = socket.create_connection(("127.0.0.1", manager.port), timeout=5)
    sock.sendall(b"GET /video/front HTTP/1.1\r\nHost: x\r\n\r\n")
    sock.recv(64)
    sock.close()

    deadline = time.time() + 6
    while manager.active_streams > 0 and time.time() < deadline:
        time.sleep(0.1)
    assert manager.active_streams == 0
