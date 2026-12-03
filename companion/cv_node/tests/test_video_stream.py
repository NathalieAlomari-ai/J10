"""H264StreamServer with real local sockets and fake encoder buffers: what the viewer gets,
and that the encoder's side never waits for the network."""

import socket
import time

from cv_node.video_stream import H264StreamServer, starts_keyframe

KEY = b"\x00\x00\x00\x01\x67" + b"K" * 20   # SPS first: a keyframe buffer
DELTA = b"\x00\x00\x00\x01\x41" + b"d" * 20  # a non-IDR slice


def wait_for(predicate, timeout=2.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.005)
    return False


def connect(server):
    viewer = socket.create_connection(("127.0.0.1", server.port), timeout=2.0)
    assert wait_for(lambda: server._client is not None)
    return viewer


def read_exactly(sock, n):
    out = b""
    while len(out) < n:
        chunk = sock.recv(n - len(out))
        if not chunk:
            break
        out += chunk
    return out


def test_keyframe_detection():
    assert starts_keyframe(KEY)
    assert starts_keyframe(b"\x00\x00\x01\x27xyz")  # 3-byte start code, nal_ref_idc set
    assert not starts_keyframe(DELTA)
    assert not starts_keyframe(b"")
    assert not starts_keyframe(b"\x01\x02\x03\x04\x05")


def test_no_viewer_means_writes_go_nowhere_and_return_at_once():
    server = H264StreamServer(0, host="127.0.0.1")
    try:
        started = time.monotonic()
        for _ in range(1000):
            assert server.write(KEY) == len(KEY)
        assert time.monotonic() - started < 0.5
        assert server._queue.empty()
    finally:
        server.close()


def test_viewer_gets_video_starting_at_a_keyframe():
    server = H264StreamServer(0, host="127.0.0.1")
    viewer = connect(server)
    try:
        server.write(DELTA)  # mid-GOP: useless without its keyframe, so not sent
        server.write(KEY)
        server.write(DELTA)
        assert read_exactly(viewer, len(KEY) + len(DELTA)) == KEY + DELTA
    finally:
        viewer.close()
        server.close()


def test_a_full_queue_drops_and_resyncs_at_the_next_keyframe_without_blocking():
    server = H264StreamServer(0, host="127.0.0.1", max_queued=3)
    viewer = connect(server)
    try:
        # A tiny send buffer and a viewer that reads nothing: the queue has to fill.
        server._client.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4096)
        started = time.monotonic()
        server.write(KEY)
        for _ in range(500):  # the viewer reads nothing: queue and socket fill up
            server.write(DELTA * 100)
        assert time.monotonic() - started < 1.0  # the encoder side never waited
        assert server.dropped > 0
        assert server._resync is True
        server.write(DELTA)
        assert server._resync is True  # still waiting for a keyframe
        server.write(KEY)
        assert server._resync is False
    finally:
        viewer.close()
        server.close()


def test_a_new_viewer_replaces_the_old_one_and_a_leaving_viewer_is_noticed():
    server = H264StreamServer(0, host="127.0.0.1")
    first = connect(server)
    old_client = server._client
    second = socket.create_connection(("127.0.0.1", server.port), timeout=2.0)
    try:
        assert wait_for(lambda: server._client is not None and server._client is not old_client)
        server.write(KEY)
        assert read_exactly(second, len(KEY)) == KEY
        second.close()
        for _ in range(50):  # sends to a closed viewer fail; the server lets it go
            server.write(KEY)
            if server._client is None:
                break
            time.sleep(0.02)
        assert server._client is None
    finally:
        first.close()
        server.close()


def test_encoder_sink_is_a_real_binary_file_object():
    import io

    from cv_node.video_stream import EncoderSink

    server = H264StreamServer(0, host="127.0.0.1")
    try:
        sink = EncoderSink(server)
        assert isinstance(sink, io.BufferedIOBase) and sink.writable()
        assert sink.write(KEY) == len(KEY)
    finally:
        server.close()
