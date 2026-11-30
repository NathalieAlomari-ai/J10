"""Live stream to the SHM media server: addresses, the restart logic, and the camera's
two-image setup, against fakes (no camera, no ffmpeg, no network)."""

import sys
import types

import numpy as np
import pytest

from cv_node.config import CVNodeConfig
from cv_node.stream import (Streamer, build_url, default_stream_name, mask, quick_test_commands,
                            stream_name, viewer_urls)

SERVER = "rtmp://uat.example.com:1935"


def config(**overrides):
    return CVNodeConfig(stream_url=SERVER, stream_name="jn10-test", **overrides)


# -- addresses --------------------------------------------------------------------------------

def test_url_is_server_slash_name_like_the_dji_drones():
    assert build_url(config()) == "rtmp://uat.example.com:1935/jn10-test"


def test_trailing_slash_on_the_server_is_fine():
    assert build_url(CVNodeConfig(stream_url=SERVER + "/", stream_name="a")) == SERVER + "/a"


def test_login_goes_on_the_end_url_encoded():
    url = build_url(config(stream_user="jn10", stream_pass="p&ss word"))
    assert url == SERVER + "/jn10-test?user=jn10&pass=p%26ss%20word"


def test_password_never_appears_in_logs():
    url = build_url(config(stream_user="jn10", stream_pass="secret"))
    assert "secret" not in mask(url)
    assert mask(url).endswith("pass=***")
    assert "secret" not in repr(config(stream_pass="secret"))  # the startup log line


def test_only_rtmp_is_accepted():
    with pytest.raises(ValueError, match="rtmp://"):
        build_url(CVNodeConfig(stream_url="http://uat.example.com", stream_name="a"))


@pytest.mark.parametrize("bad", ["jn 10", "jn10/a", "a?b"])
def test_stream_name_must_be_a_plain_path(bad):
    with pytest.raises(ValueError):
        stream_name(CVNodeConfig(stream_url=SERVER, stream_name=bad))


def test_default_name_comes_from_the_pis_serial(tmp_path):
    serial = tmp_path / "serial-number"
    serial.write_bytes(b"10000000ABCDEF12\x00")
    assert default_stream_name(serial) == "jn10-abcdef12"


def test_default_name_without_a_serial(tmp_path):
    assert default_stream_name(tmp_path / "missing") == "jn10"


def test_viewer_urls_use_mediamtxs_ports():
    assert viewer_urls(config()) == (
        "WebRTC http://uat.example.com:8889/jn10-test  |  "
        "HLS http://uat.example.com:8888/jn10-test/index.m3u8")


def test_quick_test_pipeline():
    camera, ffmpeg = quick_test_commands(config(), "rtmp://x/y")
    assert ["--width", "960"] == camera[camera.index("--width"):camera.index("--width") + 2]
    assert "--inline" in camera  # headers repeated, so a late viewer can start
    assert camera[camera.index("--rotation") + 1] == "180"  # JN-10's upside-down camera
    assert ffmpeg[-3:] == ["-f", "flv", "rtmp://x/y"]
    assert ["-c", "copy"] == ffmpeg[ffmpeg.index("-c"):ffmpeg.index("-c") + 2]  # no re-encode


# -- the streamer -----------------------------------------------------------------------------

class FakeProcess:
    def __init__(self):
        self.code = None

    def poll(self):
        return self.code


class FakeOutput:
    def __init__(self, url):
        self.url = url
        self.ffmpeg = FakeProcess()


class FakePicam2:
    def __init__(self, fail_starts=0):
        self.started = []
        self.stopped = 0
        self.fail_starts = fail_starts

    def start_encoder(self, encoder, output):
        if self.fail_starts:
            self.fail_starts -= 1
            raise RuntimeError("no network")
        self.started.append((encoder, output))

    def stop_encoder(self):
        self.stopped += 1


def make_streamer(picam2, **config_overrides):
    return Streamer(picam2, config(**config_overrides), encoder_factory=lambda: "h264",
                    output_factory=FakeOutput, check_interval_s=0.01, first_retry_s=1, max_retry_s=4)


def test_start_pushes_to_the_server():
    picam2 = FakePicam2()
    streamer = make_streamer(picam2)
    streamer.start()
    try:
        assert streamer.alive()
        encoder, output = picam2.started[0]
        assert output.url == SERVER + "/jn10-test"
    finally:
        streamer.stop()
    assert picam2.stopped == 1


def test_a_dropped_stream_is_restarted():
    picam2 = FakePicam2()
    streamer = make_streamer(picam2)
    assert streamer._start_once()
    picam2.started[-1][1].ffmpeg.code = 1  # ffmpeg exits: the network dropped
    assert not streamer.alive()
    streamer.check()
    assert streamer.alive()
    assert len(picam2.started) == 2 and picam2.stopped == 1
    assert streamer.restarts == 1


def test_a_failing_start_never_raises_and_backs_off():
    picam2 = FakePicam2(fail_starts=3)
    streamer = make_streamer(picam2)
    assert not streamer._start_once()  # logged, not raised
    streamer.check()
    streamer.check()
    assert streamer._retry_s == 4  # 1 -> 2 -> 4, capped at max_retry_s
    streamer.check()  # the server is back
    assert streamer.alive()


def test_a_healthy_stream_is_left_alone():
    picam2 = FakePicam2()
    streamer = make_streamer(picam2)
    streamer._start_once()
    for _ in range(3):
        streamer.check()
    assert len(picam2.started) == 1 and picam2.stopped == 0


# -- the camera: one exposure, a big image for the stream and a small one for the CV ----------

class FakeCamera:
    instances = []

    def __init__(self):
        self.config = None
        self.encoders = []
        FakeCamera.instances.append(self)

    def create_video_configuration(self, **kwargs):
        return kwargs

    def configure(self, cfg):
        self.config = cfg

    def start(self):
        pass

    def stop(self):
        pass

    def set_controls(self, controls):
        pass

    def capture_array(self, name="main"):
        w, h = self.config[name]["size"]
        if self.config[name]["format"] == "YUV420":
            yuv = np.zeros((h * 3 // 2, w), dtype=np.uint8)
            yuv[:h] = 200  # bright luma, neutral chroma below
            yuv[h:] = 128
            return yuv
        return np.zeros((h, w, 3), dtype=np.uint8)

    def start_encoder(self, encoder, output):
        self.encoders.append((encoder, output))

    def stop_encoder(self):
        pass


@pytest.fixture
def fake_picamera2(monkeypatch):
    FakeCamera.instances.clear()
    picamera2 = types.ModuleType("picamera2")
    picamera2.Picamera2 = FakeCamera
    encoders = types.ModuleType("picamera2.encoders")
    encoders.H264Encoder = lambda **kw: ("H264Encoder", kw)
    outputs = types.ModuleType("picamera2.outputs")
    outputs.FfmpegOutput = FakeOutput
    libcamera = types.ModuleType("libcamera")
    libcamera.Transform = lambda **kw: ("Transform", kw)
    for name, module in [("picamera2", picamera2), ("picamera2.encoders", encoders),
                         ("picamera2.outputs", outputs), ("libcamera", libcamera)]:
        monkeypatch.setitem(sys.modules, name, module)
    return FakeCamera


def test_camera_without_a_stream_is_unchanged(fake_picamera2):
    from cv_node.camera import PiCamera2Source

    source = PiCamera2Source(320, 240, rotation_deg=180)
    cam = fake_picamera2.instances[0]
    assert cam.config["main"] == {"size": (320, 240), "format": "RGB888"}
    assert "lores" not in cam.config
    assert source.read().shape == (240, 320, 3)
    assert cam.encoders == []


def test_camera_with_a_stream_encodes_the_big_image_and_hands_the_cv_the_small_one(fake_picamera2):
    from cv_node.camera import PiCamera2Source

    source = PiCamera2Source(320, 240, rotation_deg=180, stream=config())
    try:
        cam = fake_picamera2.instances[0]
        assert cam.config["main"] == {"size": (960, 720), "format": "YUV420"}
        assert cam.config["lores"] == {"size": (320, 240), "format": "YUV420"}
        assert cam.config["controls"] == {"FrameDurationLimits": (40000, 40000)}  # 25 fps
        assert cam.config["transform"][1] == {"hflip": 1, "vflip": 1}  # still upside down

        frame = source.read()
        assert frame.shape == (240, 320, 3)  # BGR, what the CV always got
        # Converted from YUV, not raw planes: Y=200 with neutral color is an even gray of
        # (200 - 16) * 255/219 = 214 (video-range BT.601, what OpenCV assumes).
        assert int(frame.min()) == int(frame.max())  # an even gray
        assert abs(int(frame.max()) - 214) <= 1

        encoder, output = cam.encoders[0]
        assert encoder == ("H264Encoder", {"bitrate": 2_000_000, "repeat": True, "iperiod": 25})
        assert output.url == "-f flv " + SERVER + "/jn10-test"  # ffmpeg's arguments: RTMP
    finally:
        source.close()


def test_a_bad_stream_setting_never_stops_the_camera(fake_picamera2):
    from cv_node.camera import PiCamera2Source

    source = PiCamera2Source(320, 240, rotation_deg=0,
                             stream=CVNodeConfig(stream_url="http://wrong", stream_name="a"))
    assert source.read().shape == (240, 320, 3)  # flying still works, stream logged as failed
    source.close()


def test_create_frame_source_streams_only_when_a_server_is_set(fake_picamera2, monkeypatch):
    from cv_node import camera

    seen = {}
    monkeypatch.setattr(camera, "PiCamera2Source",
                        lambda *a, **kw: seen.setdefault("stream", kw.get("stream")))
    camera.create_frame_source(CVNodeConfig())
    assert seen.pop("stream") is None
    camera.create_frame_source(config())
    assert seen.pop("stream").stream_url == SERVER
