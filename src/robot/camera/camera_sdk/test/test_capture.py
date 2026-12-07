import sys
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest

from camera_sdk.realsense import SDKCamera


@pytest.fixture
def sdk(monkeypatch):
    state = SimpleNamespace(scale=0.001, error=None, streams=[], stopped=False)
    stopped = threading.Event()
    color = np.zeros((480, 640, 3), dtype=np.uint8)
    color[:, :, 0] = 42
    depth = np.full((480, 640), 500, dtype=np.uint16)
    color_frame = SimpleNamespace(get_data=lambda: color, get_timestamp=lambda: 1234,
                                  get_frame_timestamp_domain=lambda: 'hardware_clock')
    depth_frame = SimpleNamespace(get_data=lambda: depth)
    pair = SimpleNamespace(get_color_frame=lambda: color_frame,
                           get_depth_frame=lambda: depth_frame)

    class Pipeline:
        def start(self, config):
            sensor = SimpleNamespace(get_depth_scale=lambda: state.scale)
            device = SimpleNamespace(first_depth_sensor=lambda: sensor)
            return SimpleNamespace(get_device=lambda: device)

        def wait_for_frames(self, timeout):
            if stopped.wait(0.01):
                raise RuntimeError('stopped')
            if state.error:
                raise state.error
            return pair

        def stop(self):
            state.stopped = True
            stopped.set()

    fake = SimpleNamespace(
        pipeline=Pipeline,
        config=lambda: SimpleNamespace(enable_stream=lambda *args: state.streams.append(args)),
        stream=SimpleNamespace(color='color', depth='depth'),
        format=SimpleNamespace(bgr8='bgr8', z16='z16'),
        align=lambda _: SimpleNamespace(process=lambda frames: frames),
    )
    monkeypatch.setitem(sys.modules, 'pyrealsense2', fake)
    return state


@pytest.mark.parametrize('scale,expected', [(0.001, 500), (0.0001, 50)])
def test_mm_and_close(sdk, scale, expected):
    sdk.scale = scale
    with SDKCamera() as camera:
        frame = camera.read()
        assert frame.color[0, 0].tolist() == [42, 0, 0]
        assert frame.depth_mm[0, 0] == pytest.approx(expected)
        assert frame.timestamp_sec == 1.234
        assert frame.timestamp_domain == 'hardware_clock'
        assert frame.sequence > 0
        assert sdk.streams[0] == ('color', 640, 480, 'bgr8', 15)
        assert sdk.streams[1] == ('depth', 640, 480, 'z16', 15)
    camera.close()
    assert sdk.stopped
    assert not camera._thread.is_alive()
    with pytest.raises(RuntimeError, match='closed'):
        camera.read()


def test_disconnect_does_not_return_old_frame(sdk):
    with SDKCamera() as camera:
        camera.read()
        sdk.error = RuntimeError('USB disconnected')
        camera._thread.join(timeout=1)
        with pytest.raises(RuntimeError, match='USB disconnected'):
            camera.read()


def test_stale_frame(sdk):
    with SDKCamera() as camera:
        camera.read()
        camera._stop.set()
        camera._thread.join(timeout=1)
        time.sleep(0.02)
        with pytest.raises(TimeoutError, match='fresh'):
            camera.read(timeout_sec=0.001)


def test_preview_without_display(monkeypatch):
    from camera_sdk.preview import main
    monkeypatch.delenv('DISPLAY', raising=False)
    monkeypatch.delenv('WAYLAND_DISPLAY', raising=False)
    assert main([]) == 1
