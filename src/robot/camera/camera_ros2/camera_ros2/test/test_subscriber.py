import threading
import time

import numpy as np
import pytest
from cv_bridge import CvBridge

from camera_config.loader import load_config
from camera_ros2.subscriber import ROSCamera


@pytest.fixture
def camera():
    # Test decoding and freshness without creating a DDS participant or hardware.
    obj = ROSCamera.__new__(ROSCamera)
    obj.config = load_config()
    obj._lock = threading.Lock()
    obj._ready = threading.Event()
    obj._frame = obj._error = None
    obj._closed = False
    obj._sequence = 0
    obj._bridge = CvBridge()
    return obj


def pair(encoding='16UC1', width=640):
    bridge = CvBridge()
    color = np.zeros((480, width, 3), dtype=np.uint8)
    color[:, :, 0] = 42
    rgb = bridge.cv2_to_imgmsg(color, encoding='rgb8')
    dep = bridge.cv2_to_imgmsg(np.full((480, width), 500, dtype=np.uint16), encoding='16UC1')
    dep.encoding = encoding
    return rgb, dep


def test_conversion_sequence_and_mm(camera):
    rgb, dep = pair()
    rgb.header.stamp.sec = 100
    camera._on_frames(rgb, dep)
    frame = camera.read()
    assert frame.color[0, 0].tolist() == [0, 0, 42]
    assert frame.depth_mm[0, 0] == 500
    assert frame.timestamp_sec == 100
    rgb.header.stamp.sec = 1
    camera._on_frames(rgb, dep)
    assert camera.read().sequence == frame.sequence + 1
    assert camera.return_data()[2] == 2


@pytest.mark.parametrize('encoding,width', [('32FC1', 640), ('16UC1', 320)])
def test_invalid_frame(camera, encoding, width):
    camera._on_frames(*pair())
    camera._on_frames(*pair(encoding, width))
    with pytest.raises(RuntimeError, match='subscription failed'):
        camera.read()


def test_no_frames_and_stale(camera):
    with pytest.raises(TimeoutError, match='synchronized'):
        camera.read(timeout_sec=0.001)
    camera._on_frames(*pair())
    time.sleep(0.01)
    with pytest.raises(TimeoutError, match='fresh'):
        camera.read(timeout_sec=0.001)
