"""Latest-frame preview tests with synthetic images, never a hardware connection."""

import os
import time

import numpy as np
import pytest
from cv_bridge import CvBridge

from camera_config.loader import load_config
from camera_ros2.preview_stream import PreviewBuffer, PreviewStream, thumbnail


@pytest.fixture
def preview():
    clock = [10.0]
    buffer = PreviewBuffer(load_config()['preview'], clock=lambda: clock[0])
    return buffer, clock, CvBridge()


def color(bridge):
    pixels = np.zeros((480, 640, 3), np.uint8)
    pixels[:, :, 2] = 255
    return bridge.cv2_to_imgmsg(pixels, 'bgr8')


def depth(bridge):
    return bridge.cv2_to_imgmsg(np.full((480, 640), 1000, np.uint16), '16UC1')


def test_independent_streams_timeout_and_recovery(preview):
    buffer, clock, bridge = preview
    assert all(frame is None for frame, _ in buffer.snapshot().values())
    buffer.receive('color', color(bridge), 0)
    buffer.process(bridge)
    frame, error = buffer.snapshot()['color']
    assert not error
    assert frame.rgb.shape == (240, 320, 3)
    assert tuple(frame.rgb[0, 0]) == (255, 0, 0)
    assert buffer.snapshot()['depth'][0] is None
    clock[0] += 1.1
    buffer.receive('depth', depth(bridge), 0)
    buffer.process(bridge)
    assert buffer.snapshot()['color'] == (None, '图像超时')
    assert buffer.snapshot()['depth'][0] is not None
    buffer.receive('color', color(bridge), 0)
    buffer.process(bridge)
    assert buffer.snapshot()['color'][0] is not None


def test_latest_only_and_resize_does_not_refresh_age(preview):
    buffer, clock, bridge = preview
    message = color(bridge)
    for _ in range(100):
        buffer.receive('color', message, 0)
    assert len(buffer.messages) == 1
    buffer.process(bridge)
    first = buffer.snapshot()['color'][0]
    buffer.set_size(160, 80)
    clock[0] += .5
    buffer.process(bridge)
    resized = buffer.snapshot()['color'][0]
    assert resized.rgb.shape == (80, 106, 3)
    assert resized.received == first.received
    assert resized.revision != first.revision
    clock[0] += .6
    assert buffer.snapshot()['color'][0] is None


def test_pause_clears_frames_resume_requires_new_image(preview):
    buffer, _, bridge = preview
    buffer.receive('color', color(bridge), 0)
    buffer.process(bridge)
    buffer.set_enabled(False)
    buffer.receive('color', color(bridge), 0)
    buffer.process(bridge)
    assert not buffer.messages
    assert buffer.snapshot()['color'] == (None, '预览已暂停')
    buffer.set_enabled(True)
    assert buffer.snapshot()['color'] == (None, '等待图像')
    buffer.receive('color', color(bridge), 0)
    buffer.process(bridge)
    assert buffer.snapshot()['color'][0] is not None


def test_decode_failure_isolated_and_recovers(preview):
    buffer, _, bridge = preview
    buffer.receive('color', color(bridge), 0)
    buffer.receive('depth', color(bridge), 0)
    buffer.process(bridge)
    assert '解码失败' in buffer.snapshot()['depth'][1]
    assert buffer.snapshot()['color'][0] is not None
    buffer.receive('depth', depth(bridge), 0)
    buffer.process(bridge)
    assert buffer.snapshot()['depth'][0] is not None


@pytest.mark.parametrize('stamp', [8, 12])
def test_source_timestamp_rejects_delayed_or_future_frames(preview, stamp):
    buffer, _, bridge = preview
    message = color(bridge)
    message.header.stamp.sec = stamp
    buffer.receive('color', message, 10)
    buffer.process(bridge)
    assert buffer.snapshot()['color'] == (None, '图像时间戳过期 / 不匹配')
    message.header.stamp.sec = 10
    buffer.receive('color', message, 10)
    buffer.process(bridge)
    assert buffer.snapshot()['color'][0] is not None


def test_depth_invalid_black_and_saturated_range():
    bridge = CvBridge()
    message = bridge.cv2_to_imgmsg(np.array([[0, 1000, 2000, 3000]], np.uint16), '16UC1')
    pixels = thumbnail(message, 'depth', bridge, (320, 240), 2000)
    assert tuple(pixels[0, 0]) == (0, 0, 0)
    np.testing.assert_array_equal(pixels[0, 2], pixels[0, 3])
    assert np.any(pixels[0, 1] != pixels[0, 2])


@pytest.mark.skipif(os.environ.get('CAMERA_ROS_TEST') != '1',
                    reason='Opt-in DDS test: isolated ROS_DOMAIN_ID, no hardware')
def test_preview_transport_independent_streams_and_clean_shutdown():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    rclpy.init(args=[])
    publisher = rclpy.create_node('synthetic_teleop_camera')
    camera = None
    try:
        camera = PreviewStream()
        assert camera.snapshot()['color'][0] is None
        rgb_pub = publisher.create_publisher(Image, camera.config['ros']['color_topic'], qos_profile_sensor_data)
        dep_pub = publisher.create_publisher(Image, camera.config['ros']['depth_topic'], qos_profile_sensor_data)
        bridge = CvBridge()

        def receive(kind, pub, message):
            deadline = time.monotonic() + 6
            while time.monotonic() < deadline:
                message.header.stamp = publisher.get_clock().now().to_msg()
                pub.publish(message)
                if camera.snapshot()[kind][0] is not None:
                    return
                time.sleep(.05)
            pytest.fail(f'No {kind} preview received')

        receive('color', rgb_pub, color(bridge))
        assert camera.snapshot()['depth'][0] is None
        receive('depth', dep_pub, depth(bridge))
        time.sleep(camera.settings['stale_timeout_sec'] + .3)
        assert all(frame is None for frame, _ in camera.snapshot().values())
        receive('color', rgb_pub, color(bridge))
        camera.close()
        assert not camera._thread.is_alive()
        camera.close()
    finally:
        if camera is not None:
            camera.close()
        publisher.destroy_node()
        rclpy.shutdown()
