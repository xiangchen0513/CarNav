import os
import time
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import numpy as np
import pytest
import rclpy
import yaml
from cv_bridge import CvBridge
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from camera_config.loader import default_config_file, load_config
from camera_ros2.subscriber import ROSCamera
from gptask.apps.getRealsense import Realsense2Part
from gptask import grasp_task, place_task
from gptask.apps import yolo_manager


def test_adapter_delegates_configuration_and_wait():
    with patch.object(ROSCamera, '__init__', return_value=None) as init:
        camera = Realsense2Part(camera_config_file='/tmp/custom.yaml')
        init.assert_called_once_with(config_file='/tmp/custom.yaml')
    with patch.object(ROSCamera, 'read', return_value='frame') as read:
        assert camera.wait_for_frame(0.25) == 'frame'
        read.assert_called_once_with(timeout_sec=0.25)
    assert Realsense2Part.return_data is ROSCamera.return_data
    assert Realsense2Part.close is ROSCamera.close


def test_task_defaults_use_robot_calibration():
    expected = load_config()['camera']
    for module in (grasp_task, place_task, yolo_manager):
        assert module._default_camera_config_file() == default_config_file()
        np.testing.assert_array_equal(
            module._load_camera_intrinsics(), expected['intrinsics'])
    intrinsics, transform = grasp_task._load_camera_config()
    np.testing.assert_array_equal(intrinsics, expected['intrinsics'])
    np.testing.assert_array_equal(transform, expected['extrinsics_cam2gripper'])
    np.testing.assert_array_equal(place_task._load_camera_extrinsics(), transform)


def test_custom_calibration_and_place_subscription_use_same_file(tmp_path):
    config = load_config()
    config['camera']['intrinsics'][0][0] = 700.0
    config['camera']['extrinsics_cam2gripper'][0][3] = 0.123
    path = str(tmp_path / 'custom.yaml')
    with open(path, 'w') as stream:
        yaml.safe_dump(config, stream)
    for module in (grasp_task, place_task, yolo_manager):
        assert module._load_camera_intrinsics(path)[0, 0] == 700.0
    assert grasp_task._load_camera_config(path)[1][0, 3] == 0.123
    assert place_task._load_camera_extrinsics(path)[0, 3] == 0.123
    task = SimpleNamespace(camera_config_file=path, get_logger=MagicMock())
    with patch.object(place_task, 'Realsense2Part') as factory:
        place_task.PlaceTask._open_camera(task)
        factory.assert_called_once_with(camera_config_file=path)


def test_camera_preview_is_robot_layer_alias():
    from camera_ros2.preview import main
    from gptask.camera_preview import main as legacy_main
    assert main is legacy_main


@pytest.mark.skipif(os.environ.get('GPTASK_TEST_ROS') != '1', reason='requires local ROS middleware')
def test_ros_rgbd_transport_without_hardware(tmp_path):
    config = load_config()
    config['ros']['color_topic'] = '/gptask_test/color'
    config['ros']['depth_topic'] = '/gptask_test/depth'
    path = tmp_path / 'transport.yaml'
    path.write_text(yaml.safe_dump(config))
    rclpy.init(args=[])
    publisher = rclpy.create_node('gptask_test_publisher')
    color_pub = publisher.create_publisher(Image, '/gptask_test/color', qos_profile_sensor_data)
    depth_pub = publisher.create_publisher(Image, '/gptask_test/depth', qos_profile_sensor_data)
    bridge = CvBridge()
    color = bridge.cv2_to_imgmsg(np.zeros((480, 640, 3), np.uint8), encoding='bgr8')
    depth = bridge.cv2_to_imgmsg(np.full((480, 640), 600, np.uint16), encoding='16UC1')
    try:
        with Realsense2Part(camera_config_file=path) as camera:
            deadline = time.monotonic() + 8
            while time.monotonic() < deadline:
                stamp = publisher.get_clock().now().to_msg()
                color.header.stamp = stamp
                depth.header.stamp = stamp
                color_pub.publish(color)
                depth_pub.publish(depth)
                try:
                    camera.wait_for_frame(0.05)
                    break
                except TimeoutError:
                    pass
            camera.wait_for_frame(1)
            assert camera.return_data()[1][0, 0] == 600
    finally:
        publisher.destroy_node()
        rclpy.shutdown()
