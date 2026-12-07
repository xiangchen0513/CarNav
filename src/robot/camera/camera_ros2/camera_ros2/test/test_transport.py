import os
import time

import numpy as np
import pytest
import rclpy
from cv_bridge import CvBridge
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from camera_ros2.subscriber import ROSCamera


@pytest.mark.skipif(os.environ.get('CAMERA_ROS_TEST') != '1',
                    reason='Opt-in DDS test: use an isolated ROS_DOMAIN_ID, no hardware needed')
def test_synchronized_topic_transport():
    rclpy.init(args=[])
    publisher = rclpy.create_node('synthetic_rgbd_camera')
    camera = None
    try:
        camera = ROSCamera()
        rgb_pub = publisher.create_publisher(
            Image, camera.config['ros']['color_topic'], qos_profile_sensor_data)
        dep_pub = publisher.create_publisher(
            Image, camera.config['ros']['depth_topic'], qos_profile_sensor_data)
        bridge = CvBridge()
        rgb = bridge.cv2_to_imgmsg(np.zeros((480, 640, 3), dtype=np.uint8), 'bgr8')
        dep = bridge.cv2_to_imgmsg(np.full((480, 640), 321, dtype=np.uint16), '16UC1')
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            rgb.header.stamp = dep.header.stamp = publisher.get_clock().now().to_msg()
            rgb_pub.publish(rgb)
            dep_pub.publish(dep)
            if camera._ready.wait(0.05):
                break
        frame = camera.read(timeout_sec=1)
        assert frame.color.shape == (480, 640, 3)
        assert frame.depth_mm[0, 0] == 321
        assert frame.sequence > 0
        camera.close()
        assert not camera._thread.is_alive()
        camera.close()
    finally:
        if camera is not None:
            camera.close()
        publisher.destroy_node()
        rclpy.shutdown()
