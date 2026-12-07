"""Opt-in real RViz/X11 check using only synthetic ROS data, no driver launch."""

import argparse
import math
import os
import struct
import sys
import threading
import time

from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import QApplication

from robot_ui.mid360_preview import PreviewWindow


class SyntheticCloud:
    def __init__(self):
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self.run)
        self.thread.start()

    def run(self):
        import rclpy
        from rclpy.context import Context
        from sensor_msgs.msg import PointCloud2, PointField
        context = Context()
        rclpy.init(args=[], context=context)
        node = rclpy.create_node('synthetic_mid360_preview', context=context)
        pub = node.create_publisher(PointCloud2, '/livox/lidar', 1)
        cloud = PointCloud2()
        cloud.header.frame_id = 'livox_frame'
        cloud.height, cloud.width = 1, 3000
        cloud.fields = [PointField(name=name, offset=i*4, datatype=PointField.FLOAT32, count=1)
                        for i, name in enumerate(('x', 'y', 'z', 'intensity'))]
        cloud.point_step, cloud.row_step = 16, 3000*16
        cloud.is_dense = True
        cloud.data = b''.join(struct.pack('<ffff',
            (1+i/1000)*math.cos(i*.04), (1+i/1000)*math.sin(i*.04),
            i/1500-1, float(i % 150)) for i in range(3000))
        try:
            while not self.stop_event.is_set():
                cloud.header.stamp = node.get_clock().now().to_msg()
                pub.publish(cloud)
                self.stop_event.wait(.1)
        finally:
            node.destroy_node()
            context.shutdown()


def main():
    if int(os.environ.get('ROS_DOMAIN_ID', '0')) < 100 or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('Use isolated ROS_DOMAIN_ID >= 100 and ROS_LOCALHOST_ONLY=1')
    parser = argparse.ArgumentParser()
    parser.add_argument('--standalone', action='store_true')
    parser.add_argument('--software-rendering', action='store_true')
    parser.add_argument('--screenshot')
    options = parser.parse_args()
    app = QApplication([])
    window = PreviewWindow(software=options.software_rendering)
    cloud = SyntheticCloud()
    window.show()
    outcome = [1]
    started, ready_at = time.monotonic(), [None]
    timer = QTimer()

    def capture():
        if window.embed.foreign is not None:
            from Xlib import display
            connection = display.Display()
            try:
                native = connection.create_resource_object('window', int(window.embed.foreign.winId()))
                geometry, attributes = native.get_geometry(), native.get_attributes()
                pos = connection.screen().root.translate_coords(native, 0, 0)
                container = window.embed.container
                origin = container.mapToGlobal(container.rect().topLeft())
                print(f'RViz origin={pos.x},{pos.y}; container origin={origin.x()},{origin.y()}; '
                      f'parent={native.query_tree().parent.id:#x}, container={int(container.winId()):#x}', flush=True)
                print(f'NATIVE: map_state={attributes.map_state}, size={geometry.width}x{geometry.height}; '
                      f'container_visible={window.embed.container.isVisible()}, '
                      f'container_size={window.embed.container.width()}x{window.embed.container.height()}', flush=True)
            finally:
                connection.close()
        if options.screenshot:
            # Foreign/native child windows may not appear in a backing-store
            # capture. Capture the actual visible screen region instead.
            origin = window.mapToGlobal(window.rect().topLeft())
            from PIL import ImageGrab
            ImageGrab.grab(bbox=(origin.x(), origin.y(), origin.x()+window.width(), origin.y()+window.height()),
                           xdisplay=os.environ['DISPLAY']).save(options.screenshot)

    def check():
        ready = window.rviz.active and window.rviz.process.poll() is None
        ready = ready and (options.standalone or window.embed.foreign is not None)
        ready = ready and window.monitor.snapshot()['count'] > 5
        now = time.monotonic()
        if ready and ready_at[0] is None:
            ready_at[0] = now
        if ready_at[0] is not None and ready and now-ready_at[0] > 3:
            print('SMOKE READY: real RViz running, synthetic point cloud received', flush=True)
            capture()
            outcome[0] = 0
            finish()
        elif now-started > 40:
            print('SMOKE FAILED: no ready RViz preview within 40 seconds', flush=True)
            capture()
            finish()

    def finish():
        timer.stop()
        cloud.stop_event.set()
        window.close()

    timer.timeout.connect(check)
    timer.start(200)
    QTimer.singleShot(500, lambda: window.start_rviz(embedded=not options.standalone))
    try:
        app.exec_()
    finally:
        cloud.stop_event.set()
        cloud.thread.join(timeout=3)
    assert not window.rviz.active and not window.lidar.active
    if window.rviz.last_code != 0:
        print(f'SMOKE FAILED: RViz shutdown code={window.rviz.last_code}', flush=True)
        return 1
    return outcome[0]


if __name__ == '__main__':
    sys.exit(main())
