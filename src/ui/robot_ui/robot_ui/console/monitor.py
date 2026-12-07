"""Single ROS executor thread. Publish snapshots, never control the robot."""
from dataclasses import replace
import json
import threading
import time

from .hardware import Snapshot


class HardwareMonitor:
    def __init__(self):
        self._lock = threading.Lock()
        self._state = Snapshot()
        self._preview = None
        self._preview_error = ''
        self._stop = threading.Event()
        self.thread = threading.Thread(target=self._run, name='console-ros', daemon=True)
        self.thread.start()

    def snapshot(self):
        with self._lock:
            return self._state

    def preview(self, size=None):
        if self._preview is None:
            return {key: (None, self._preview_error or '等待图像') for key in ('color', 'depth')}
        if size is not None:
            self._preview.set_size(*size)
        return self._preview.snapshot()

    def _update(self, **fields):
        with self._lock:
            self._state = replace(self._state, **fields)

    def stop(self):
        self._stop.set()

    def _run(self):
        context = node = executor = None
        try:
            import rclpy
            from camera_config.loader import load_config
            from rclpy.context import Context
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.qos import QoSProfile, ReliabilityPolicy
            from sensor_msgs.msg import Image, Imu, LaserScan, PointCloud2
            from nav_msgs.msg import OccupancyGrid
            from lifecycle_msgs.srv import GetState
            from lifecycle_msgs.msg import State
            from std_msgs.msg import String

            context = Context()
            rclpy.init(args=[], context=context)
            node = rclpy.create_node('hardware_console_monitor', context=context)
            config = load_config()
            ros = config['ros']
            try:
                from camera_ros2.preview_stream import PreviewBuffer
                from cv_bridge import CvBridge
                bridge = CvBridge()
                # Only the console scales with its window; other viewers keep their own limits.
                self._preview = PreviewBuffer(dict(config['preview'], max_width=config['stream']['width'],
                                                   max_height=config['stream']['height']))
            except ImportError as exc:
                self._preview_error = f'预览组件不可用：{exc}'
            topics = {'map': (OccupancyGrid, '/map'), 'imu': (Imu, '/imu/data'), 'cloud': (PointCloud2, '/livox/lidar'),
                      'scan': (LaserScan, '/scan'), 'arm': (String, '/arm/teleop/status'),
                      'color': (Image, ros['color_topic']), 'depth': (Image, ros['depth_topic'])}
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            received, arm = {}, {}

            def callback(key):
                def receive(msg):
                    nonlocal arm
                    if key == 'arm':
                        arm = json.loads(msg.data)
                    if self._preview is not None and key in ('color', 'depth'):
                        self._preview.receive(key, msg, node.get_clock().now().nanoseconds * 1e-9)
                    received[key] = time.monotonic()
                return receive

            for key, (kind, topic) in topics.items():
                decode = key == 'arm' or (key in ('color', 'depth') and self._preview is not None)
                node.create_subscription(kind, topic, callback(key), qos, raw=not decode)
            executor = SingleThreadedExecutor(context=context)
            executor.add_node(node)
            began = time.monotonic()
            next_graph = 0
            next_image = 0
            nav_state = node.create_client(GetState, '/bt_navigator/get_state')
            pending = None
            requested = active_at = float('-inf')
            while not self._stop.is_set() and context.ok():
                executor.spin_once(timeout_sec=.1)
                now = time.monotonic()
                if self._preview is not None and now >= next_image:
                    self._preview.process(bridge)
                    next_image = now + 1 / config['preview']['fps']
                if now < next_graph:
                    continue
                nodes = frozenset(ns.rstrip('/') + '/' + name for name, ns in node.get_node_names_and_namespaces())
                publishers = {k for k, (_, t) in topics.items() if node.count_publishers(t)}
                if node.count_publishers('/robot_description'):
                    publishers.add('description')
                if node.count_publishers('/cmd_vel'):
                    publishers.add('cmd_vel')
                if pending is not None and pending.done():
                    if not pending.exception() and pending.result().current_state.id == State.PRIMARY_STATE_ACTIVE:
                        active_at = now
                    else:
                        active_at = float('-inf')
                    pending = None
                if pending is not None and now - requested > 2:
                    nav_state.remove_pending_request(pending)
                    pending = None
                if pending is None and '/bt_navigator' in nodes and nav_state.service_is_ready() and now-requested >= 1:
                    pending = nav_state.call_async(GetState.Request())
                    requested = now
                self._update(ready=now - began >= 2, graph_at=now, nodes=nodes,
                             nav_active='/bt_navigator' in nodes and now-active_at < 2,
                             camera_node='/' + ros['namespace'].strip('/') + '/' + ros['name'].strip('/'),
                             publishers=frozenset(publishers), received=dict(received), arm=arm)
                next_graph = now + .5
        except Exception as exc:
            self._update(error=f'ROS 监测失败：{exc}')
        finally:
            if executor is not None:
                executor.shutdown()
            if node is not None:
                node.destroy_node()
            if context is not None and context.ok():
                context.shutdown()
