"""Read-only ROS worker: report point-cloud receipt, never publish commands."""

import threading
import time


class CloudMonitor:
    def __init__(self):
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.state = dict(ready=False, error='', publishers=0, received=None,
                          count=0, points=0, frame='')
        self.thread = threading.Thread(target=self._run, name='mid360-status', daemon=False)
        self.thread.start()

    def snapshot(self):
        with self.lock:
            return dict(self.state)

    def _run(self):
        context = node = executor = None
        try:
            import rclpy
            from rclpy.context import Context
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
            from sensor_msgs.msg import PointCloud2
            context = Context()
            rclpy.init(args=[], context=context)
            node = rclpy.create_node('mid360_preview_monitor', context=context)
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.VOLATILE)

            def receive(msg):
                with self.lock:
                    self.state.update(received=time.monotonic(), points=msg.width*msg.height,
                                      frame=msg.header.frame_id, count=self.state['count']+1)

            node.create_subscription(PointCloud2, '/livox/lidar', receive, qos)
            executor = SingleThreadedExecutor(context=context)
            executor.add_node(node)
            next_graph = 0.0
            started = time.monotonic()
            while context.ok() and not self.stop_event.is_set():
                executor.spin_once(timeout_sec=.1)
                now = time.monotonic()
                if now >= next_graph:
                    publishers = node.count_publishers('/livox/lidar')
                    with self.lock:
                        self.state.update(publishers=publishers, ready=now-started >= 1.0)
                    next_graph = now+.5
        except Exception as exc:
            with self.lock:
                self.state.update(ready=False, error=f'{type(exc).__name__}: {exc}')
        finally:
            if executor is not None:
                executor.shutdown()
            if node is not None:
                node.destroy_node()
            if context is not None and context.ok():
                context.shutdown()

    def stop(self):
        self.stop_event.set()

    @property
    def active(self):
        return self.thread.is_alive()
