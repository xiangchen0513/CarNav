"""Hardware configuration and status policy; independent of Qt and ROS."""
from dataclasses import dataclass, field


LABELS = {'chassis': '底盘', 'imu': 'IMU', 'lidar': 'MID360', 'arm': '机械臂', 'camera': 'D435 相机'}
NODES = {'chassis': {'serial_node'}, 'imu': {'imuDriverNode'},
         'lidar': {'livox_lidar_publisher', 'pointcloud_to_laserscan', 'scan_reprojector'},
         'arm': {'arm_control', 'xarm6_control_node'}, 'camera': set()}
STREAMS = {'chassis': (), 'imu': ('imu',), 'lidar': ('cloud', 'scan'),
           'arm': ('arm',), 'camera': ('color', 'depth')}


@dataclass(frozen=True)
class Configuration:
    chassis: bool = True
    imu: bool = True
    lidar: bool = True
    arm: bool = True
    camera: bool = True
    model: str = 'auto'
    motion: bool = False

    def selected(self, key):
        return getattr(self, key) and (key != 'imu' or self.chassis)

    def command(self):
        flags = {'use_chassis': self.chassis, 'use_imu': self.selected('imu'), 'use_mid360': self.lidar,
                 'use_arm': self.arm, 'use_camera': self.camera}
        args = [k + ':=false' for k, v in flags.items() if not v]
        if self.model != 'auto':
            args.append('arm_model:=' + self.model)
        if self.arm and self.motion:
            args.append('arm_allow_motion:=true')
        return ['ros2', 'launch', 'bringup', 'run_mobile_manipulator.launch.py', *args]


@dataclass(frozen=True)
class Snapshot:
    ready: bool = False
    error: str = ''
    graph_at: float = 0
    nodes: frozenset = frozenset()
    publishers: frozenset = frozenset()
    received: dict = field(default_factory=dict)
    arm: dict = field(default_factory=dict)
    camera_node: str = '/camera/camera'
    nav_active: bool = False

    def visible(self, key):
        return (bool(self.publishers.intersection(STREAMS[key]))
                or bool(self.nodes.intersection('/' + n for n in NODES[key]))
                or (key == 'camera' and self.camera_node in self.nodes))


def start_blocker(config, snap, now):
    if snap.error or not snap.ready or now - snap.graph_at > 3:
        return snap.error or '等待 ROS 设备发现'
    if not any(config.selected(k) for k in LABELS):
        return '请至少选择一个设备'
    conflicts = [label for k, label in LABELS.items() if config.selected(k) and snap.visible(k)]
    if 'description' in snap.publishers or '/robot_state_publisher' in snap.nodes:
        conflicts.append('整车模型')
    if conflicts:
        return '已有外部实例：' + '、'.join(conflicts) + '。请勿重复启动。'
    return ''


def task_blocker(snap, now):
    if any(n.rsplit('/', 1)[-1] in {'cartographer_node', 'bt_navigator'} for n in snap.nodes):
        return '请先退出建图或导航任务'
    if now - snap.received.get('arm', float('-inf')) < 2 and (
            snap.arm.get('owner') or snap.arm.get('enabled') or snap.arm.get('enabling')):
        return '请先停止遥控并释放机械臂控制权'
    return ''


@dataclass(frozen=True)
class Health:
    level: str
    title: str
    detail: str


def health(key, snap, run, started, now, serial_open):
    expected = run is not None and run.selected(key)
    visible = snap.visible(key)
    if snap.error or not snap.ready or now - snap.graph_at > 3:
        return Health('wait', '未知', '监测不可用' if snap.error or snap.ready else '正在发现设备')
    if not expected and not visible:
        return Health('off', '未选择' if run else '未启动', '未发现驱动')
    source = '' if expected else '外部 · '
    if key == 'chassis' and visible:
        return Health('ok' if serial_open and expected else 'wait', source + '驱动在线',
                      '串口已打开，无下位机心跳' if serial_open and expected else '无下位机心跳反馈')
    names = STREAMS[key]
    fresh = {k for k in names if now - snap.received.get(k, float('-inf')) <= 2
             and (not expected or snap.received[k] >= started)}
    if key == 'arm' and 'arm' in fresh:
        arm = snap.arm
        feedback = arm.get('feedback') or {}
        if arm.get('mock'):
            return Health('wait', source + '模拟驱动', '非真实机械臂')
        if (not feedback or feedback.get('connected') is False
                or not 0 <= now - feedback.get('received', float('-inf')) <= 2):
            return Health('bad', source + '无有效反馈', '驱动在线，未确认连接')
        low = [joint for joint, pair in feedback.get('servo_faults', {}).items()
               if pair in ([0, 40], [1, 40])]
        if low:
            return Health('bad', source + '关节欠压', '、'.join(low) +
                          ' 伺服故障 S40；不是电池包电压测量。' +
                          (' 停止请求失败，请检查实机！' if not arm.get('stop_ok', True) else ''))
        if feedback.get('error') or not arm.get('stop_ok', True):
            return Health('bad', source + '控制器异常', f"错误码 {feedback.get('error')} / 检查驱动日志")
        return Health('ok', source + ('已使能' if arm.get('enabled') else '已连接'),
                      '已授予运动许可' if arm.get('allow_motion') else '只读反馈')
    if names and len(fresh) == len(names):
        detail = {'imu': '/imu/data 正在更新', 'camera': '彩色和深度流正常', 'lidar': '点云和 /scan 正常'}
        return Health('ok', source + '数据正常', detail[key])
    if fresh:
        detail = {'cloud': '有点云，等待 /scan', 'scan': '有 /scan，无新点云',
                  'color': '彩色正常，无新深度', 'depth': '深度正常，无新彩色'}
        return Health('warn', source + '部分就绪', detail[next(iter(fresh))])
    seen = [snap.received[k] for k in names if k in snap.received and
            (not expected or snap.received[k] >= started)]
    if seen:
        return Health('bad', source + '数据中断', f'{now - max(seen):.0f} 秒无新数据')
    if expected and now - started > 8:
        return Health('bad', '未就绪', '无有效数据' if visible else '未发现驱动')
    return Health('wait', source + '等待就绪', '等待设备反馈')
