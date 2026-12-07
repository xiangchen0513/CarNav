"""Display-only state and bounded event history, independent of ROS and Tk."""

from collections import deque
from dataclasses import dataclass
import math
import time


def robot_fresh(status, driver_fresh, now):
    feedback = (status or {}).get('feedback') or {}
    stamp = feedback.get('received')
    return (driver_fresh and feedback.get('connected') is True
            and type(stamp) in (int, float) and math.isfinite(stamp)
            and 0 <= now-stamp <= .5)


def system_cards(status, fresh, owns, now):
    status = status or {}
    feedback = status.get('feedback') or {}
    robot = robot_fresh(status, fresh, now)
    owner = ('本窗口', 'good') if owns else (
        ('其他客户端', 'warn') if status.get('owner') else ('未获取', 'muted'))
    if not fresh:
        owner = ('未知', 'muted')
    motion = ('未使能', 'muted')
    if not fresh or not robot:
        motion = ('未知 / 禁止输入', 'warn')
    elif not status.get('stop_ok', True):
        motion = ('停止失败', 'bad')
    elif status.get('stop_pending'):
        motion = ('等待停止', 'warn')
    elif feedback.get('error'):
        motion = ('故障禁止运动', 'bad')
    elif status.get('enabling'):
        motion = ('正在使能', 'warn')
    elif status.get('enabled'):
        motion = ('允许运动', 'good')
    fault = ('未知', 'muted')
    if robot:
        if feedback.get('error'):
            fault = (f'错误 {feedback["error"]}', 'bad')
        elif feedback.get('warning'):
            fault = (f'警告 {feedback["warning"]}', 'warn')
        elif feedback.get('error') == 0:
            fault = ('无故障', 'good')
    return {
        'driver': ('在线', 'good') if fresh else ('未连接 / 超时', 'bad'),
        'robot': ('已连接', 'good') if robot else (
            ('已断开', 'bad') if fresh and feedback.get('connected') is False else ('反馈未知 / 过期', 'warn')),
        'owner': owner, 'motion': motion, 'fault': fault,
    }


def action_availability(status, fresh, owns, now):
    status = status or {}
    feedback = status.get('feedback') or {}
    idle = not status.get('enabling') and not status.get('stop_pending')
    return dict(
        claim=fresh and not status.get('owner') and idle,
        release=fresh and owns,
        enable=(robot_fresh(status, fresh, now) and owns and idle
                and status.get('allow_motion', False) and not status.get('enabled')
                and not feedback.get('error') and feedback.get('stationary') is True
                and feedback.get('queued') == 0 and feedback.get('state') in (0, 2, 4, 5)),
    )


@dataclass
class Event:
    stamp: str
    level: str
    message: str
    count: int = 1


class EventHistory:
    def __init__(self, capacity=500):
        self.entries = deque(maxlen=capacity)
        self.version = 0

    def add(self, message, level='INFO'):
        message = ' '.join(str(message).split())[:3000]
        if not message:
            return
        stamp = time.strftime('%H:%M:%S')
        if self.entries and (self.entries[-1].level, self.entries[-1].message) == (level, message):
            self.entries[-1].count += 1
            self.entries[-1].stamp = stamp
        else:
            self.entries.append(Event(stamp, level, message))
        self.version += 1

    def clear(self):
        self.entries.clear()
        self.version += 1

    def rows(self, warnings_only=False):
        return [(e.level, f'{e.stamp}  {e.level}  {e.message}' + (f' (重复 {e.count} 次)' if e.count > 1 else ''))
                for e in self.entries if not warnings_only or e.level in ('WARN', 'ERROR')]


def driver_event(status, session):
    feedback = status.get('feedback') or {}
    message = status.get('message', '')
    level = 'INFO'
    if feedback.get('error') or not status.get('stop_ok', True):
        level = 'ERROR'
    elif feedback.get('warning') or any(word in message.lower() for word in ('reject', 'fail', 'timeout', 'stale')):
        level = 'WARN'
    owner = '本窗口' if status.get('owner') == session else '其他客户端' if status.get('owner') else '未获取'
    state = '等待停止' if status.get('stop_pending') else '使能中' if status.get('enabling') else '已使能' if status.get('enabled') else '未使能'
    return (f'驱动：{state}，控制权 {owner}；mode={feedback.get("mode", "?")} '
            f'state={feedback.get("state", "?")} error={feedback.get("error", "?")}；{message}', level)
