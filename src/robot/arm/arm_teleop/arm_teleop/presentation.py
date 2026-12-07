"""Display-only descriptions; never converts a UI interaction into motion."""

from math import degrees

from .arm_input import ARM_KEYS
from .base_input import BINDINGS, SPEED_KEYS


ACTIONS = {
    'claim': '获取控制权', 'enable': '使能运动', 'stop': '停止',
    'release': '释放控制权', 'clear_error': '清除错误',
    'open': '打开夹爪', 'close': '关闭夹爪', 'quit': '退出',
}


def key_function(key, mode, mobile=False):
    directions = (dict(n8='+X', n2='-X', n4='+Y', n6='-Y', n9='+Z', n3='-Z')
                  if mode == 'XYZ' else
                  dict(n8='+Pitch 俯仰', n2='-Pitch 俯仰', n4='+Yaw 偏航',
                       n6='-Yaw 偏航', n9='+Roll 滚转', n3='-Roll 滚转'))
    if key in directions:
        return directions[key]
    fixed = dict(n5='清除错误', n0='夹爪关闭', ndot='夹爪打开',
                 s='切换平移 / 旋转', space='软件停止', Escape='退出并释放')
    if key in fixed:
        return fixed[key]
    if mobile and key in BINDINGS:
        return '底盘运动'
    if mobile and key in SPEED_KEYS:
        return '调整底盘速度比例'
    if mobile and key in ('k', 'K'):
        return '清除底盘运动输入'
    return '未绑定'


def input_gate(status, fresh, owns):
    if not fresh:
        return '驱动未连接或反馈超时：禁止输入，请检查驱动和 SSH。'
    if not status.get('stop_ok', True):
        return '停止请求失败！请使用物理急停，并检查驱动详情。'
    if status.get('stop_pending'):
        return '使能已取消，等待在途 SDK 调用返回后停止；禁止运动，如有异常请用物理急停。'
    if not owns:
        if status.get('owner'):
            return '其他窗口持有控制权，请先在那个窗口释放。'
        if (status.get('feedback') or {}).get('state') == 5:
            return '控制权未获取且 state=5：先获取控制权；确认安全后点使能，驱动先停止并确认 state=4，再使能。'
        return '请先点击【获取控制权】，再使能运动。'
    feedback = status.get('feedback') or {}
    if feedback.get('error'):
        return '控制器有故障：排除原因并停止后，可用小键盘 5 请求清错。'
    if not status.get('allow_motion'):
        return '驱动处于只读模式：arm_allow_motion=false，不允许运动。'
    if status.get('enabling'):
        return '正在使能，暂不接受运动输入；空格可取消。完成后松开方向键再重新按下。'
    if not status.get('enabled'):
        if feedback.get('state') == 5:
            return '控制器 state=5（不是错误码）：静止后点击【使能运动】，驱动先停止并确认 state=4；失败则不使能。'
        if feedback.get('queued'):
            return f'控制器仍有排队指令（queue={feedback["queued"]}），禁止使能；请检查并停止原任务。'
        if feedback.get('state') not in (None, 0, 2, 4):
            return f'控制器 state={feedback["state"]} 不满足使能条件，请检查驱动详情，不要反复清错。'
        if feedback.get('stationary') is False:
            return '反馈尚未稳定静止，禁止使能；请等待停止并检查实际机械臂。'
        return '尚未使能：确认安全后点击【使能运动】，松开方向键再重新按下。'
    return '已使能：按住方向键运动，松开停止。按键亮起不等于动作完成。'


def pose_text(feedback, mock):
    pose = feedback.get('pose_mm_rad')
    prefix = '模拟位姿（不代表实物运动）' if mock else '控制器反馈的 TCP 位姿'
    if not pose or len(pose) != 6:
        return prefix + '\n暂无位姿反馈'
    return (f'{prefix}\n'
            f'X {pose[0]:8.1f}    Y {pose[1]:8.1f}    Z {pose[2]:8.1f}  mm\n'
            f'Rx {degrees(pose[3]):7.1f}    Ry {degrees(pose[4]):7.1f}    '
            f'Rz {degrees(pose[5]):7.1f}  °')


def movement_keys(active):
    return active & (ARM_KEYS | set(BINDINGS))
