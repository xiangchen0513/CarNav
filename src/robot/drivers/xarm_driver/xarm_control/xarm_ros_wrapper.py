import sys
import os
import time
from .robot_sdk.xArm.xarm.wrapper import XArmAPI
import random
import numpy as np
from arm_sdk.connection_lock import ControllerLock


def print_and_write(file_handle, text, c=37 , f=0, e='\n'):
    print_f(text, c, f, e)
    if file_handle is not None:
        file_handle.write(text + "\n")
    return text

def print_f(info, color=31, format=0, enter='\n'):
    # 格式：
    # 　　设置颜色开始 ：\033[显示方式;前景色;背景色m
    # 说明：
    # 前景色            背景色           颜色
    # ---------------------------------------
    # 30                40              黑色
    # 31                41              红色             重要警告
    # 32                42              绿色             路径
    # 33                43              黃色             配置信息
    # 34                44              蓝色             保存
    # 35                45              紫红色            读取
    # 36                46              青蓝色           输出信息
    # 37                47              白色
    # 显示方式           意义
    # -------------------------
    # 0                终端默认设置
    # 1                高亮显示
    # 4                使用下划线
    # 5                闪烁
    # 7                反白显示
    # 8                不可见
    print(f'\033[{format};{color}m{info}\033[0m', end=enter) if color or format else print(f'{info}', end=enter)

def random_color(id):
    h_plane = (((id << 2) ^ 0x937151) % 100) / 100.0
    s_plane = (((id << 3) ^ 0x315793) % 100) / 100.0
    return hsv2bgr(h_plane, s_plane, 1)

def hsv2bgr(h, s, v):
    h_i = int(h * 6)
    f = h * 6 - h_i
    p = v * (1 - s)
    q = v * (1 - f * s)
    t = v * (1 - (1 - f) * s)

    r, g, b = 0, 0, 0

    if h_i == 0:
        r, g, b = v, t, p
    elif h_i == 1:
        r, g, b = q, v, p
    elif h_i == 2:
        r, g, b = p, v, t
    elif h_i == 3:
        r, g, b = p, q, v
    elif h_i == 4:
        r, g, b = t, p, v
    elif h_i == 5:
        r, g, b = v, p, q

    return int(b * 255), int(g * 255), int(r * 255)


class Xarm6(object):
    def __init__(self, ip='192.168.31.100', auto_home=True):
        ip = os.environ.get('XARM_IP', ip)
        self.auto_home = bool(auto_home)
        self._controller_lock = ControllerLock(ip)
        try:
            self.arm = XArmAPI(ip)
        except Exception as e:
            self._controller_lock.close()
            raise RuntimeError('Xarm6 connection failed') from e
        try:
            self.init_robot()
        except BaseException:
            self.close()
            raise

    def __call__(self, action):
        """Calls the move(action) method with given arguments to perform grasp."""
        return self.move(action)

    def init_robot(self):
        self.arm.motion_enable(enable=True)            # enable motion
        self.arm.set_mode(0)                           # set mode: position control mode
        self.arm.set_state(state=0)                    # set state: sport state
        self.arm.set_pause_time(1)                     # wait 1 s
        self.arm.set_gripper_mode(0)
        self.arm.set_gripper_enable(True)
        self.arm.set_gripper_speed(8000)
        if self.auto_home:
            self.move_init_pose()                      # move to init pose only when enabled

        # rand sample xyz pose
        self.rand_pos = [[350, 0, 195, 180, 0, 0], [355, -60, 202, -170, 0, 0], [355, 70, 205, 170, 0, 0],
                         [345, 55, 200, 168, 0, 10], [350, 85, 199, 168, 0, -15], [345, 55, 188, 172, 0, 0],
                         [335, 5, 230, -178, 0, -15], [330, -55, 190, -165, 2, -16], [390, -65, 187, -167, 5, 10],
                         [420, -65, 200, -166, 6, 25], [320, 135, 225, 162, -12, -22], [423, -25, 227, -178, 10, 24],
                         [403, 30, 209, 176, 14, -24], [463, 0, 225, -175, 16, 30], [480, -18, 219, -171, 22, 20],
                         [387, -40, 212, -171, 11, -5], [310, -60, 202, -171, -10, -5], [356, -68, 198, -166, 3, -5],
                         [400, 20, 187, 175, 13, 5], [438, 0, 189, -178, 20, -3]]
        self.limit_xyz = [[220, 580], [-300, 300], [-70, 450]]

    def move_init_pose(self):
        self.arm.set_position(350, 0, 350, 180, 0, 0, speed=120, mvacc=500, wait=True)

    def rand_action(self):
        sample_index = random.randint(0, len(self.rand_pos) - 1)
        sample_pos = self.rand_pos[sample_index]
        self.rand_pos.pop(sample_index)
        rand_noise = [random.randint(-20, 20), random.randint(-15, 15), random.randint(-20, 15),
                      random.randint(-4, 4), random.randint(-4, 4), random.randint(-4, 4)]
        action = np.array(sample_pos) + np.array(rand_noise)
        self.arm.set_position(*action, speed=50, mvacc=500, wait=True)
        self.arm.set_pause_time(1)  # wait 1 s

    def _move_boundary(self, action):
        """
        Limiting the range of motion.
        """
        new_action = []
        action = action if isinstance(action, list) else action.tolist()
        assert len(action) == 3, 'action dimension error'
        for l, a in zip(self.limit_xyz, action):
            new_action.append(max(l[0], min(l[1], a)))
        return new_action

    def get_diagnostics(self):
        diagnostics = {
            'state': None,
            'mode': getattr(self.arm, 'mode', None),
            'error_code': getattr(self.arm, 'error_code', None),
            'warn_code': getattr(self.arm, 'warn_code', None),
            'connected': getattr(self.arm, 'connected', None),
        }
        try:
            state_ret = self.arm.get_state()
            diagnostics['state_ret'] = state_ret[0] if isinstance(state_ret, tuple) else None
            diagnostics['state'] = state_ret[1] if isinstance(state_ret, tuple) and len(state_ret) > 1 else state_ret
        except Exception as exc:
            diagnostics['state_exception'] = str(exc)

        try:
            err_ret = self.arm.get_err_warn_code()
            diagnostics['err_warn_ret'] = err_ret[0] if isinstance(err_ret, tuple) else None
            if isinstance(err_ret, tuple) and len(err_ret) > 1 and len(err_ret[1]) >= 2:
                diagnostics['error_code'] = err_ret[1][0]
                diagnostics['warn_code'] = err_ret[1][1]
        except Exception as exc:
            diagnostics['err_warn_exception'] = str(exc)
        return diagnostics

    def clear_error(self):
        """Clear controller errors and re-enable motion without issuing a move."""
        def read_status():
            state_code, state = self.arm.get_state()
            error_code, errors = self.arm.get_err_warn_code()
            queue_code, queued = self.arm.get_cmdnum()
            if state_code != 0 or error_code != 0 or queue_code != 0:
                raise RuntimeError(
                    f'failed to read controller status: state_ret={state_code}, '
                    f'error_ret={error_code}, queue_ret={queue_code}'
                )
            return {'state': state, 'error': errors[0], 'warning': errors[1],
                    'queued_commands': queued}

        before = read_status()
        if before['state'] not in (0, 2, 4) or before['queued_commands'] != 0:
            return False, f'refusing recovery: controller not stopped or queue not empty; before={before}'

        for name, action in (
            ('clean_error', self.arm.clean_error),
            ('clean_warn', self.arm.clean_warn),
            ('motion_enable', lambda: self.arm.motion_enable(enable=True)),
            ('set_mode', lambda: self.arm.set_mode(0)),
            ('set_state', lambda: self.arm.set_state(0)),
        ):
            code = action()
            if code != 0:
                return False, f'{name} failed: SDK code={code}; before={before}; after={read_status()}'

        after = read_status()
        success = after['error'] == 0 and after['state'] in (0, 2)
        return success, f'before={before}; after={after}'

    def move(self, action):
        # self.arm.set_position(*self._move_boundary(action), speed=50, mvacc=500, wait=True)
        ret = self.arm.set_position(*action, speed=100, mvacc=500, wait=True)
        if ret != 0:
            diagnostics = self.get_diagnostics()
            print_and_write(
                None,
                f"Robot move command failed, sdk ret={ret}, action={action}, diagnostics={diagnostics}",
                31,
            )
            return False, float('inf'), diagnostics
        self.arm.set_pause_time(1)  # wait 1 s
        pos = self.get_current_pose()
        # 计算与action的方差
        # 将 pos 和 action 转换为 NumPy 数组
        pos_array = np.array(pos)[:3]
        action_array = np.array(action)[:3]
        print("pos",pos_array)
        print("act", action_array)
        # 计算差值
        diff = pos_array - action_array
        
        # 计算方差
        variance = np.var(diff)
        # while variance >= 2:
        #     ...
        return True, variance, None

    def get_current_pose(self):
        pose_info = self.arm.get_position()
        if pose_info[0] == 0:
            return pose_info[1]
        else:
            raise RuntimeError(f'Robot pose acquisition failed: SDK code={pose_info[0]}')

    def close(self):
        try:
            self.arm.disconnect()
        finally:
            self._controller_lock.close()

    def set_current_pos_orn(self, pos, orn):
        self.arm.set_position(pos[0], pos[1], pos[2], orn[0], orn[1], orn[2], speed=10, mvacc=500, wait=True)

    def set_gripper_open_distance(self, distance):
        distance = float(distance)
        is_grasp_close = distance <= 30.0
        initial_distance = None
        status, current_distance = self.arm.get_gripper_position()
        if status == 0:
            initial_distance = float(current_distance)

        ret = self.arm.set_gripper_position(distance, wait=True, auto_enable=True)
        if ret != 0 and not (is_grasp_close and ret == 100):
            print_and_write(None, f"Gripper command failed, sdk ret={ret}, distance={distance}", 31)
            return False
        if ret == 100 and is_grasp_close:
            print_and_write(
                None,
                f"Gripper close timed out before reaching target, will verify by actual opening: target={distance}",
                33,
            )

        tolerance = 50.0
        true_distance = None
        for _ in range(8):
            status, current_distance = self.arm.get_gripper_position()
            if status == 0:
                true_distance = float(current_distance)
                if abs(true_distance - distance) < tolerance:
                    break
            time.sleep(0.05)

        if true_distance is None:
            return False

        if is_grasp_close:
            if abs(true_distance - distance) < tolerance:
                return True
            if initial_distance is not None and true_distance < initial_distance - 80.0:
                print_and_write(
                    None,
                    f"Gripper likely holding object, initial={initial_distance:.1f}, actual={true_distance:.1f}, target={distance:.1f}",
                    33,
                )
                return True
            return False

        return abs(true_distance - distance) < tolerance
