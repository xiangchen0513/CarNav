"""One-shot, read-only xArm6 diagnostic. Never changes state or clears faults."""
import argparse
import sys
import time

from .configuration import load_config
from .sdk_backend import SDKBackend


def diagnose(backend):
    code, errors = backend.arm.get_err_warn_code()
    print(f'控制器错误 / 警告：{errors if code == 0 else "读取失败"} (SDK rc={code})')
    # This API returns the raw transport status even when its decoded data is
    # valid in the controller's error state. Empty/incomplete data is unknown.
    rc, rows = backend.arm.get_servo_debug_msg(show=False, lang='cn')
    joints = {r['servo_id']: r for r in rows if 1 <= r['servo_id'] <= 6}
    detected, complete = [], True
    print(f'伺服诊断 SDK rc={rc}（与伺服子码不同）')
    for i in range(1, 7):
        r = joints.get(i)
        if not r or r['status'] not in (0, 1):
            complete = False
            print(f'J{i}：诊断不可用，原始值={r}')
            continue
        print(f'J{i}：status={r["status"]}, code={r["code"]}, {r["title"]}')
        if r['code'] == 40:
            detected.append(f'J{i}')
    print('当前检测到关节欠压 S40：' + ', '.join(detected) if detected else
          '当前未读到 S40；不能排除故障瞬间欠压。')
    deadline = time.monotonic() + 1
    while True:
        try:
            state = backend.snapshot()
            if state['connected'] and 0 <= time.monotonic() - state['received'] <= .5:
                print(f'关节电压 J1..J6 (V)：{state["joint_volts"]}，不是电池包电压；None 表示不可用。')
                break
        except RuntimeError:
            pass
        if time.monotonic() >= deadline:
            print('无新鲜反馈，关节电压未知。')
            break
        time.sleep(.05)
    return 0 if complete and code == 0 else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', help='arm_control 配置文件，默认使用驱动的配置')
    args = parser.parse_args()
    try:
        backend = SDKBackend(load_config(args.config))
        try:
            return diagnose(backend)
        finally:
            backend.close()
    except Exception as exc:
        print(f'未完成只读诊断：{exc}', file=sys.stderr)
        return 1
