import argparse

import rclpy

from .g_p_task import _arm_client


def _main(action, argv=None):
    parser = argparse.ArgumentParser(description=f'{action.capitalize()} the xArm gripper')
    parser.add_argument('--timeout-sec', type=float, default=8.0,
                        help='maximum seconds to wait for the gripper action')
    parser.add_argument('--arm-pose-file', default=None, help='optional arm_pose.yaml path')
    args = parser.parse_args(argv)
    if args.timeout_sec <= 0:
        parser.error('--timeout-sec must be positive')

    rclpy.init(args=[])
    try:
        with _arm_client(args.arm_pose_file) as arm:
            if action == 'open':
                success = arm.open_gripper(timeout_sec=args.timeout_sec)
            else:
                success = arm.close_gripper(timeout_sec=args.timeout_sec)
            print(f'Gripper {action} {"completed" if success else "failed"}.')
            return 0 if success else 1
    except KeyboardInterrupt:
        print('Interrupted; the gripper command may still be executing.')
        return 130
    except Exception as exc:  # noqa: BLE001
        print(f'Gripper {action} failed: {exc}')
        return 1
    finally:
        if rclpy.ok():
            rclpy.shutdown()


def open_main():
    return _main('open')


def close_main():
    return _main('close')
