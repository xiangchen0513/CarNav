import argparse

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger


def main(argv=None):
    parser = argparse.ArgumentParser(description='Clear xArm errors and restore motion readiness')
    parser.add_argument('--timeout-sec', type=float, default=15.0,
                        help='maximum seconds to wait for the service response')
    args = parser.parse_args(argv)
    if args.timeout_sec <= 0:
        parser.error('--timeout-sec must be positive')

    rclpy.init(args=[])
    node = Node('gptask_clearerror')
    try:
        client = node.create_client(Trigger, '/arm_clear_error')
        if not client.wait_for_service(timeout_sec=args.timeout_sec):
            print('Service /arm_clear_error unavailable; start or restart the updated arm driver.')
            return 1
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=args.timeout_sec)
        if not future.done():
            print('Clear-error service timed out; check the arm driver log.')
            return 1
        response = future.result()
        if response is None:
            raise RuntimeError('clear-error service returned no response')
        print(f'{"SUCCESS" if response.success else "FAILED"}: {response.message}')
        return 0 if response.success else 1
    except Exception as exc:  # noqa: BLE001
        print(f'Clear-error request failed: {exc}')
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
