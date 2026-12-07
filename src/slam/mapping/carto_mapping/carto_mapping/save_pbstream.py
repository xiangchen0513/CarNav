from __future__ import annotations

import argparse
import sys
from pathlib import Path

import rclpy
from cartographer_ros_msgs.srv import WriteState
from rclpy.node import Node


class SavePbstreamClient(Node):
    def __init__(self) -> None:
        super().__init__('cartographer_save_pbstream')


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description='Save Cartographer state to a pbstream file.',
    )
    parser.add_argument(
        '--filename',
        required=True,
        help='Output .pbstream file, for example src/map/map_lab612.pbstream',
    )
    parser.add_argument(
        '--include-unfinished-submaps',
        action='store_true',
        help='Include unfinished submaps in the saved state',
    )
    parser.add_argument(
        '--timeout-sec',
        type=float,
        default=10.0,
        help='Seconds to wait for the /write_state service',
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    filename = Path(args.filename).expanduser().resolve()
    if filename.suffix != '.pbstream':
        filename = filename.with_suffix('.pbstream')
    filename.parent.mkdir(parents=True, exist_ok=True)

    rclpy.init(args=[])
    node = SavePbstreamClient()
    client = node.create_client(WriteState, '/write_state')

    try:
        if not client.wait_for_service(timeout_sec=args.timeout_sec):
            print(
                '/write_state service is not available. '
                'Start cartographer_node first.',
                file=sys.stderr,
            )
            return 1

        request = WriteState.Request()
        request.filename = str(filename)
        request.include_unfinished_submaps = args.include_unfinished_submaps

        future = client.call_async(request)
        rclpy.spin_until_future_complete(
            node,
            future,
            timeout_sec=args.timeout_sec,
        )

        if not future.done():
            print('Timed out waiting for /write_state response.', file=sys.stderr)
            return 1

        if future.exception() is not None:
            print(str(future.exception()), file=sys.stderr)
            return 1

        status = future.result().status
        if status.code != 0 or not filename.is_file() or not filename.stat().st_size:
            print(f'WriteState failed or empty output: {status.code} {status.message}', file=sys.stderr)
            return 1
        print(f'Saved pbstream to {filename}')
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
