#!/usr/bin/env python3
from __future__ import annotations

import argparse
import math
import re
import subprocess
import sys
from pathlib import Path


_TRANSLATION_RE = re.compile(r'Translation:\s*\[([^\]]+)\]')
_ROTATION_RE = re.compile(r'Rotation:\s*(?:in Quaternion\s*)?\[([^\]]+)\]')
_NUMBER_RE = re.compile(r'[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?')


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description='Record x/y/yaw from tf2_echo(map, base_footprint).',
        allow_abbrev=False,
    )
    parser.add_argument(
        '--source-frame',
        default='map',
        help='Source frame for tf2_echo (default: map)',
    )
    parser.add_argument(
        '--target-frame',
        default='base_footprint',
        help='Target frame for tf2_echo (default: base_footprint)',
    )
    parser.add_argument(
        '--output-file',
        default=None,
        help=(
            'Output file to append to. Default: '
            '<script-dir>/waypoints_record.yaml'
        ),
    )
    return parser


def _quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def _parse_numbers(text: str) -> list[float]:
    return [float(match.group(0)) for match in _NUMBER_RE.finditer(text)]


def _parse_tf2_echo_output(line: str) -> tuple[tuple[float, float, float] | None, tuple[float, float, float, float] | None]:
    translation = None
    rotation = None

    trans_match = _TRANSLATION_RE.search(line)
    if trans_match:
        values = _parse_numbers(trans_match.group(1))
        if len(values) >= 3:
            translation = (values[0], values[1], values[2])

    rot_match = _ROTATION_RE.search(line)
    if rot_match:
        values = _parse_numbers(rot_match.group(1))
        if len(values) >= 4:
            rotation = (values[0], values[1], values[2], values[3])

    return translation, rotation


def _default_output_file() -> Path:
    script_path = Path(__file__).resolve()
    repo_root = None
    for parent in script_path.parents:
        if parent.name == 'install' and parent.parent.exists():
            candidate = parent.parent / 'src' / 'mission' / 'scripts'
            if candidate.exists():
                repo_root = candidate
                break

    if repo_root is None:
        return script_path.with_name('waypoints_record.yaml')

    return repo_root / 'waypoints_record.yaml'


def _next_point_index(path: Path) -> int:
    if not path.exists():
        return 1

    max_index = 0
    for raw_line in path.read_text(encoding='utf-8').splitlines():
        line = raw_line.strip()
        if not line or line.startswith('#'):
            continue
        match = re.match(r'point(\d+)\s*:', line)
        if match:
            max_index = max(max_index, int(match.group(1)))
    return max_index + 1


def _append_waypoint(path: Path, x: float, y: float, yaw: float) -> str:
    path.parent.mkdir(parents=True, exist_ok=True)
    point_name = f'point{_next_point_index(path)}'
    line = f'{point_name}: [{x:.3f}, {y:.3f}, {yaw:.3f}]'

    with path.open('a', encoding='utf-8') as f:
        if path.exists() and path.stat().st_size > 0:
            f.write('\n')
        f.write(line)
        f.write('\n')

    return line


def main(argv: list[str] | None = None) -> int:
    args = _build_parser().parse_args(argv)
    output_file = Path(args.output_file).expanduser() if args.output_file else _default_output_file()

    cmd = [
        'ros2',
        'run',
        'tf2_ros',
        'tf2_echo',
        args.source_frame,
        args.target_frame,
    ]

    try:
        proc = subprocess.Popen(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
        )
    except FileNotFoundError:
        print('Error: ros2 command not found. Please source your ROS 2 environment first.', file=sys.stderr)
        return 1

    translation = None
    rotation = None

    assert proc.stdout is not None
    try:
        for raw_line in proc.stdout:
            line = raw_line.strip()
            if not line:
                continue

            maybe_translation, maybe_rotation = _parse_tf2_echo_output(line)
            if maybe_translation is not None:
                translation = maybe_translation
            if maybe_rotation is not None:
                rotation = maybe_rotation

            if translation is not None and rotation is not None:
                break
    except KeyboardInterrupt:
        proc.terminate()
        proc.wait(timeout=5)
        return 130
    finally:
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=5)

    if translation is None or rotation is None:
        print(
            'Error: failed to parse a valid TF from tf2_echo output.',
            file=sys.stderr,
        )
        return 1

    x, y, _ = translation
    qx, qy, qz, qw = rotation
    yaw = _quat_to_yaw(qx, qy, qz, qw)

    written_line = _append_waypoint(output_file, x, y, yaw)
    print(f'Wrote to {output_file}: {written_line}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
