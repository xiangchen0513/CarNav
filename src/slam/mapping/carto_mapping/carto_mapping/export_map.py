from __future__ import annotations

import argparse
import re
import subprocess
import sys
from pathlib import Path


def _normalize_filestem(path: Path) -> Path:
    while path.suffix in {'.pbstream', '.pgm', '.yaml', '.yml'}:
        path = path.with_suffix('')
    return path


def _resolve_output_filestem(args: argparse.Namespace) -> Path:
    if args.map_filestem:
        filestem = Path(args.map_filestem).expanduser()
    else:
        if not args.map_name:
            raise ValueError('map_name is required when map_filestem is not set')
        output_dir = Path(args.output_dir).expanduser()
        filestem = output_dir / f'map_{args.map_name}'

    filestem = _normalize_filestem(filestem)
    filestem.parent.mkdir(parents=True, exist_ok=True)
    return filestem


def _rewrite_yaml_image_path(yaml_file: Path, image_name: str) -> None:
    content = yaml_file.read_text(encoding='utf-8')
    content, count = re.subn(
        r'(?m)^(image:\s*).*$',
        rf'\1{image_name}',
        content,
        count=1,
    )
    if count == 0:
        raise ValueError(f'image key not found in {yaml_file}')
    yaml_file.write_text(content, encoding='utf-8')


def _echo_completed_process(completed: subprocess.CompletedProcess[str]) -> None:
    if completed.stdout:
        sys.stdout.write(completed.stdout)
    if completed.stderr:
        sys.stderr.write(completed.stderr)


def _cleanup_partial_outputs(map_filestem: Path) -> None:
    for suffix in ('.pgm', '.yaml'):
        output = map_filestem.with_suffix(suffix)
        if output.is_file() and output.stat().st_size == 0:
            output.unlink()


def _print_failure_hint(stderr: str) -> None:
    if 'cairo_image_surface_get_format' in stderr or 'image.cc:55' in stderr:
        print(
            'Export failed because Cartographer produced an invalid map surface. '
            'This usually means the pbstream was saved before any complete '
            'submap slices were available.',
            file=sys.stderr,
        )
        print(
            'Try saving again after the map has more finished submaps, or '
            're-save with --include-unfinished-submaps if you are dumping a '
            'live mapping session.',
            file=sys.stderr,
        )


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description='Export a Cartographer pbstream into pgm/yaml map files.',
    )
    parser.add_argument(
        '--pbstream-file',
        required=True,
        help='Input Cartographer .pbstream file',
    )
    parser.add_argument(
        '--map-name',
        help='Map name without the map_ prefix, saved under src/map by default',
    )
    parser.add_argument(
        '--map-filestem',
        help='Explicit output filestem, for example src/map/map_lab612',
    )
    parser.add_argument(
        '--output-dir',
        default='src/map',
        help='Output directory used with --map-name (default: src/map)',
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)

    pbstream_file = Path(args.pbstream_file).expanduser().resolve()
    if not pbstream_file.is_file():
        print(f'pbstream file not found: {pbstream_file}', file=sys.stderr)
        return 1

    try:
        map_filestem = _resolve_output_filestem(args)
    except ValueError as exc:
        print(str(exc), file=sys.stderr)
        return 2

    command = [
        'ros2',
        'run',
        'cartographer_ros',
        'cartographer_pbstream_to_ros_map',
        f'-pbstream_filename={pbstream_file}',
        f'-map_filestem={map_filestem}',
    ]

    try:
        completed = subprocess.run(
            command,
            check=False,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )
    except OSError as exc:
        print(str(exc), file=sys.stderr)
        return 1

    if completed.returncode != 0:
        _echo_completed_process(completed)
        _print_failure_hint(completed.stderr)
        _cleanup_partial_outputs(map_filestem)
        return completed.returncode

    _echo_completed_process(completed)

    yaml_file = map_filestem.with_suffix('.yaml')
    pgm_file = map_filestem.with_suffix('.pgm')
    if all(p.is_file() and p.stat().st_size for p in (yaml_file, pgm_file)):
        try:
            _rewrite_yaml_image_path(yaml_file, pgm_file.name)
        except OSError as exc:
            print(str(exc), file=sys.stderr)
            return 1
        except ValueError as exc:
            print(str(exc), file=sys.stderr)
            return 1

    else:
        print('Export did not produce both non-empty YAML and PGM files.', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
