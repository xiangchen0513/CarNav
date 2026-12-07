"""Workspace maps are editable operator data, not installed package resources."""
import os
from pathlib import Path
import re
import tempfile

import yaml
from ament_index_python.packages import get_package_prefix


def map_directory():
    if os.environ.get('CARNAV_MAP_DIR'):
        return Path(os.environ['CARNAV_MAP_DIR']).expanduser().resolve()
    for parent in Path(get_package_prefix('robot_ui')).parents:
        if (parent / 'src/map').is_dir():
            return parent / 'src/map'
    raise ValueError('未找到工作区 src/map；请设置 CARNAV_MAP_DIR')


def map_stem(name):
    name = name.strip().removeprefix('map_')
    if not re.fullmatch(r'[\w-]{1,64}', name):
        raise ValueError('地图名称限 1–64 个字母、数字、中文、下划线或短横线')
    return 'map_' + name


def complete_map(path):
    try:
        data = yaml.safe_load(path.read_text(encoding='utf-8'))
        image = path.parent / data['image']
        return all(p.is_file() and p.stat().st_size for p in (image, path.with_suffix('.pbstream')))
    except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError):
        return False


def map_list(root):
    return sorted(p for p in root.glob('map_*.yaml') if complete_map(p))


def stage_map(root, name):
    stem = map_stem(name)
    root.mkdir(parents=True, exist_ok=True)
    if any((root / stem).with_suffix(s).exists() for s in ('.pbstream', '.pgm', '.yaml')):
        raise ValueError('已有同名地图，请更换名称；不会覆盖旧图')
    return Path(tempfile.mkdtemp(prefix='.mapping-', dir=root)) / stem


def commit_map(staged):
    if not complete_map(staged.with_suffix('.yaml')):
        raise ValueError('地图文件不完整，未加入导航列表')
    linked = []
    try:
        for suffix in ('.pbstream', '.pgm', '.yaml'):  # Publish the catalog entry last.
            src = staged.with_suffix(suffix)
            dest = staged.parent.parent / src.name
            os.link(src, dest)  # Atomic no-clobber, including against other consoles.
            linked.append(dest)
    except OSError:
        for dest in linked:
            dest.unlink()
        raise
    for dest in linked:
        (staged.parent / dest.name).unlink()
    staged.parent.rmdir()
