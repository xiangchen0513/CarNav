from __future__ import annotations

import os
import tempfile
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory


ITEM_CLASSES = ('meat', 'vegetable', 'fruit', 'drink')


def target_path(path: str | None = None) -> Path:
    return Path(path or os.environ.get('GPTASK_TARGET_FILE')
                or '~/.ros/gptask/target.yaml').expanduser().absolute()


def save_target(item: str | None, source: str, path: str | None = None) -> Path:
    if item is not None and item not in ITEM_CLASSES:
        raise ValueError(f'unknown item {item!r}; choose from: {", ".join(ITEM_CLASSES)}')
    output = target_path(path)
    output.parent.mkdir(parents=True, exist_ok=True)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=output.parent,
                                         prefix='.target-', suffix='.yaml',
                                         delete=False) as stream:
            temporary = Path(stream.name)
            yaml.safe_dump({'item': item, 'source': source}, stream, sort_keys=False)
        os.replace(temporary, output)
    finally:
        if temporary is not None and temporary.exists():
            temporary.unlink()
    return output


def load_target(path: str | None = None) -> str:
    file = target_path(path)
    if not file.is_file():
        raise ValueError(f'no target recorded at {file}; grasp an item or run '
                         'ros2 run gptask changetarget <item>')
    try:
        with file.open('r', encoding='utf-8') as stream:
            data = yaml.safe_load(stream)
    except yaml.YAMLError as exc:
        raise ValueError(f'invalid target YAML in {file}: {exc}') from exc
    item = data.get('item') if isinstance(data, dict) else None
    if item not in ITEM_CLASSES:
        raise ValueError(f'no valid target in {file}; grasp an item or run '
                         'ros2 run gptask changetarget <item>')
    return item


def load_marker_classes() -> dict[int, str]:
    config = Path(get_package_share_directory('gptask')) / 'config' / 'aruco_item_map.yaml'
    with config.open('r', encoding='utf-8') as stream:
        data = yaml.safe_load(stream) or {}
    mapping = data.get('marker_to_class')
    if not isinstance(mapping, dict) or not mapping:
        raise ValueError(f'no marker_to_class mapping in {config}')
    return {int(marker_id): str(item) for marker_id, item in mapping.items()}
