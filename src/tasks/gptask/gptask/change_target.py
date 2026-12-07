import argparse

from .target_store import ITEM_CLASSES, save_target


def main(argv=None):
    parser = argparse.ArgumentParser(description='Set the item for the next place demo')
    parser.add_argument('item', choices=ITEM_CLASSES)
    parser.add_argument('--target-file', default=None, help='override target YAML path')
    args = parser.parse_args(argv)
    try:
        path = save_target(args.item, 'manual', args.target_file)
    except (OSError, ValueError) as exc:
        print(f'Failed to set target: {exc}')
        return 1
    print(f'Target set to {args.item}: {path}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
