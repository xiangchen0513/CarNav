import argparse
import os
import sys

import cv2
import numpy as np

from camera_sdk.realsense import SDKCamera


def main(args=None):
    parser = argparse.ArgumentParser(description='Direct SDK RGB-D preview (q/ESC to exit)')
    parser.add_argument('--config', help='Shared camera YAML; defaults to camera_config/config/d435.yaml')
    options = parser.parse_args(args)
    if not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        print('No graphical display. Run preview in a desktop session.', file=sys.stderr)
        return 1
    camera = None
    window = 'Camera SDK: BGR | depth (q to exit)'
    try:
        camera = SDKCamera(options.config)
        cv2.namedWindow(window, cv2.WINDOW_NORMAL)
        sequence = -1
        while True:
            frame = camera.read()
            if frame.sequence != sequence:
                depth = cv2.applyColorMap(
                    cv2.convertScaleAbs(frame.depth_mm, alpha=0.1), cv2.COLORMAP_JET)
                cv2.imshow(window, np.hstack((frame.color, depth)))
                sequence = frame.sequence
            key = cv2.waitKey(10) & 0xff
            if key in (ord('q'), ord('Q'), 27):
                break
            if cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                break
        return 0
    except KeyboardInterrupt:
        return 130
    except Exception as exc:
        print(f'Camera preview failed: {exc}', file=sys.stderr)
        return 1
    finally:
        try:
            if camera is not None:
                camera.close()
        finally:
            cv2.destroyAllWindows()


if __name__ == '__main__':
    sys.exit(main())
