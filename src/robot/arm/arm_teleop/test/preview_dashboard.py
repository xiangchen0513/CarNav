"""Standalone visual preview with a fake client; never initializes ROS or SDK."""

import argparse
import os
import time
import tkinter as tk
from types import SimpleNamespace
from unittest.mock import MagicMock

from arm_teleop.arm_window import ArmWindow
from arm_teleop.mobile_arm_window import MobileArmWindow


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mobile', action='store_true')
    parser.add_argument('--screenshot')
    parser.add_argument('--camera-demo', action='store_true', help='Synthetic RGB/depth, no camera connection')
    args = parser.parse_args()
    client = MagicMock()
    client.session = 'preview'
    client.fresh.return_value = client.owns.return_value = True
    client.status = dict(
        owner='preview', enabled=True, mock=True, allow_motion=True, stop_ok=True,
        workspace_guard=False, message='ENABLED',
        feedback=dict(connected=True, received=time.monotonic(), pose_mm_rad=[245.6, 12.3, 421.1, 3.14, -.4, .02],
                      joints=[.1, -1.2, -.8, .1, 1.5, .1], error=0, warning=0,
                      stationary=True, state=1, mode=5, queued=0,
                      tcp_offset_mm_rad=[0]*6, tcp_load=[.82, [0]*3]),
        limits=dict(linear_speed_m_s=.02, angular_speed_rad_s=.087266,
                    base_linear_speed_m_s=.2, base_angular_speed_rad_s=.3, gripper_speed=1500))

    def refresh():
        client.status['feedback']['received'] = time.monotonic()
        return [], 0

    client.refresh.side_effect = refresh
    camera = None
    if args.camera_demo:
        import numpy as np
        from camera_config.loader import load_config
        camera = MagicMock()
        camera.settings = load_config()['preview']
        y, x = np.indices((180, 240))
        rgb = np.stack((x % 256, y % 256, np.full_like(x, 80)), axis=2).astype(np.uint8)
        depth = np.stack((np.full_like(x, 50), x % 256, 255-y), axis=2).astype(np.uint8)
        camera.snapshot.return_value = {
            'color': (SimpleNamespace(rgb=rgb, revision=1), ''),
            'depth': (SimpleNamespace(rgb=depth, revision=1), ''),
        }
    root = tk.Tk()
    window = (MobileArmWindow if args.mobile else ArmWindow)(root, client, camera=camera)
    root.geometry('1280x720' if args.mobile else '1000x720')
    window.event_log.add('已获取控制权')
    window.event_log.add('使能完成；等待新的方向输入')
    window.event_log.add('演示数据，不代表实际机械臂状态', 'WARN')

    def capture():
        from PIL import ImageGrab
        root.update_idletasks()
        x, y = root.winfo_rootx(), root.winfo_rooty()
        ImageGrab.grab(bbox=(x, y, x+root.winfo_width(), y+root.winfo_height()),
                       xdisplay=os.environ['DISPLAY']).save(args.screenshot)
        window.close()

    if args.screenshot:
        root.after(1200, capture)
    root.mainloop()


if __name__ == '__main__':
    main()
