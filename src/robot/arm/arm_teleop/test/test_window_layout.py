"""Opt-in X11 smoke test with a fake client: no ROS node or SDK connection."""

import os
import tkinter as tk
import time
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from arm_teleop import keyboard_window
from arm_teleop.arm_window import ArmWindow
from arm_teleop.mobile_arm_window import MobileArmWindow


@pytest.mark.skipif(os.environ.get('ARM_TEST_GUI') != '1', reason='requires an X11 display')
@pytest.mark.parametrize('mobile', [False, True])
def test_action_buttons_receive_mouse_clicks_and_respect_status(mobile):
    client = MagicMock()
    client.fresh.return_value = client.owns.return_value = False
    client.status = None
    client.refresh.return_value = ([], 0)
    root = tk.Tk()
    window = None
    try:
        window = (MobileArmWindow if mobile else ArmWindow)(root, client, show_camera=False)
        root.update_idletasks()
        status = dict(owner=None, enabled=False, allow_motion=True, stop_ok=True,
                      feedback=dict(connected=True, received=time.monotonic(), error=0,
                                    stationary=True, queued=0, state=4))

        def click(action):
            widget = window.header.buttons[action]
            x, y = widget.winfo_width() // 2, widget.winfo_height() // 2
            assert root.winfo_containing(widget.winfo_rootx()+x, widget.winfo_rooty()+y) == widget
            widget.event_generate('<Enter>', x=x, y=y)
            widget.event_generate('<ButtonPress-1>', x=x, y=y)
            widget.event_generate('<ButtonRelease-1>', x=x, y=y)
            widget.event_generate('<Leave>', x=x, y=y)

        window.header.update({}, False, False, time.monotonic())
        for action in ('claim', 'enable', 'release'):
            assert window.header.buttons[action].cget('state') == 'disabled'
            click(action)
            assert window.pending is None

        for action, owned in (('claim', False), ('enable', True), ('release', True)):
            status['owner'] = 'test-session' if owned else None
            status['feedback']['received'] = time.monotonic()
            window.header.update(status, True, owned, time.monotonic())
            assert window.header.buttons[action].cget('state') == 'normal'
            click(action)
            assert window.pending == action
            window.pending = None
        client.send.assert_not_called()
    finally:
        if window is not None:
            window.close()
        else:
            root.destroy()


@pytest.mark.skipif(os.environ.get('ARM_TEST_GUI') != '1', reason='requires an X11 display')
@pytest.mark.parametrize('mobile', [False, True])
def test_real_tk_layout_and_keycaps(monkeypatch, mobile):
    monkeypatch.setattr(keyboard_window.rclpy, 'spin_once', lambda *a, **kw: None)
    client = MagicMock()
    client.fresh.return_value = False
    client.owns.return_value = False
    client.status = None
    client.refresh.return_value = ([], 0)
    root = tk.Tk()
    # This is a layout test with synthetic key events, independent of the user's
    # window-manager focus. Focus-loss stopping is covered by event unit tests.
    monkeypatch.setattr(root, 'focus_displayof', lambda: root)
    window = None
    try:
        window = (MobileArmWindow if mobile else ArmWindow)(root, client, show_camera=False)
        root.geometry('1280x720' if mobile else '1000x720')
        root.update()
        assert len(window.keycaps) == (29 if mobile else 14)
        assert window.input.mobile == mobile
        if mobile:
            assert window.base_panel.winfo_rootx() < window.arm_panel.winfo_rootx()
            assert window.arm_panel.winfo_rootx() < window.feedback_panel.winfo_rootx()
            window.press(SimpleNamespace(keycode=44, keysym='J', state=2))
            assert window.keycaps['j'][0].cget('relief') == 'sunken'
            assert '向左横移' in window.keycaps['j'][0].cget('text')
        else:
            assert 'j' not in window.keycaps
        assert all(isinstance(cap, tk.Label) for cap, _ in window.keycaps.values())
        for code, keysym, name in ((79, 'KP_7', 'n7'), (87, 'KP_1', 'n1')):
            cap = window.keycaps[name][0]
            assert cap.cget('bg') == '#1c2b33'
            window.press(SimpleNamespace(keycode=code, keysym=keysym, state=0))
            assert cap.cget('relief') == 'flat'
            assert cap.cget('fg') == '#60747e'
            assert name not in window.input.active
        window.press(SimpleNamespace(keycode=80, keysym='KP_8', state=0))
        root.update_idletasks()
        assert window.keycaps['n8'][0].cget('relief') == 'sunken'
        assert window.keycaps['n8'][0].cget('bg') == '#c29241'
        client.send.assert_not_called()
        client.fresh.return_value = client.owns.return_value = True
        client.status = {
            'mock': True, 'enabled': True, 'allow_motion': True,
            'stop_ok': True, 'workspace_guard': False,
            'message': 'ENABLED: arm-base XYZ/RPY jog, physical ESTOP required',
            'feedback': {'pose_mm_rad': [200, 0, 300, 3.14, 0, 0],
                         'connected': True, 'received': time.monotonic(), 'joints': [0]*6,
                         'error': 0, 'tcp_load': [0.82, [0, 0, 0]],
                         'tcp_offset_mm_rad': [0, 0, 0, 0, 0, 0]},
            'limits': {'linear_speed_m_s': .02, 'angular_speed_rad_s': .08,
                       'base_linear_speed_m_s': .2, 'base_angular_speed_rad_s': .3, 'gripper_speed': 1500},
        }
        window.was_enabled = True
        window.tick()
        root.update_idletasks()

        def check_bounds(widget):
            for child in widget.winfo_children():
                if not child.winfo_ismapped():
                    continue
                assert child.winfo_rooty() + child.winfo_height() <= widget.winfo_rooty() + widget.winfo_height()
                assert child.winfo_rootx() + child.winfo_width() <= widget.winfo_rootx() + widget.winfo_width()
                check_bounds(child)

        check_bounds(root)
        escape = window.keycaps['Escape'][0]
        stop = window.header.stop
        assert abs(window.header.stop_diameter - escape.winfo_width()*1.2) <= 1
        assert stop.winfo_rooty() > escape.winfo_rooty() + escape.winfo_height()
        assert abs(stop.winfo_rootx() + stop.winfo_width() - escape.winfo_rootx() - escape.winfo_width()) <= 1
        assert window.header.buttons['claim'].winfo_rooty() == window.feedback_panel.winfo_rooty()
        assert window.log_panel.winfo_rooty() < stop.winfo_rooty()
        assert set(window.speed_sliders) == {'arm', 'gripper'}
        window.speed_sliders['arm'].set(50)
        window.speed_sliders['gripper'].set(20)
        root.update_idletasks()
        assert window.input.arm_scale == .5 and window.gripper_target_speed() == 300
        assert '10.0 mm/s' in window.arm_speed_text.get()
        assert '300' in window.gripper_speed_text.get()
        check_bounds(root)
        client.status.update(enabled=False, enabling=True)
        window.tick()
        root.update_idletasks()
        assert '正在使能' in window.status.get()
        check_bounds(root)
        client.status.update(enabling=False, stop_pending=True)
        window.tick()
        root.update_idletasks()
        assert '等待停止' in window.status.get()
        check_bounds(root)
        client.status.update(stop_pending=False, message=(
            'Rejected: Arm must be stationary with an empty command queue: '
            'stationary=True, mode=0, state=5, queued=0; unsupported controller state; '
            'request STOP and wait for fresh state=4'))
        client.status['feedback'].update(state=5, mode=0, stationary=True, queued=0)
        window.tick()
        root.update_idletasks()
        assert '确认 state=4' in window.guidance.get()
        check_bounds(root)
        client.owns.return_value = False
        client.status['owner'] = None
        window.focused = False
        window.pending = None
        window.focus_changed()
        window.tick()
        root.update_idletasks()
        assert '已切回' in window.action_note.get()
        assert 'state=4' in window.guidance.get()
        check_bounds(root)
        client.owns.return_value = True
        client.status.update(enabled=True, message='ENABLED')
        client.status['feedback'].update(state=1, mode=5)
        window.was_enabled = True
        window.pause_unfocused_input()
        window.tick()
        root.update_idletasks()
        assert '保持使能' in window.guidance.get()
        client.send.assert_called_with('jog', arm=[0]*6, base=[0]*3)
        check_bounds(root)
        window.focus_changed()
        root.update_idletasks()
        assert '已切回' in window.action_note.get()
        check_bounds(root)
        # Status badges and details must not remain green/live just because the
        # driver continues publishing a cached hardware report.
        client.status['feedback'].update(received=0, connected=True)
        window.tick()
        root.update_idletasks()
        assert '过期' in window.header.cards['robot'].cget('text')
        assert '--' in window.details.fields['X'].get()
        assert '过期' in window.header.banner.get()
        assert window.header.buttons['enable'].cget('state') == 'disabled'

        for action, title in (('claim', '获取控制权'), ('enable', '使能运动'), ('release', '释放控制权')):
            assert window.header.buttons[action].cget('text') == title
        window.pending = None
        window.header.stop_pressed(SimpleNamespace(x=0, y=0))
        assert window.pending is None
        center = (window.header.stop_diameter + 8)/2
        window.header.stop_pressed(SimpleNamespace(x=center, y=center))
        assert window.pending == 'stop'

        log = window.event_log
        log.clear()
        for index in range(510):
            log.add(f'event-{index}', 'WARN' if index == 509 else 'INFO')
        log.flush(0, force=True)
        assert len(log.text.get('1.0', 'end-1c').splitlines()) == 500
        assert log.text.get('1.0', 'end-1c').splitlines()[0].endswith('event-10')
        log.text.yview_moveto(0)
        root.update_idletasks()
        log.add('last-error', 'ERROR')
        log.flush(0, force=True)
        assert log.text.yview()[0] < .1  # Appending does not drag history to bottom.
        log.latest()
        assert log.text.yview()[1] >= .999
        log.toggle_filter()
        assert len(log.text.get('1.0', 'end-1c').splitlines()) == 2
        log.add('last-error', 'ERROR')
        log.flush(0, force=True)
        assert '重复 2 次' in log.text.get('1.0', 'end-1c')
        before = client.send.call_count
        log.copy()
        assert 'last-error' in root.clipboard_get()
        log.clear()
        assert not log.text.get('1.0', 'end-1c').strip()
        assert client.send.call_count == before
        log.toggle_filter()
        window.details.notebook.select(1)
        root.update_idletasks()
        check_bounds(root)
    finally:
        if window is not None:
            window.close()
        else:
            root.destroy()


@pytest.mark.skipif(os.environ.get('ARM_TEST_GUI') != '1', reason='requires an X11 display')
@pytest.mark.parametrize('mobile', [False, True])
def test_embedded_camera_independent_frames_and_fold(mobile):
    import numpy as np
    from camera_config.loader import load_config

    client = MagicMock()
    client.fresh.return_value = client.owns.return_value = False
    client.status = None
    client.refresh.return_value = ([], 0)
    source = MagicMock()
    source.settings = load_config()['preview']
    source.snapshot.return_value = {}
    root = tk.Tk()
    window = None
    try:
        window = (MobileArmWindow if mobile else ArmWindow)(root, client, camera=source)
        if not window.camera_visible:
            pytest.skip('screen too narrow for expanded preview')
        root.update_idletasks()
        panel = window.camera_panel
        assert window.header.buttons['claim'].winfo_rooty() == window.camera_frame.winfo_rooty()
        assert window.feedback_panel.winfo_rooty() == window.camera_frame.winfo_rooty()
        now = time.monotonic()
        panel.update(now)
        assert panel.views['color']['status'] == '等待图像'
        assert panel.views['depth']['status'] == '等待图像'
        pixels = np.zeros((120, 160, 3), np.uint8)
        pixels[:, :, 0] = 255
        frame = SimpleNamespace(rgb=pixels, revision=1)
        source.snapshot.return_value = {'color': (frame, ''), 'depth': (None, '等待图像')}
        panel.update(now + 1)
        assert panel.views['color']['photo'].width() == 160
        assert panel.views['depth']['photo'] is None
        source.snapshot.return_value = {'color': (None, '图像超时'), 'depth': (frame, '')}
        panel.update(now + 2)
        assert panel.views['color']['photo'] is None
        assert panel.views['depth']['photo'] is not None
        color_view = panel.views['color']
        assert color_view['canvas'].itemcget(color_view['cross'][0], 'state') == 'normal'
        source.snapshot.side_effect = RuntimeError('synthetic transport fault')
        panel.update(now + 3)
        assert all(view['photo'] is None for view in panel.views.values())
        assert not window.closed
        source.snapshot.side_effect = None
        source.snapshot.return_value = {'color': (frame, ''), 'depth': (frame, '')}
        panel.update(now + 4)
        assert all(view['photo'] is not None for view in panel.views.values())
        assert color_view['canvas'].itemcget(color_view['cross'][0], 'state') == 'hidden'
        assert window.camera_frame.winfo_rootx() > window.feedback_panel.winfo_rootx()
        assert panel.views['depth']['canvas'].winfo_rooty() > color_view['canvas'].winfo_rooty()
        for view in panel.views.values():
            canvas = view['canvas']
            assert canvas.winfo_rootx() + canvas.winfo_width() <= root.winfo_rootx() + root.winfo_width()
            assert canvas.winfo_rooty() + canvas.winfo_height() <= root.winfo_rooty() + root.winfo_height()
        window.toggle_camera()
        source.set_enabled.assert_called_with(False)
        assert not panel.visible
        assert all(view['photo'] is None for view in panel.views.values())
        window.toggle_camera()
        source.set_enabled.assert_called_with(True)
        panel.update(now + 5)
        assert all(view['photo'] is not None for view in panel.views.values())
        client.send.assert_not_called()
    finally:
        if window is not None:
            window.close()
        else:
            root.destroy()
