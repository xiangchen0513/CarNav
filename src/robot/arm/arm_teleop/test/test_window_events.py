from types import SimpleNamespace
import time
from unittest.mock import MagicMock
import pytest

from arm_teleop.arm_input import ArmInput
from arm_teleop.keyboard_window import KeyboardWindow


def window():
    result = KeyboardWindow.__new__(KeyboardWindow)
    result.root = MagicMock()
    result.client = MagicMock()
    result.input = ArmInput(mobile=True)
    result.keys = {}
    result.releases = {}
    result.pending = None
    result.closed = False
    result.focused = True
    result.was_enabled = False
    result.last_tick = time.monotonic()
    result.last_tick_finished = result.last_tick
    result.last_tick_cost = 0.0
    result.last_timing_log = 0.0
    result.next_telemetry = 0.0
    result.telemetry_signature = None
    result.keycaps = {key: (MagicMock(), key) for key in ('n8', 'n4', 'n5', 'n7', 's', 'space')}
    result.cap_styles = {}
    result.gripper_percent = 100
    result.header = MagicMock()
    result.details = MagicMock()
    result.event_log = MagicMock()
    result.camera_panel = MagicMock()
    result.ui_link_state = None
    result.client.refresh.return_value = ([], 0)
    for name in ('status', 'guidance', 'key_event', 'action_note', 'mode_text', 'pose', 'intent', 'detail',
                 'arm_speed_text', 'gripper_speed_text'):
        setattr(result, name, MagicMock())
    result.client.fresh.return_value = True
    result.client.owns.return_value = True
    result.client.status = {
        'enabled': False, 'mock': True, 'allow_motion': True, 'owner': 'our-session',
        'stop_ok': True, 'workspace_guard': False, 'feedback': {}, 'message': 'test',
        'limits': {'linear_speed_m_s': 0.02, 'angular_speed_rad_s': 0.08,
                   'base_linear_speed_m_s': 0.2, 'base_angular_speed_rad_s': 0.3, 'gripper_speed': 1500},
    }
    return result


def test_x11_repeat_pair_does_not_repeat_num5():
    obj = window()
    event = SimpleNamespace(keycode=84, keysym='KP_5', state=0)
    obj.press(event)
    assert obj.pending == 'clear_error'
    obj.pending = None
    obj.release(event)
    obj.press(event)
    assert obj.pending is None
    obj.root.after_cancel.assert_called_once()
    obj.release(event)
    callback = obj.root.after.call_args.args[1]
    callback()
    obj.press(event)
    assert obj.pending == 'clear_error'


def test_focus_out_cancels_input_and_pending_motion_not_enable_state():
    obj = window()
    obj.client.status['enabled'] = True
    obj.input.press('i')
    obj.input.press('n8')
    obj.pending = 'open'
    obj.root.focus_displayof.return_value = None
    obj.focus_changed()
    assert not obj.input.active and obj.pending is None
    assert obj.client.status['enabled']
    obj.request('enable')
    obj.request('open')
    assert obj.pending is None
    obj.client.send.assert_not_called()


@pytest.mark.parametrize('action', ['stop', 'release'])
def test_focus_out_preserves_explicit_stop_or_release(action):
    obj = window()
    obj.request(action)
    obj.pause_unfocused_input()
    obj.request('enable')
    assert obj.pending == action


@pytest.mark.parametrize('pending_stop', [False, True])
def test_focus_return_guides_recovery_without_enabling_or_claiming(pending_stop):
    obj = window()
    obj.input.press('n8')
    obj.root.focus_displayof.return_value = None
    obj.focus_changed()
    obj.pending = 'stop' if pending_stop else None
    obj.client.owns.return_value = False
    obj.client.status.update(owner=None, feedback={'state': 5})
    obj.root.focus_displayof.return_value = obj.root
    obj.focus_changed()
    assert obj.focused and not obj.input.active
    obj.input.press('n8')  # A held key must not resume through autorepeat.
    assert not obj.input.active
    assert obj.pending == ('stop' if pending_stop else None)
    obj.client.send.assert_not_called()
    note = obj.action_note.set.call_args.args[0]
    assert '已切回' in note
    assert ('尚待发送' if pending_stop else 'state=4') in note
    assert '[GUI focus restored]' in obj.client.get_logger().info.call_args.args[0]


def test_close_releases_without_sdk_or_gripper_command():
    obj = window()
    obj.client.owns.return_value = True
    obj.close()
    obj.close()
    obj.client.send.assert_called_once_with('release')
    obj.root.destroy.assert_called_once()


def test_stale_status_never_discards_stop_or_sends_jog(monkeypatch):
    from arm_teleop import keyboard_window
    monkeypatch.setattr(keyboard_window.rclpy, 'spin_once', lambda *a, **kw: None)
    obj = window()
    obj.status = MagicMock()
    obj.last_tick = time.monotonic()
    obj.client.fresh.return_value = False
    obj.client.session = 'our-session'
    obj.client.status = {'owner': 'our-session'}
    obj.input.press('n8')
    obj.pending = 'stop'
    obj.tick()
    obj.client.send.assert_called_once_with('stop')
    assert obj.pending == 'stop' and not obj.input.active


def test_disarmed_key_lights_and_release_restores_cap():
    obj = window()
    event = SimpleNamespace(keycode=80, keysym='KP_8', state=0)
    obj.press(event)
    cap = obj.keycaps['n8'][0]
    assert cap.configure.call_args.kwargs['relief'] == 'sunken'
    assert cap.configure.call_args.kwargs['bg'] == '#c29241'
    obj.client.send.assert_not_called()
    obj.release(event)
    obj.root.after.call_args.args[1]()
    assert cap.configure.call_args.kwargs['relief'] == 'raised'
    assert not obj.input.active


def test_combined_keys_mode_switch_and_unbound_key():
    obj = window()
    obj.client.status['enabled'] = True
    obj.press(SimpleNamespace(keycode=80, keysym='KP_Up', state=0))
    obj.press(SimpleNamespace(keycode=83, keysym='KP_4', state=0))
    for key in ('n8', 'n4'):
        assert obj.keycaps[key][0].configure.call_args.kwargs['bg'] == '#287e73'
    obj.press(SimpleNamespace(keycode=39, keysym='s', state=0))
    assert obj.input.mode == 'RPY'
    assert 'Pitch' in obj.keycaps['n8'][0].configure.call_args.kwargs['text']
    assert not obj.input.active
    obj.press(SimpleNamespace(keycode=79, keysym='KP_Home', state=0))
    assert obj.keycaps['n7'][0].configure.call_args.kwargs['relief'] == 'flat'
    assert obj.keycaps['n7'][0].configure.call_args.kwargs['bg'] == '#1c2b33'
    assert not obj.input.active


def test_top_row_digit_explains_unbound_without_lighting_keypad():
    obj = window()
    obj.press(SimpleNamespace(keycode=17, keysym='8', state=0))
    assert '主键区数字未绑定' in obj.key_event.set.call_args.args[0]
    assert obj.keycaps['n8'][0].configure.call_args.kwargs['relief'] == 'raised'
    assert not obj.input.active and obj.pending is None


def test_focus_loss_hides_held_highlight_and_cancels_motion():
    obj = window()
    obj.press(SimpleNamespace(keycode=80, keysym='KP_8', state=0))
    obj.root.focus_displayof.return_value = None
    obj.focus_changed()
    assert obj.keycaps['n8'][0].configure.call_args.kwargs['relief'] == 'raised'
    assert obj.pending is None and not obj.input.active
    assert '失焦' in obj.action_note.set.call_args.args[0]


def test_focus_switch_keeps_enabled_zero_jog_then_new_press_moves(monkeypatch):
    from arm_teleop import keyboard_window
    monkeypatch.setattr(keyboard_window.rclpy, 'spin_once', lambda *a, **kw: None)
    obj = window()
    obj.client.status['enabled'] = obj.was_enabled = True
    event = SimpleNamespace(keycode=80, keysym='KP_8', state=0)
    obj.press(event)
    obj.input.press('i')
    obj.release(event)  # Pending X11 repeat release cannot unlock a held key.
    obj.pause_unfocused_input()
    obj.root.after_cancel.assert_called_once()
    assert not obj.releases
    obj.press(SimpleNamespace(keycode=91, keysym='KP_Decimal', state=0))
    obj.tick()
    obj.client.send.assert_called_once_with('jog', arm=[0]*6, base=[0]*3)
    assert obj.was_enabled and '保持使能' in obj.guidance.set.call_args.args[0]
    obj.root.focus_displayof.return_value = obj.root
    obj.focus_changed()
    obj.press(event)  # Old held key cannot resume via autorepeat.
    assert not obj.input.active
    obj.release(event)
    obj.root.after.call_args.args[1]()
    obj.press(event)
    obj.tick()
    obj.client.send.assert_called_with('jog', arm=[.01, 0, 0, 0, 0, 0], base=[0]*3)
    assert all(call.args[0] == 'jog' for call in obj.client.send.call_args_list)


@pytest.mark.parametrize('failure', ['timeout', 'stale'])
def test_unfocused_window_does_not_bypass_watchdogs(monkeypatch, failure):
    from arm_teleop import keyboard_window
    monkeypatch.setattr(keyboard_window.rclpy, 'spin_once', lambda *a, **kw: None)
    obj = window()
    obj.client.status['enabled'] = obj.was_enabled = True
    obj.client.session = 'our-session'
    obj.pause_unfocused_input()
    if failure == 'timeout':
        obj.last_tick -= .3
    else:
        obj.client.fresh.return_value = False
    obj.tick()
    obj.client.send.assert_called_once_with('stop')


def test_minimize_pauses_input_but_child_unmap_does_not():
    obj = window()
    obj.input.press('n8')
    obj.unmapped(SimpleNamespace(widget=object()))
    assert obj.focused and obj.input.active
    obj.unmapped(SimpleNamespace(widget=obj.root))
    assert not obj.focused and not obj.input.active and obj.pending is None
    obj.root.winfo_viewable.return_value = False
    obj.focus_changed()
    assert not obj.focused


def test_enabled_tick_shows_mock_pose_and_intent(monkeypatch):
    from arm_teleop import keyboard_window
    monkeypatch.setattr(keyboard_window.rclpy, 'spin_once', lambda *a, **kw: None)
    obj = window()
    obj.client.status['enabled'] = obj.was_enabled = True
    obj.client.status['feedback'] = {'pose_mm_rad': [200, 0, 300, 3.14159265359, 0, 0]}
    obj.press(SimpleNamespace(keycode=80, keysym='KP_8', state=0))
    obj.tick()
    assert not obj.closed
    assert '模拟位姿' in obj.pose.set.call_args.args[0]
    assert '180.0' in obj.pose.set.call_args.args[0]
    assert '10.0' in obj.intent.set.call_args.args[0]
    obj.client.send.assert_called_once_with('jog', arm=[.01, 0, 0, 0, 0, 0], base=[0, 0, 0])


def test_disarmed_tick_cancels_key_but_keeps_physical_highlight(monkeypatch):
    from arm_teleop import keyboard_window
    monkeypatch.setattr(keyboard_window.rclpy, 'spin_once', lambda *a, **kw: None)
    obj = window()
    obj.press(SimpleNamespace(keycode=80, keysym='KP_8', state=0))
    obj.tick()
    assert not obj.closed and not obj.input.active
    assert obj.keycaps['n8'][0].configure.call_args.kwargs['relief'] == 'sunken'
    assert '尚未使能' in obj.guidance.set.call_args.args[0]
    obj.client.send.assert_called_once_with('jog', arm=[0]*6, base=[0]*3)


def test_unowned_action_reports_not_sent(monkeypatch):
    from arm_teleop import keyboard_window
    monkeypatch.setattr(keyboard_window.rclpy, 'spin_once', lambda *a, **kw: None)
    obj = window()
    obj.client.owns.return_value = False
    obj.request('open')
    obj.tick()
    obj.client.send.assert_not_called()
    assert '没有控制权' in obj.action_note.set.call_args.args[0]


def mobile_window():
    from arm_teleop.mobile_arm_window import BASE_KEYS, SPEED_LABELS, MobileArmWindow
    obj = window()
    obj.__class__ = MobileArmWindow
    for key in (*BASE_KEYS, *SPEED_LABELS, 'ndot'):
        obj.keycaps[key] = (MagicMock(), key)
    obj.client.status['enabled'] = True
    return obj


def test_mobile_uppercase_and_arm_highlight_independently():
    obj = mobile_window()
    obj.press(SimpleNamespace(keycode=44, keysym='J', state=2))
    obj.press(SimpleNamespace(keycode=80, keysym='KP_8', state=2))
    assert obj.keycaps['j'][0].configure.call_args.kwargs['bg'] == '#287e73'
    assert '向左横移' in obj.keycaps['j'][0].configure.call_args.kwargs['text']
    assert obj.keycaps['n8'][0].configure.call_args.kwargs['bg'] == '#287e73'
    arm, base = obj.input.velocity(obj.client.status['limits'])
    assert arm[0] == .01 and base == [0, .2, 0]
    obj.release(SimpleNamespace(keycode=44, keysym='j', state=0))
    obj.root.after.call_args.args[1]()
    assert obj.keycaps['j'][0].configure.call_args.kwargs['relief'] == 'raised'
    assert obj.keycaps['n8'][0].configure.call_args.kwargs['relief'] == 'sunken'


def test_mobile_punctuation_is_separate_from_gripper():
    obj = mobile_window()
    obj.press(SimpleNamespace(keycode=60, keysym='greater', state=1))
    assert '右后平移' in obj.keycaps['.'][0].configure.call_args.kwargs['text']
    assert obj.pending is None
    obj.press(SimpleNamespace(keycode=91, keysym='KP_Decimal', state=0))
    assert obj.pending == 'open'
    assert obj.keycaps['.'][0].configure.call_args.kwargs['relief'] == 'sunken'
    assert obj.keycaps['ndot'][0].configure.call_args.kwargs['relief'] == 'sunken'


def test_mobile_speed_caps_unbound_and_stop_cancels_both():
    obj = mobile_window()
    obj.press(SimpleNamespace(keycode=52, keysym='Z', state=2))
    assert obj.input.base.linear_scale == 1
    assert '请用小写' in obj.keycaps['z'][0].configure.call_args.kwargs['text']
    assert obj.keycaps['z'][0].configure.call_args.kwargs['relief'] == 'sunken'
    obj.press(SimpleNamespace(keycode=31, keysym='i', state=0))
    obj.press(SimpleNamespace(keycode=80, keysym='KP_8', state=0))
    obj.press(SimpleNamespace(keycode=65, keysym='space', state=0))
    assert not obj.input.active and obj.pending == 'stop'
    assert obj.keycaps['i'][0].configure.call_args.kwargs['bg'] == '#c29241'


def test_escape_does_not_redraw_destroyed_widgets():
    obj = mobile_window()
    obj.press(SimpleNamespace(keycode=9, keysym='Escape', state=0))
    assert obj.closed
    obj.root.destroy.assert_called_once()
    obj.keycaps['j'][0].configure.assert_not_called()


def test_held_key_during_enable_requires_release_and_repress(monkeypatch):
    from arm_teleop import keyboard_window
    monkeypatch.setattr(keyboard_window.rclpy, 'spin_once', lambda *a, **kw: None)
    obj = window()
    obj.client.status['enabling'] = True
    event = SimpleNamespace(keycode=80, keysym='KP_8', state=0)
    obj.press(event)
    obj.tick()
    assert not obj.input.active and '正在使能' in obj.status.set.call_args.args[0]
    obj.client.status.update(enabling=False, enabled=True)
    obj.tick()
    obj.press(event)  # Auto-repeat cannot restore a held direction.
    obj.tick()
    assert obj.client.send.call_args.kwargs['arm'] == [0]*6
    obj.release(event)
    obj.root.after.call_args.args[1]()
    obj.press(event)
    obj.tick()
    assert obj.client.send.call_args.kwargs['arm'][0] == .01


def test_telemetry_throttles_counters_but_not_faults():
    obj = window()
    status = obj.client.status
    obj.render_telemetry(status, 10)
    for count in range(1, 5):
        status['diagnostics'] = {'velocity_count': count}
        obj.render_telemetry(status, 10 + count*.04)
    assert obj.pose.set.call_count == obj.detail.set.call_count == 1
    obj.render_telemetry(status, 10.21)
    assert obj.detail.set.call_count == 2
    status['feedback'] = {'error': 31}
    obj.render_telemetry(status, 10.22)
    assert obj.detail.set.call_count == 3
    assert '31' in obj.detail.set.call_args.args[0]


@pytest.mark.parametrize('stage', ['x11', 'ros'])
def test_timing_reports_stall_and_stops_instead_of_jogging(monkeypatch, stage):
    from arm_teleop import keyboard_window
    obj = window()
    clock = [10.0]
    obj.last_tick = obj.last_tick_finished = clock[0]
    obj.client.status['enabled'] = obj.was_enabled = True
    obj.input.press('n8')
    monkeypatch.setattr(keyboard_window, 'time', SimpleNamespace(monotonic=lambda: clock[0]))

    def stall(*args, **kwargs):
        clock[0] += .643
        return [], 0

    if stage == 'ros':
        obj.client.refresh.side_effect = stall
    if stage == 'x11':
        obj.root.winfo_pointerxy.side_effect = stall
    obj.tick()
    assert not obj.closed and not obj.input.active
    obj.client.send.assert_called_once_with('stop')
    warnings = [call.args[0] for call in obj.client.get_logger().warning.call_args_list]
    assert any('[GUI timeout]' in line and f'{stage}_ms=643.0' in line for line in warnings)


def test_telemetry_rate_does_not_reduce_control_heartbeats(monkeypatch):
    from arm_teleop import keyboard_window
    obj = window()
    clock = [10.0]
    obj.last_tick = obj.last_tick_finished = clock[0]
    monkeypatch.setattr(keyboard_window, 'time', SimpleNamespace(monotonic=lambda: clock[0]))
    monkeypatch.setattr(keyboard_window.rclpy, 'spin_once', lambda *a, **kw: None)
    for _ in range(5):
        obj.tick()
        clock[0] += .04
    assert not obj.closed
    assert obj.client.send.call_count == 5
    assert obj.pose.set.call_count == 1


def test_slider_change_cancels_held_keys_without_sending_motion():
    obj = window()
    obj.input.press('n8')
    obj.change_speed('arm', '75')
    assert obj.input.arm_scale == .75 and obj.gripper_percent == 100
    assert not obj.input.active and obj.pending is None
    obj.input.press('n8')
    assert not obj.input.active
    obj.input.release('n8')
    obj.input.press('n8')
    assert obj.input.velocity(obj.client.status['limits'])[0][0] == .015
    obj.change_speed('gripper', '20')
    assert obj.gripper_target_speed() == 300 and obj.input.arm_scale == .75
    assert not obj.input.active and obj.pending is None
    obj.client.send.assert_not_called()


def test_gripper_command_carries_selected_speed(monkeypatch):
    from arm_teleop import keyboard_window
    monkeypatch.setattr(keyboard_window.rclpy, 'spin_once', lambda *a, **kw: None)
    obj = window()
    obj.client.status['enabled'] = True
    obj.change_speed('gripper', '40')
    obj.request('open')
    obj.tick()
    obj.client.send.assert_called_once_with('open', speed=600)


def test_missing_gripper_limit_refuses_command(monkeypatch):
    from arm_teleop import keyboard_window
    monkeypatch.setattr(keyboard_window.rclpy, 'spin_once', lambda *a, **kw: None)
    obj = window()
    obj.client.status['limits'].pop('gripper_speed')
    obj.request('open')
    obj.tick()
    assert not obj.closed
    obj.client.send.assert_not_called()
    assert '未提供速度上限' in obj.action_note.set.call_args.args[0]
