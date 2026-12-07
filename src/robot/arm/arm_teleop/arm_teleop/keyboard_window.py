import argparse
from math import degrees, isfinite
import os
import sys
import time
import tkinter as tk

import rclpy

from .arm_client import ArmClient
from .arm_input import ArmInput, normalize_key
from .display_value import DisplayValue
from .dashboard import DetailPanel, EventLog, StatusHeader
from .dashboard_model import driver_event, robot_fresh
from .camera_panel import CameraPanel
from .presentation import ACTIONS, input_gate, key_function, movement_keys, pose_text


class KeyboardWindow:
    """Shared event loop and safety state; concrete windows own their layouts."""

    title = '机械臂遥控'
    geometry = '1060x760'
    minimum = (1000, 720)

    def __init__(self, root, client, mobile, camera=None, camera_error=None, show_camera=True):
        self.root, self.client = root, client
        self.input = ArmInput(mobile)
        self.keys = {}
        self.releases = {}
        self.pending = None
        self.closed = False
        self.last_tick = time.monotonic()
        self.last_tick_finished = self.last_tick
        self.last_tick_cost = 0.0
        self.last_timing_log = 0.0
        self.next_telemetry = 0.0
        self.telemetry_signature = None
        self.was_enabled = False
        self.focused = True
        self.keycaps = {}
        self.cap_styles = {}
        self.gripper_percent = 100
        root.title(self.title)
        root.geometry(self.geometry)
        root.minsize(*self.minimum)
        root.configure(bg='#17242c')
        self.status = DisplayValue(root, '等待驱动连接；启动窗口不会自动运动。')
        self.guidance = DisplayValue(root, '先获取控制权，再使能；虚拟键仅显示实体键盘输入。')
        self.key_event = DisplayValue(root, '尚未收到按键。请点击本窗口，然后使用右侧小键盘。')
        self.action_note = DisplayValue(root, '尚未发送操作请求。')
        self.mode_text = DisplayValue(root)
        self.pose = DisplayValue(root, '暂无位姿反馈')
        self.intent = DisplayValue(root, '有效运动输入：无')
        self.detail = DisplayValue(root)
        self.arm_speed_text = DisplayValue(root)
        self.gripper_speed_text = DisplayValue(root)
        self.header = StatusHeader(root, self)
        self.ui_link_state = None
        self.camera_requested = show_camera
        self.camera_visible = False
        self.panes = tk.PanedWindow(root, orient='horizontal', bg='#17242c',
                                   sashwidth=7, borderwidth=0, opaqueresize=False)
        self.panes.pack(fill='both', expand=True, padx=20, pady=10)
        body = tk.Frame(self.panes, bg='#17242c')
        self.panes.add(body, minsize=self.minimum[0]-40, stretch='always')
        self.build_body(body)
        self.camera_frame = tk.Frame(self.panes, bg='#17242c')
        self.camera_panel = CameraPanel(self.camera_frame, camera, self.event_log, camera_error)
        self.camera_panel.set_visible(False)
        self.header.camera_toggle.configure(command=self.toggle_camera,
                                            state='normal' if show_camera else 'disabled')
        if show_camera and root.winfo_screenwidth() >= self.minimum[0]+320:
            self.toggle_camera()
        self.action_note.trace_add('write', self.note_changed)
        self.event_log.add('界面已启动；先获取控制权，再使能。启动本身不会运动。')
        root.bind('<KeyPress>', self.press)
        root.bind('<KeyRelease>', self.release)
        root.bind('<FocusOut>', lambda _: root.after_idle(self.focus_changed))
        root.bind('<FocusIn>', lambda _: root.after_idle(self.focus_changed))
        root.bind('<Unmap>', self.unmapped)
        root.protocol('WM_DELETE_WINDOW', self.close)
        root.focus_set()
        self.render_keys()
        self.render_speed_settings()
        root.after(40, self.tick)

    def toggle_camera(self):
        if not self.camera_requested:
            return
        if self.camera_visible:
            self.panes.forget(self.camera_frame)
            self.root.minsize(*self.minimum)
            self.header.camera_toggle.configure(text='显示相机')
        else:
            width = self.minimum[0] + 320
            if self.root.winfo_screenwidth() < width:
                self.event_log.add(f'嵌入预览需要至少 {width}px 宽度；可使用独立相机预览窗口。', 'WARN')
                return
            self.root.minsize(width, self.minimum[1])
            self.root.geometry(f'{max(width, self.root.winfo_width())}x{max(self.minimum[1], self.root.winfo_height())}')
            self.panes.add(self.camera_frame, minsize=280, width=320, stretch='never', padx=8)
            self.header.camera_toggle.configure(text='收起相机')
        self.camera_visible = not self.camera_visible
        self.camera_panel.set_visible(self.camera_visible)

    def build_speed_controls(self, parent):
        self.speed_sliders = {}
        for target, label in (('arm', self.arm_speed_text), ('gripper', self.gripper_speed_text)):
            self.label(parent, textvariable=label, font=('Noto Sans CJK SC', 9)).pack(anchor='w')
            slider = tk.Scale(parent, from_=10, to=100, resolution=1, orient='horizontal',
                              showvalue=False, width=10, sliderlength=18, takefocus=False,
                              borderwidth=1, highlightthickness=0, bg='#17242c',
                              troughcolor='#304651', activebackground='#83d7cb')
            slider.set(round(self.input.arm_scale * 100) if target == 'arm' else self.gripper_percent)
            slider.configure(command=lambda value, name=target: self.change_speed(name, value))
            slider.pack(fill='x')
            # Keyboard input remains teleop input, even after clicking a Scale.
            slider.bind('<KeyPress>', self.press)
            slider.bind('<KeyRelease>', self.release)
            slider.bind('<ButtonRelease-1>', lambda _, name=target: self.log_speed(name))
            self.speed_sliders[target] = slider

    def log_speed(self, target):
        text = self.arm_speed_text.get() if target == 'arm' else self.gripper_speed_text.get()
        self.event_log.add('速度调整：' + text)
        self.client.get_logger().info(f'[UI speed] {target}: {text}')

    def note_changed(self, *_):
        text = self.action_note.get()
        if text.startswith('待发送：'):
            return
        level = 'WARN' if any(word in text for word in ('超时', '失败', '忽略', '未发送')) else 'INFO'
        self.event_log.add(text, level)

    def refresh_dashboard(self, now, events, dropped):
        fresh, status = self.client.fresh(), self.client.status or {}
        self.header.update(status, fresh, self.client.owns(), now)
        self.details.update(status, fresh, now)
        link_state = (fresh, robot_fresh(status, fresh, now))
        if link_state != self.ui_link_state:
            self.event_log.add(
                f'连接：驱动 {"在线" if fresh else "未连接/超时"}，'
                f'机械臂反馈 {"有效" if link_state[1] else "未知/过期"}',
                'INFO' if all(link_state) else 'WARN')
            self.ui_link_state = link_state
        if dropped:
            self.event_log.add(f'界面接收积压，丢弃 {dropped} 条旧状态事件；详见驱动原始日志。', 'WARN')
        for event in events:
            self.event_log.add(*driver_event(event, self.client.session))
        self.event_log.flush(now)
        self.camera_panel.update(now)

    def change_speed(self, target, value):
        percent = float(value)
        if not isfinite(percent) or not 10 <= percent <= 100:
            raise ValueError('Speed slider must be in [10, 100]')
        if target == 'arm':
            if self.input.arm_scale == percent / 100:
                return
            self.input.set_arm_scale(percent / 100)
        elif target == 'gripper':
            if self.gripper_percent == round(percent):
                return
            self.gripper_percent = round(percent)
        else:
            raise ValueError('Unknown speed slider')
        # Do not accelerate held directions when the operator is dragging a slider.
        self.input.cancel()
        self.action_note.set('速度已调整；松开方向键再重新按下。夹爪速度在下一次开合时生效。')
        self.render_speed_settings()
        self.render_keys()

    def gripper_target_speed(self):
        maximum = (self.client.status or {}).get('limits', {}).get('gripper_speed')
        if type(maximum) is not int or maximum < 1:
            return None
        return max(1, round(maximum * self.gripper_percent / 100))

    def render_speed_settings(self):
        arm_percent = round(self.input.arm_scale * 100)
        if not self.client.fresh():
            self.arm_speed_text.set(f'TCP速度 {arm_percent}% | 等待驱动速度上限')
            self.gripper_speed_text.set(f'夹爪 {self.gripper_percent}% | 等待驱动速度上限')
            return
        limits = self.client.status['limits']
        self.arm_speed_text.set(
            f'TCP速度 {arm_percent}% | {limits["linear_speed_m_s"]*1000*self.input.arm_scale:.1f} mm/s'
            f' / {degrees(limits["angular_speed_rad_s"])*self.input.arm_scale:.1f} °/s')
        speed = self.gripper_target_speed()
        self.gripper_speed_text.set(
            f'夹爪 {self.gripper_percent}% | SDK 速度值 {speed}，下次开合生效' if speed is not None
            else '夹爪：驱动未提供速度上限，请更新并重启驱动')

    def build_body(self, body):
        raise NotImplementedError('Use ArmWindow or MobileArmWindow')

    def build_arm_panel(self, left, width=470):
        self.label(left, textvariable=self.mode_text, fg='#83d7cb').pack(anchor='w', pady=(0, 6))
        pad = tk.Frame(left, bg='#17242c')
        pad.pack(fill='x')
        for col in range(3):
            pad.columnconfigure(col, weight=1, uniform='key')
        for row, codes in enumerate((('n7', 'n8', 'n9'), ('n4', 'n5', 'n6'), ('n1', 'n2', 'n3'))):
            for col, key in enumerate(codes):
                self.add_key(pad, key, key[1:], row, col)
        self.add_key(pad, 'n0', '0', 3, 0, span=2)
        self.add_key(pad, 'ndot', '.', 3, 2)
        extras = tk.Frame(left, bg='#17242c')
        extras.pack(fill='x', pady=(8, 0))
        for col, (key, title) in enumerate((('s', 'S'), ('space', '空格'), ('Escape', 'Esc'))):
            extras.columnconfigure(col, weight=1, uniform='extra')
            self.add_key(extras, key, title, 0, col)

    def build_feedback_panel(self, right, width=470):
        self.details = DetailPanel(right, self)

    def build_feedback_column(self, parent):
        parent.columnconfigure(0, weight=1)
        parent.rowconfigure(1, weight=1)
        self.feedback_panel = tk.Frame(parent, bg='#17242c')
        self.feedback_panel.grid(row=0, column=0, sticky='new')
        self.build_feedback_panel(self.feedback_panel)
        self.log_panel = tk.Frame(parent, bg='#17242c')
        self.log_panel.grid(row=1, column=0, sticky='nsew', pady=(8, 0))
        self.event_log = EventLog(self.log_panel, self)

    def build_keyboard_footer(self, parent):
        parent.columnconfigure(0, weight=1)
        self.hints_panel = tk.Frame(parent, bg='#17242c')
        self.hints_panel.grid(row=0, column=0, sticky='new', padx=(0, 12))
        self.build_hints(self.hints_panel)
        stop_area = tk.Frame(parent, bg='#17242c')
        stop_area.grid(row=0, column=1, sticky='ne', padx=(0, 3), pady=(8, 0))
        self.header.build_stop(stop_area, self.keycaps['Escape'][0])

    def build_hints(self, parent):
        self.label(parent, text='操作提示', fg='#91a8b2', font=('Noto Sans CJK SC', 11, 'bold')).pack(anchor='w', pady=(4, 3))
        text = ('S  切换 XYZ / RPY     Num5  清错\n'
                'Num0 / Num.  关 / 开夹爪     空格  软件停止\n'
                '切走窗口清零输入；切回后重新按键。\n'
                '青色键：有效输入；黄色键：收到按键但受限。\n'
                '软件停止不替代实体急停；当前没有环境避障。')
        if self.input.mobile:
            text = ('底盘：小写转向，大写横移（Caps Lock / Shift）\n'
                    'q/z、w/x、e/c 调速；k 取消底盘输入。\n') + text
        hints = self.label(parent, text=text, width=1, font=('Noto Sans CJK SC', 9), fg='#91a8b2')
        hints.pack(fill='x')
        banner = self.label(parent, textvariable=self.header.banner, width=1,
                            font=('Noto Sans CJK SC', 9), fg='#efc36a')
        banner.pack(fill='x', pady=(3, 0))
        parent.bind('<Configure>', lambda event: (
            hints.configure(wraplength=max(1, event.width)),
            banner.configure(wraplength=max(1, event.width))))

    @staticmethod
    def label(parent, **kwargs):
        options = dict(bg='#17242c', fg='#c8dae2', justify='left', anchor='w',
                       font=('Noto Sans CJK SC', 10))
        options.update(kwargs)
        return tk.Label(parent, **options)

    def add_key(self, parent, key, title, row, col, span=1, height=2):
        # Labels, not buttons: mouse interaction must never command movement.
        cap = self.label(parent, anchor='center', justify='center', height=height,
                         borderwidth=2, relief='raised', padx=4, pady=4)
        cap.grid(row=row, column=col, columnspan=span, sticky='ew', padx=3, pady=3)
        self.keycaps[key] = (cap, title)

    def key_aliases(self, key):
        return {key}

    def key_label(self, key, title, held):
        return f'{title}\n{key_function(key, self.input.mode)}'

    def render_keys(self):
        self.mode_text.set('平移模式 XYZ · 基坐标系' if self.input.mode == 'XYZ' else '旋转模式 RPY · 角速度控制')
        enabled = (self.client.fresh() and self.client.owns()
                   and self.client.status.get('enabled', False))
        held = set(self.keys.values()) if self.focused else set()
        for key, (cap, title) in self.keycaps.items():
            aliases = self.key_aliases(key)
            pressed = bool(aliases & held)
            valid = enabled and bool(aliases & self.input.active & held)
            if key in ('n1', 'n7'):
                style = (self.key_label(key, title, held), '#1c2b33', 'flat', '#60747e')
            else:
                style = (self.key_label(key, title, held),
                         '#287e73' if pressed and valid else '#c29241' if pressed else '#2b3d48',
                         'sunken' if pressed else 'raised',
                         '#ffffff' if not pressed or valid else '#17242c')
            # Avoid redundant X11 widget updates on every heartbeat.
            if self.cap_styles.get(key) != style:
                cap.configure(text=style[0], bg=style[1], relief=style[2],
                              fg=style[3])
                self.cap_styles[key] = style

    def press(self, event):
        if not self.focused:
            return 'break'
        code = event.keycode
        if code in self.releases:
            self.root.after_cancel(self.releases.pop(code))
        if code in self.keys:
            return 'break'
        key = normalize_key(event.keysym)
        # Keep unbound keypad events in diagnostics, never as a motion binding.
        key = {'KP_7': 'n7', 'KP_Home': 'n7', 'KP_1': 'n1', 'KP_End': 'n1'}.get(event.keysym, key)
        self.keys[code] = key
        old_mode = self.input.mode
        action = self.input.press(key)
        if self.input.mode != old_mode:
            self.event_log.add(f'机械臂输入模式切换为 {self.input.mode}')
        if event.state & 4 and key.lower() == 'c':
            action = 'quit'
        if action:
            self.request(action)
        if self.closed:
            return 'break'
        hint = key_function(key, self.input.mode, self.input.mobile)
        if len(key) == 1 and key.isdigit():
            hint = '主键区数字未绑定，请使用右侧小键盘（可检查 Num Lock）'
        self.key_event.set(f'按下：{event.keysym}  [keycode={code}]  |  {hint}')
        if '未绑定' in hint:
            self.event_log.add(hint, 'WARN')
        self.client.get_logger().info(
            f'[KEY down] keysym={event.keysym}, keycode={code}, normalized={key}, '
            f'mode={self.input.mode}, function={hint}, '
            f'fresh={self.client.fresh()}, owned={self.client.owns()}, '
            f'enabled={(self.client.status or {}).get("enabled", False)}')
        self.render_keys()
        return 'break'

    def release(self, event):
        code = event.keycode
        if code in self.releases:
            self.root.after_cancel(self.releases[code])

        def finish():
            self.releases.pop(code, None)
            key = self.keys.pop(code, None)
            if key:
                self.input.release(key)
                self.key_event.set(f'松开：{event.keysym}  [keycode={code}]')
                self.client.get_logger().info(f'[KEY up] keysym={event.keysym}, keycode={code}, normalized={key}')
            self.render_keys()

        # X11 autorepeat may emit Release/Press pairs; real release stops within 25 ms.
        self.releases[code] = self.root.after(25, finish)
        return 'break'

    def pause_unfocused_input(self):
        was_focused = self.focused
        self.focused = False
        self.input.cancel()
        # Keep held keys quarantined: release may be delivered to another window.
        # In particular a delayed X11 autorepeat release must not unlock a key.
        for timer in self.releases.values():
            self.root.after_cancel(timer)
        self.releases.clear()
        if self.pending not in ('stop', 'release'):
            self.pending = None
        if was_focused:
            self.action_note.set('窗口失焦：方向输入已清零，保持现有使能；切回后松开并重新按键。')
            self.client.get_logger().info(
                '[GUI focus lost] zero jog while unfocused; no disarm or lease release; '
                'pending non-stop actions cancelled')
        self.render_keys()

    def unmapped(self, event):
        if not self.closed and event.widget is self.root:
            self.pause_unfocused_input()

    def focus_changed(self):
        if self.closed:
            return
        was_focused = self.focused
        if self.root.focus_displayof() is None or not self.root.winfo_viewable():
            self.pause_unfocused_input()
            return
        self.focused = True
        if not was_focused:
            self.input.cancel()
            status = self.client.status or {}
            hint = ('停止请求尚待发送，请等待反馈，不会自动恢复运动。'
                    if self.pending in ('stop', 'release') else
                    input_gate(status, self.client.fresh(), self.client.owns()))
            self.action_note.set('已切回遥控窗口；松开所有方向键。' + hint)
            self.client.get_logger().info(
                f'[GUI focus restored] no automatic resume; fresh={self.client.fresh()}, '
                f'owned={self.client.owns()}, enabled={status.get("enabled", False)}, '
                f'state={(status.get("feedback") or {}).get("state")}; {hint}')
        self.render_keys()

    def request(self, action):
        if self.closed:
            return
        if action == 'quit':
            self.close()
            return
        if not self.focused and action not in ('stop', 'release'):
            self.action_note.set('窗口未获焦点，忽略操作；请先切回遥控窗口。')
            return
        if action in ('stop', 'release', 'claim', 'enable'):
            self.input.cancel()
        # A stop cannot be overwritten by a gripper/enable click before the next tick.
        if self.pending not in ('stop', 'release') or action in ('stop', 'release'):
            self.pending = action
            self.action_note.set(f'待发送：{ACTIONS.get(action, action)}；不代表已执行。')
            self.client.get_logger().info(f'[UI request] action={action}')
        else:
            self.action_note.set('停止请求优先，忽略本次操作。')

    def tick(self):
        if self.closed:
            return
        try:
            started = time.monotonic()
            gap = started - self.last_tick_finished
            # Synchronous X server round trip: a broken/frozen X11 connection must
            # stall this SAME thread, never leave a background motion heartbeat alive.
            self.root.winfo_pointerxy()
            probe_done = time.monotonic()
            events, dropped = self.client.refresh()
            now = time.monotonic()
            interval = now-self.last_tick
            if interval > 0.2:
                self.input.cancel()
                self.pending = 'stop'
                self.action_note.set('界面 / X11 响应超时：已请求停止，需重新使能。')
                self.client.get_logger().warning(
                    f'[GUI timeout] interval={interval:.3f}s > 0.200s; requesting stop; '
                    f'x11_ms={(probe_done-started)*1000:.1f}, ros_ms={(now-probe_done)*1000:.1f}, '
                    f'gap_ms={gap*1000:.1f}, previous_work_ms={self.last_tick_cost*1000:.1f}')
            self.last_tick = now
            if not self.focused:
                self.input.cancel()
                if self.pending not in ('stop', 'release'):
                    self.pending = None
            if not self.client.fresh():
                self.client.trace.emit('freshness', '[GUI feedback stale] input inhibited; check driver / SSH', 'warning')
                self.input.cancel()
                self.status.set('驱动连接：未连接 / 反馈超时 | 运动输入已禁止')
                self.guidance.set(input_gate({}, False, False))
                self.pose.set('反馈已过期，不显示旧位姿为当前位姿。')
                self.intent.set('有效运动输入：无')
                self.detail.set('请确认新驱动 arm_control 已启动，并检查 ROS 域和 SSH 连接。')
                self.next_telemetry = 0.0
                # Do not discard a stop requested while a driver operation is busy.
                # Only stop our previously owned session; never replay enable/gripper.
                previous = self.client.status or {}
                if previous.get('owner') == self.client.session:
                    self.client.send('stop')
                    self.pending = 'stop'
                else:
                    self.pending = None
                self.was_enabled = False
                control_done = time.monotonic()
            else:
                self.client.trace.emit('freshness', '[GUI feedback fresh] driver status available')
                status = self.client.status
                owns = self.client.owns()
                enabled = owns and status['enabled']
                if not enabled or not self.was_enabled:
                    if self.input.active:
                        self.client.get_logger().warning(
                            f'[INPUT inhibited] active={sorted(self.input.active)}, '
                            f'enabled={enabled}, previous_enabled={self.was_enabled}; release and press again')
                    self.input.cancel()
                self.was_enabled = enabled
                action, self.pending = self.pending, None
                if action == 'claim':
                    self.client.send('claim', mobile=self.input.mobile)
                    self.action_note.set('已发送：获取控制权；以驱动状态为准。')
                elif owns:
                    if action:
                        speed = self.gripper_target_speed() if action in ('open', 'close') else None
                        if action in ('open', 'close') and speed is None:
                            self.action_note.set('未发送夹爪指令：驱动未提供速度上限，请更新并重启驱动。')
                        else:
                            self.client.send(action, **({'speed': speed} if speed is not None else {}))
                            self.action_note.set(f'已发送：{ACTIONS.get(action, action)}；不是完成报告，请看驱动详情。')
                    else:
                        arm, base = self.input.velocity(status['limits'])
                        self.client.send('jog', arm=arm, base=base)
                elif action:
                    self.action_note.set(f'未发送：{ACTIONS.get(action, action)}；本窗口没有控制权。')
                control_done = time.monotonic()
                self.status.set(
                    f"{'模拟测试（不连接硬件）' if status['mock'] else '实车控制'} | 驱动连接：正常 | "
                    f"{'等待停止' if status.get('stop_pending') else '正在使能' if status.get('enabling') else '已使能' if enabled else '未使能'} | "
                    f"控制权：{'本窗口持有' if owns else '其他窗口持有' if status.get('owner') else '未获取'}")
                self.guidance.set(
                    '窗口未获焦点：持续发送零速度，保持使能；切回后重新按键。'
                    if enabled and not self.focused and not status.get('stop_pending')
                    and action not in ('stop', 'release')
                    and status.get('stop_ok', True) and not (status.get('feedback') or {}).get('error')
                    else input_gate(status, True, owns))
                limits = status['limits']
                arm, base = self.input.velocity(limits)
                active = movement_keys(self.input.active) if enabled else set()
                if active:
                    self.intent.set(
                        '运动输入（不是实测速度）：' + ', '.join(sorted(active)) + '\n'
                        f'平移 mm/s：{arm[0]*1000:.1f}, {arm[1]*1000:.1f}, {arm[2]*1000:.1f}\n'
                        f'旋转 °/s：{degrees(arm[3]):.1f}, {degrees(arm[4]):.1f}, {degrees(arm[5]):.1f}'
                        + (f'\n底盘 m/s, rad/s：{base[0]:.2f}, {base[1]:.2f}, {base[2]:.2f}' if self.input.mobile else ''))
                else:
                    self.intent.set('有效运动输入：无' + ('\n方向键已被取消，请松开后重新按下。' if movement_keys(set(self.keys.values())) else ''))
                self.render_telemetry(status, now)
            self.render_speed_settings()
            self.render_keys()
            self.refresh_dashboard(now, events, dropped)
            finished = time.monotonic()
            work = finished-started
            slow = interval > .15 or work > .08
            if finished-self.last_timing_log >= (1.0 if slow else 5.0):
                self.last_timing_log = finished
                timing = (f'[GUI timing] interval_ms={interval*1000:.1f}, '
                          f'x11_ms={(probe_done-started)*1000:.1f}, '
                          f'ros_ms={(now-probe_done)*1000:.1f}, '
                          f'control_ms={(control_done-now)*1000:.1f}, '
                          f'view_ms={(finished-control_done)*1000:.1f}, '
                          f'gap_ms={gap*1000:.1f}, previous_work_ms={self.last_tick_cost*1000:.1f}')
                self.client.trace.emit('timing', timing, 'warning' if slow else 'info')
            self.last_tick_cost = time.monotonic()-started
            self.last_tick_finished = time.monotonic()
            # Include callback work in the 40 ms period, without a catch-up burst.
            delay = max(1, int(1000 * (.04-self.last_tick_cost)))
            self.root.after(delay, self.tick)
        except Exception as exc:
            print(f'Teleop stopped: {exc}', file=sys.stderr)
            self.close()

    def render_telemetry(self, status, now):
        state = status.get('feedback') or {}
        signature = (status.get('owner'), status.get('enabled'), status.get('enabling'),
                     status.get('stop_pending'), status.get('stop_ok'), status.get('message'),
                     state.get('mode'), state.get('state'), state.get('error'), state.get('queued'))
        # Pose/counters at 5 Hz; faults and control transitions still update immediately.
        if now < self.next_telemetry and signature == self.telemetry_signature:
            return
        self.next_telemetry = now + .2
        self.telemetry_signature = signature
        limits = status['limits']
        diagnostics = status.get('diagnostics') or {}
        velocity = diagnostics.get('last_velocity') or {}
        self.pose.set(pose_text(state, status['mock']))
        self.detail.set(
            f"速度上限：{limits['linear_speed_m_s']*1000:.1f} mm/s, "
            f"{degrees(limits['angular_speed_rad_s']):.1f} °/s\n"
            f"TCP 偏移 (mm/rad)：{state.get('tcp_offset_mm_rad', '未知')}\n"
            f"负载 [kg, 重心 mm]：{state.get('tcp_load', '未知')}\n"
            f"错误码：{state.get('error', '?')} | TCP 空间限制：{'开启' if status['workspace_guard'] else '未开启'}\n"
            f"控制器 mode={state.get('mode', '?')}, state={state.get('state', '?')}, queue={state.get('queued', '?')}\n"
            f"后端速度调用 #{diagnostics.get('velocity_count', 0)}：{velocity.get('result', '尚未下发')}（非运动完成）\n"
            f"停止请求：{'失败，请使用物理急停' if not status['stop_ok'] else '等待 SDK 返回后停止' if status.get('stop_pending') else '未报告失败'}\n"
            f"驱动详情（原文）：{status['message']}")

    def close(self):
        if self.closed:
            return
        self.closed = True
        self.input.cancel()
        try:
            if self.client.owns():
                self.client.send('release')
        except Exception as exc:
            print(f'Release failed; driver watchdog must stop motion: {exc}', file=sys.stderr)
        finally:
            self.root.destroy()


def run(mobile=False, args=None):
    parser = argparse.ArgumentParser(description='X11 keyboard teleop; no SDK connection in GUI')
    parser.add_argument('--no-camera', action='store_true', help='Disable embedded camera subscriptions')
    parser.add_argument('--camera-config', help='Shared camera_config YAML override')
    options = parser.parse_args(args)
    if not os.environ.get('DISPLAY'):
        print('DISPLAY is empty. Use working SSH X11 forwarding (test xclock first).', file=sys.stderr)
        return 1
    root = client = window = camera = None
    try:
        root = tk.Tk()
        rclpy.init(args=[])
        client = ArmClient()
        client.start_receiver()
        camera_error = None
        if not options.no_camera:
            try:
                from camera_ros2.preview_stream import PreviewStream
                camera = PreviewStream(options.camera_config)
            except Exception as exc:
                camera_error = f'预览未启动：{exc}'
                client.get_logger().warning(camera_error)
        camera_options = dict(camera=camera, camera_error=camera_error, show_camera=not options.no_camera)
        if mobile:
            from .mobile_arm_window import MobileArmWindow
            window = MobileArmWindow(root, client, **camera_options)
        else:
            from .arm_window import ArmWindow
            window = ArmWindow(root, client, **camera_options)
        root.mainloop()
        return 0
    except KeyboardInterrupt:
        return 130
    except Exception as exc:
        print(f'Teleop failed: {exc}', file=sys.stderr)
        return 1
    finally:
        if window is not None and not window.closed:
            window.close()
        elif window is None and root is not None:
            root.destroy()
        if camera is not None:
            try:
                camera.close()
            except Exception as exc:
                print(f'Camera cleanup failed: {exc}', file=sys.stderr)
        if client is not None:
            client.stop_receiver()
            client.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
