"""Tk-only dashboard widgets. They never call the SDK or publish commands."""

from math import degrees
import tkinter as tk
from tkinter import ttk

from .dashboard_model import EventHistory, action_availability, robot_fresh, system_cards
from .display_value import DisplayValue
from .presentation import key_function, movement_keys


BG = '#17242c'
PANEL = '#21343e'
FG = '#dce7eb'
MUTED = '#91a8b2'
COLORS = dict(good='#83d7cb', warn='#efc36a', bad='#ff8d82', muted=MUTED)
FONT = ('Noto Sans CJK SC', 10)


def label(parent, **kwargs):
    return tk.Label(parent, **dict(dict(bg=BG, fg=FG, font=FONT, anchor='w', justify='left'), **kwargs))


def button(parent, text, command):
    return tk.Button(parent, text=text, command=command, takefocus=False, bg='#304651', fg=FG,
                     activebackground='#42616c', activeforeground='white', relief='flat',
                     font=('Noto Sans CJK SC', 9), padx=8, pady=4)


class StatusHeader:
    def __init__(self, parent, window):
        self.window = window
        self.cache = {}
        frame = tk.Frame(parent, bg=BG)
        frame.pack(fill='x', padx=20, pady=(10, 4))
        heading = tk.Frame(frame, bg=BG)
        heading.pack(fill='x')
        label(heading, text=window.title, font=('Noto Sans CJK SC', 18, 'bold')).pack(side='left')
        self.environment = label(heading, text='等待驱动', fg=COLORS['warn'], padx=12)
        self.environment.pack(side='left', padx=12)
        self.focus = label(heading, text='键盘输入就绪', fg=MUTED, font=('Noto Sans CJK SC', 9))
        self.focus.pack(side='right')
        self.camera_toggle = button(heading, '显示相机', lambda: None)
        self.camera_toggle.pack(side='right', padx=10)
        cards = tk.Frame(frame, bg=BG)
        cards.pack(fill='x', pady=(7, 5))
        self.cards = {}
        for col, (key, title) in enumerate((('driver', '驱动通信'), ('robot', '机械臂连接'),
                                           ('owner', '控制权'), ('motion', '运动许可'), ('fault', '故障'))):
            cards.columnconfigure(col, weight=1, uniform='status')
            card = tk.Frame(cards, bg=PANEL, padx=10, pady=4)
            card.grid(row=0, column=col, sticky='ew', padx=(0, 6 if col < 4 else 0))
            label(card, text=title, bg=PANEL, fg=MUTED, font=('Noto Sans CJK SC', 9)).pack(anchor='w')
            value = label(card, text='未知', bg=PANEL, font=('Noto Sans CJK SC', 11, 'bold'))
            value.pack(anchor='w')
            self.cards[key] = value
        self.banner = DisplayValue(parent)

    def build_actions(self, parent):
        bar = tk.Frame(parent, bg=BG)
        bar.pack(fill='x')
        self.buttons = {}
        for title, action in (('获取控制权', 'claim'), ('使能运动', 'enable'), ('释放控制权', 'release')):
            widget = button(bar, title, lambda a=action: self.window.request(a))
            widget.pack(side='left', padx=(0, 10))
            self.buttons[action] = widget

    def build_stop(self, parent, escape_key):
        self.stop = tk.Canvas(parent, width=1, height=1, bg=BG, highlightthickness=0, takefocus=False)
        self.stop.pack(anchor='ne')
        self.stop_diameter = 0
        self.circle = self.stop.create_oval(0, 0, 0, 0, fill='#ba3d36', outline='#f29a80', width=3)
        self.stop_title = self.stop.create_text(0, 0, text='STOP', fill='white', font=('DejaVu Sans', 18, 'bold'))
        self.stop_caption = self.stop.create_text(0, 0, text='软件停止\n空格 / 点击', fill='white',
                                                 justify='center', font=('Noto Sans CJK SC', 9))
        self.stop.bind('<ButtonPress-1>', self.stop_pressed)
        self.stop.bind('<ButtonRelease-1>', lambda _: self.stop.itemconfigure(self.circle, fill='#ba3d36'))
        escape_key.bind('<Configure>', self.resize_stop, add='+')

    def resize_stop(self, event):
        diameter = round(event.width * 1.2)
        if diameter == self.stop_diameter:
            return
        self.stop_diameter = diameter
        size = diameter + 8
        center = size / 2
        self.stop.configure(width=size, height=size)
        self.stop.coords(self.circle, 4, 4, size-4, size-4)
        self.stop.coords(self.stop_title, center, center-20)
        self.stop.coords(self.stop_caption, center, center+22)

    def stop_pressed(self, event):
        center = (self.stop_diameter + 8) / 2
        if (event.x-center)**2 + (event.y-center)**2 <= (self.stop_diameter/2)**2:
            self.stop.itemconfigure(self.circle, fill='#802d29')
            self.window.request('stop')

    def update(self, status, fresh, owns, now):
        for key, (text, tone) in system_cards(status, fresh, owns, now).items():
            value = (text, tone)
            if self.cache.get(key) != value:
                self.cards[key].configure(text=text, fg=COLORS[tone])
                self.cache[key] = value
        for key, allowed in action_availability(status, fresh, owns, now).items():
            if self.cache.get('button_'+key) != allowed:
                self.buttons[key].configure(state='normal' if allowed else 'disabled')
                self.cache['button_'+key] = allowed
        environment = '等待驱动' if not fresh else '模拟 · 无硬件' if status.get('mock') else '实车'
        if self.cache.get('environment') != environment:
            self.environment.configure(text=environment)
            self.cache['environment'] = environment
        focus = '键盘输入就绪' if self.window.focused else '窗口失焦 · 输入清零'
        if self.cache.get('focus') != focus:
            self.focus.configure(text=focus)
            self.cache['focus'] = focus
        hint = self.window.guidance.get()
        if fresh and not robot_fresh(status, fresh, now):
            hint = '机械臂反馈未知或过期；请检查控制器连接，旧数据不代表当前状态。'
        ready = fresh and owns and robot_fresh(status, fresh, now) and status.get('enabled')
        self.banner.set('' if ready and not (status.get('feedback') or {}).get('error')
                        and status.get('stop_ok', True) and not status.get('stop_pending') else hint[:60])


class DetailPanel:
    def __init__(self, parent, window):
        self.window = window
        self.next_update = 0.0
        self.was_fresh = None
        self.fields = {}
        label(parent, text='机械臂详情', font=('Noto Sans CJK SC', 12, 'bold'), fg=COLORS['good']).pack(anchor='w')
        style = ttk.Style(parent)
        style.theme_use('clam')
        style.configure('ArmDashboard.TNotebook', background=BG, borderwidth=0)
        style.configure('ArmDashboard.TNotebook.Tab', background='#304651', foreground=MUTED,
                        font=('Noto Sans CJK SC', 9), padding=(9, 3))
        style.map('ArmDashboard.TNotebook.Tab', background=[('selected', '#284b56')],
                  foreground=[('selected', COLORS['good'])])
        notebook = self.notebook = ttk.Notebook(parent, takefocus=False, height=166, style='ArmDashboard.TNotebook')
        notebook.bind('<KeyPress>', window.press)
        notebook.bind('<KeyRelease>', window.release)
        notebook.pack(fill='x', pady=(5, 3))
        main, extra = tk.Frame(notebook, bg=BG), tk.Frame(notebook, bg=BG)
        notebook.add(main, text='位姿与输入')
        notebook.add(extra, text='更多详情')
        for col in range(3):
            main.columnconfigure(col, weight=1, uniform='value')
        for index, name in enumerate(('X', 'Y', 'Z', 'Rx', 'Ry', 'Rz')):
            var = self.fields[name] = DisplayValue(parent, '--')
            label(main, textvariable=var, font=('DejaVu Sans Mono', 10), padx=4).grid(
                row=index//3, column=index % 3, sticky='ew', pady=3)
        self.joints = DisplayValue(parent, 'J1–J6  --')
        label(main, textvariable=self.joints, font=('DejaVu Sans Mono', 9)).grid(row=2, column=0, columnspan=3, sticky='w', pady=3)
        self.controller = DisplayValue(parent, 'mode -- / state -- / queue --')
        label(main, textvariable=self.controller, font=('Noto Sans CJK SC', 9), fg=MUTED).grid(row=3, column=0, columnspan=3, sticky='w')
        self.input_text = DisplayValue(parent, '输入：无')
        label(main, textvariable=self.input_text, font=('Noto Sans CJK SC', 9), fg=COLORS['good']).grid(row=4, column=0, columnspan=3, sticky='w', pady=3)
        self.more = DisplayValue(parent)
        label(extra, textvariable=self.more, font=('Noto Sans CJK SC', 9), wraplength=440).pack(anchor='w', padx=5, pady=5)
        window.build_speed_controls(parent)

    def update(self, status, fresh, now):
        valid = robot_fresh(status, fresh, now)
        active = movement_keys(self.window.input.active) if valid and status.get('enabled') and self.window.focused else set()
        descriptions = [key_function(k, self.window.input.mode, self.window.input.mobile) for k in sorted(active)]
        self.input_text.set('输入（非实测）：' + (' / '.join(descriptions) if descriptions else '无'))
        if now < self.next_update and valid == self.was_fresh:
            return
        self.next_update, self.was_fresh = now + .2, valid
        feedback = (status or {}).get('feedback') or {}
        pose = feedback.get('pose_mm_rad') if valid else None
        for index, name in enumerate(self.fields):
            value = pose[index] if pose and len(pose) == 6 else None
            unit = 'mm' if index < 3 else '°'
            if value is not None and index >= 3:
                value = degrees(value)
            self.fields[name].set(f'{name} {value:7.1f} {unit}' if value is not None else f'{name} -- {unit}')
        joints = feedback.get('joints') if valid else None
        self.joints.set('\n'.join('   '.join(f'J{i+1} {degrees(joints[i]):6.1f}°' for i in range(row, row+3))
                                 for row in (0, 3)) if joints and len(joints) >= 6 else 'J1–J6  --（无有效反馈）')
        self.controller.set(
            f'mode {feedback.get("mode", "--")} / state {feedback.get("state", "--")} / queue {feedback.get("queued", "--")}'
            if valid else '控制器反馈未知 / 过期')
        velocity = ((status or {}).get('diagnostics') or {}).get('last_velocity') or {}
        self.more.set(
            f'反馈年龄：{max(0, now-feedback["received"])*1000:.0f} ms\n'
            f'TCP 偏移 (mm/rad)：{feedback.get("tcp_offset_mm_rad", "未知")}\n'
            f'负载 [kg, 重心 mm]：{feedback.get("tcp_load", "未知")}\n'
            f'TCP 空间限制：{"开启" if status.get("workspace_guard") else "未开启"}\n'
            f'最近 SDK 返回：{velocity.get("result", "尚未下发")}\n'
            'SDK 接受不代表动作完成；软件停止不替代实体急停。'
            if valid else '反馈未知 / 过期，不显示缓存值为当前状态。')


class EventLog:
    def __init__(self, parent, window):
        self.history = EventHistory()
        self.filter_warnings = False
        self.rendered = []
        self.version = -1
        self.next_flush = 0.0
        toolbar = tk.Frame(parent, bg=BG)
        toolbar.pack(fill='x', pady=(7, 4))
        label(toolbar, text='事件日志', font=('Noto Sans CJK SC', 11, 'bold')).pack(side='left')
        for text, action in (('最新', self.latest), ('清屏', self.clear), ('复制', self.copy)):
            button(toolbar, text, action).pack(side='right', padx=(4, 0))
        self.filter_button = button(toolbar, '全部', self.toggle_filter)
        self.filter_button.pack(side='right', padx=4)
        box = tk.Frame(parent, bg=BG)
        box.pack(fill='both', expand=True)
        scrollbar = tk.Scrollbar(box, takefocus=False)
        scrollbar.pack(side='right', fill='y')
        self.text = tk.Text(box, height=5, width=1, wrap='word', state='disabled',
                            bg='#102029', fg=FG, insertbackground=FG, relief='flat',
                            padx=8, pady=6, font=('Noto Sans CJK SC', 9),
                            yscrollcommand=scrollbar.set, takefocus=False)
        self.text.pack(fill='both', expand=True)
        scrollbar.configure(command=self.text.yview)
        for level, color in (('INFO', FG), ('WARN', COLORS['warn']), ('ERROR', COLORS['bad'])):
            self.text.tag_configure(level, foreground=color)
        # Text class bindings must never consume Space or the keypad. Copy uses
        # the dedicated button, preserving the application's Ctrl+C quit binding.
        self.text.bind('<KeyPress>', window.press)
        self.text.bind('<KeyRelease>', window.release)

    def add(self, message, level='INFO'):
        self.history.add(message, level)

    def flush(self, now, force=False):
        if not force and now < self.next_flush:
            return
        self.next_flush = now + .2
        if self.version == self.history.version:
            return
        rows = self.history.rows(self.filter_warnings)
        at_bottom = self.text.yview()[1] >= .999
        old_position = self.text.yview()[0]
        common = 0
        for left, right in zip(self.rendered, rows):
            if left != right:
                break
            common += 1
        self.text.configure(state='normal')
        self.text.delete(f'{common+1}.0', 'end')
        for level, line in rows[common:]:
            self.text.insert('end', line + '\n', level)
        self.text.configure(state='disabled')
        if at_bottom:
            self.text.see('end')
        else:
            self.text.yview_moveto(old_position)
        self.rendered, self.version = rows, self.history.version

    def toggle_filter(self):
        self.filter_warnings = not self.filter_warnings
        self.filter_button.configure(text='警告/错误' if self.filter_warnings else '全部')
        self.version = -1
        self.flush(0, force=True)

    def clear(self):
        self.history.clear()
        self.flush(0, force=True)

    def latest(self):
        self.text.see('end')

    def copy(self):
        try:
            text = self.text.get('sel.first', 'sel.last')
        except tk.TclError:
            text = self.text.get('1.0', 'end-1c')
        self.text.clipboard_clear()
        self.text.clipboard_append(text)
