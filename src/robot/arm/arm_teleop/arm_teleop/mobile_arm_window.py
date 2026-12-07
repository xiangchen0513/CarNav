"""Dedicated mobile-arm layout: chassis keys on the left, arm keys next."""

import tkinter as tk

from .keyboard_window import KeyboardWindow


BASE_KEYS = {
    'u': ('U', '前进左转', '左前平移'),
    'i': ('I', '前进', '前进'),
    'o': ('O', '前进右转', '右前平移'),
    'j': ('J', '原地左转', '向左横移'),
    'k': ('K', '停止底盘输入', '停止底盘输入'),
    'l': ('L', '原地右转', '向右横移'),
    'm': ('M', '后退右转', '左后平移'),
    ',': ('<', '后退', '后退'),
    '.': ('>', '后退左转', '右后平移'),
}
SPEED_LABELS = {
    'q': '总速度 +10%', 'z': '总速度 -10%',
    'w': '线速度 +10%', 'x': '线速度 -10%',
    'e': '角速度 +10%', 'c': '角速度 -10%',
}


class MobileArmWindow(KeyboardWindow):
    title = '底盘 + 机械臂联合遥控'
    geometry = '1340x760'
    minimum = (1280, 720)

    def __init__(self, root, client, **camera_options):
        super().__init__(root, client, mobile=True, **camera_options)
        self.key_event.set('尚未收到按键：左侧主键区控制底盘，右侧小键盘控制机械臂。')

    def build_body(self, body):
        for col, weight in enumerate((3, 3, 4)):
            body.columnconfigure(col, weight=weight, uniform='panel')
        body.rowconfigure(0, weight=1)
        controls = tk.Frame(body, bg='#17242c')
        controls.grid(row=0, column=0, columnspan=2, sticky='nsew')
        for col in range(2):
            controls.columnconfigure(col, weight=1, uniform='keyboard')
        controls.rowconfigure(2, weight=1)
        actions = tk.Frame(controls, bg='#17242c')
        actions.grid(row=0, column=0, columnspan=2, sticky='ew', padx=8, pady=(0, 10))
        self.header.build_actions(actions)
        self.base_panel = tk.Frame(controls, bg='#17242c')
        self.arm_panel = tk.Frame(controls, bg='#17242c')
        for col, panel in enumerate((self.base_panel, self.arm_panel)):
            panel.grid(row=1, column=col, sticky='new', padx=8)
        self.build_base_panel(self.base_panel)
        self.build_arm_panel(self.arm_panel, width=390)
        footer = tk.Frame(controls, bg='#17242c')
        footer.grid(row=2, column=0, columnspan=2, sticky='nsew', padx=8)
        self.build_keyboard_footer(footer)
        feedback = tk.Frame(body, bg='#17242c')
        feedback.grid(row=0, column=2, sticky='nsew', padx=8)
        self.build_feedback_column(feedback)

    def build_base_panel(self, panel):
        self.label(panel, text='底盘控制 · 主键区', fg='#83d7cb').pack(anchor='w', pady=(0, 6))
        pad = tk.Frame(panel, bg='#17242c')
        pad.pack(fill='x')
        for col in range(3):
            pad.columnconfigure(col, weight=1, uniform='base-key')
        for row, keys in enumerate((('u', 'i', 'o'), ('j', 'k', 'l'), ('m', ',', '.'))):
            for col, key in enumerate(keys):
                self.add_key(pad, key, f'{key} / {BASE_KEYS[key][0]}', row, col, height=3)
                self.keycaps[key][0].configure(font=('Noto Sans CJK SC', 9), pady=3)
        speeds = tk.Frame(panel, bg='#17242c')
        speeds.pack(fill='x')
        for col in range(3):
            speeds.columnconfigure(col, weight=1, uniform='speed-key')
        for row, keys in enumerate((('q', 'w', 'e'), ('z', 'x', 'c'))):
            for col, key in enumerate(keys):
                self.add_key(speeds, key, key, row, col)
                self.keycaps[key][0].configure(font=('Noto Sans CJK SC', 9), pady=3)

    def key_aliases(self, key):
        if key in BASE_KEYS:
            return {key, BASE_KEYS[key][0]}
        if key in SPEED_LABELS:
            return {key, key.upper()}
        return super().key_aliases(key)

    def key_label(self, key, title, held):
        if key in BASE_KEYS:
            upper, lower_action, upper_action = BASE_KEYS[key]
            if key in held:
                return f'{title}\n收到 {key}\n{lower_action}'
            if upper in held:
                return f'{title}\n收到 {upper}\n{upper_action}'
            return f'{title}\n小写: {lower_action}\n大写: {upper_action}'
        if key in SPEED_LABELS:
            if key.upper() in held:
                return f'{title} / {key.upper()}\n请用小写调速'
            return f'{title}\n{SPEED_LABELS[key]}'
        return super().key_label(key, title, held)
