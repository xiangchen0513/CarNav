"""Arm-only layout, maintained independently of the mobile-arm window."""

import tkinter as tk

from .keyboard_window import KeyboardWindow


class ArmWindow(KeyboardWindow):
    def __init__(self, root, client, **camera_options):
        super().__init__(root, client, mobile=False, **camera_options)

    def build_body(self, body):
        body.columnconfigure(0, weight=1, uniform='panel')
        body.columnconfigure(1, weight=1, uniform='panel')
        body.rowconfigure(0, weight=1)
        controls = tk.Frame(body, bg='#17242c')
        controls.grid(row=0, column=0, sticky='nsew', padx=(0, 14))
        controls.columnconfigure(0, weight=1)
        controls.rowconfigure(2, weight=1)
        actions = tk.Frame(controls, bg='#17242c')
        actions.grid(row=0, column=0, sticky='ew', pady=(0, 10))
        self.header.build_actions(actions)
        self.arm_panel = tk.Frame(controls, bg='#17242c')
        self.arm_panel.grid(row=1, column=0, sticky='new')
        self.build_arm_panel(self.arm_panel)
        footer = tk.Frame(controls, bg='#17242c')
        footer.grid(row=2, column=0, sticky='nsew')
        self.build_keyboard_footer(footer)
        feedback = tk.Frame(body, bg='#17242c')
        feedback.grid(row=0, column=1, sticky='nsew', padx=(14, 0))
        self.build_feedback_column(feedback)
