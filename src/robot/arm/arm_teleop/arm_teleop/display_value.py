"""Avoid redundant Tcl variable writes and the resulting X11 redraws."""

import tkinter as tk


class DisplayValue(tk.StringVar):
    def __init__(self, master=None, value=''):
        super().__init__(master=master, value=value)
        self._displayed = str(value)

    def set(self, value):
        value = str(value)
        if value != self._displayed:
            super().set(value)
            self._displayed = value
