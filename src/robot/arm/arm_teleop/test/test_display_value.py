import tkinter as tk

from arm_teleop.display_value import DisplayValue


def test_identical_text_does_not_write_to_tcl():
    root = tk.Tcl()  # No display or hardware required.
    value = DisplayValue(root, 'initial')
    writes = []
    value.trace_add('write', lambda *args: writes.append(value.get()))
    for _ in range(100):
        value.set('initial')
    assert writes == []
    value.set('changed')
    value.set('changed')
    value.set('initial')
    assert writes == ['changed', 'initial']
