"""Short-lived X11 helper for the supervised RViz process.

Kept out of Qt's process so a broken X socket cannot block GUI shutdown.
"""

import argparse
import json
import socket
import time


def matches_process(actual_pid, machine, classes, transient, dialog, pid, hostname):
    return (actual_pid == pid and bool(machine)
            and machine.split('.')[0] == hostname.split('.')[0]
            and any('rviz' in name.lower() for name in classes)
            and not transient and not dialog)


def seat_window(connection, window, root, host_id, deadline):
    from Xlib import X
    from Xlib.protocol import event
    host = connection.create_resource_object('window', host_id)
    # ICCCM withdrawal: let the WM finish unframing the client before attaching
    # it. Otherwise a delayed WM reparent can steal it back from the Qt page.
    window.unmap()
    root.send_event(event.UnmapNotify(event=root, window=window, from_configure=False),
                    event_mask=X.SubstructureNotifyMask | X.SubstructureRedirectMask)
    connection.flush()
    try:
        while window.query_tree().parent.id != root.id:
            if time.monotonic() >= deadline:
                raise TimeoutError('窗口管理器未释放 RViz 主窗口')
            time.sleep(.05)
        size = host.get_geometry()
        window.reparent(host, 0, 0)
        window.configure(x=0, y=0, width=size.width, height=size.height)
        window.map()
        connection.sync()
        if window.query_tree().parent.id != host_id:
            raise RuntimeError('RViz 未进入 Qt 原生容器')
    except Exception:
        window.reparent(root, 0, 0)
        window.map()
        connection.sync()
        raise


def find_window(pid, timeout, host_id):
    from Xlib import X, display, error

    connection = display.Display()
    try:
        atoms = {name: connection.intern_atom(name) for name in (
            '_NET_CLIENT_LIST', '_NET_WM_PID', 'WM_CLIENT_MACHINE',
            '_NET_WM_WINDOW_TYPE', '_NET_WM_WINDOW_TYPE_DIALOG')}
        root = connection.screen().root
        hostname = socket.gethostname()
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            clients = root.get_full_property(atoms['_NET_CLIENT_LIST'], X.AnyPropertyType)
            for xid in reversed(list(clients.value) if clients is not None else []):
                if time.monotonic() >= deadline:
                    break
                window = connection.create_resource_object('window', int(xid))
                try:
                    identity = window.get_full_property(atoms['_NET_WM_PID'], X.AnyPropertyType)
                    actual_pid = int(identity.value[0]) if identity is not None and len(identity.value) else None
                    if actual_pid != pid:
                        continue
                    machine = window.get_full_property(atoms['WM_CLIENT_MACHINE'], X.AnyPropertyType)
                    machine = bytes(machine.value).decode('utf-8', 'replace').rstrip('\0') if machine else ''
                    classes = window.get_wm_class() or ()
                    transient = window.get_wm_transient_for()
                    types = window.get_full_property(atoms['_NET_WM_WINDOW_TYPE'], X.AnyPropertyType)
                    dialog = types is not None and atoms['_NET_WM_WINDOW_TYPE_DIALOG'] in types.value
                    if (matches_process(actual_pid, machine, classes, transient, dialog, pid, hostname)
                            and window.get_attributes().map_state == X.IsViewable):
                        seat_window(connection, window, root, host_id, deadline)
                        return int(xid)
                except error.XError:
                    # A candidate can disappear between reading the list and its properties.
                    continue
            time.sleep(.15)
        raise TimeoutError('未找到本次 RViz 的可见主窗口（需支持 _NET_CLIENT_LIST 的 X11 窗口管理器）')
    finally:
        connection.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--pid', required=True, type=int)
    parser.add_argument('--host', required=True, type=int)
    parser.add_argument('--timeout', type=float, default=20)
    args = parser.parse_args()
    try:
        print(json.dumps(dict(xid=find_window(args.pid, args.timeout, args.host))), flush=True)
        return 0
    except Exception as exc:
        print(json.dumps(dict(error=f'{type(exc).__name__}: {exc}')), flush=True)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
