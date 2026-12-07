"""Display-only RGB/depth canvases. All Tk image work stays on the GUI thread."""

import tkinter as tk

from camera_config.loader import load_config
from .dashboard import BG, COLORS, label

try:
    from PIL import Image, ImageTk
    IMAGE_ERROR = None
except ImportError as exc:
    IMAGE_ERROR = str(exc)


class CameraPanel:
    def __init__(self, parent, source, log, error=None):
        self.source, self.log = source, log
        self.error = error or IMAGE_ERROR
        self.settings = source.settings if source is not None else load_config()['preview']
        self.next_update = 0.0
        self.visible = True
        self.views = {}
        parent.columnconfigure(0, weight=1)
        label(parent, text='相机预览', font=('Noto Sans CJK SC', 12, 'bold'), fg=COLORS['good']).grid(
            row=0, column=0, sticky='w', pady=(0, 7))
        for row, (kind, title) in enumerate((('color', '彩色 RGB'), ('depth',
                f'深度伪彩色 · 0 至 {self.settings["depth_max_mm"]/1000:g} m，黑色为无效')), 1):
            parent.rowconfigure(row, weight=1, uniform='camera')
            slot = tk.Frame(parent, bg=BG)
            slot.grid(row=row, column=0, sticky='nsew', pady=(0, 8))
            slot.columnconfigure(0, weight=1)
            slot.rowconfigure(1, weight=1)
            label(slot, text=title, font=('Noto Sans CJK SC', 9)).grid(row=0, column=0, sticky='w', pady=(0, 4))
            canvas = tk.Canvas(slot, bg='#102029', width=1, height=1, highlightthickness=1,
                               highlightbackground='#304651', takefocus=False)
            canvas.grid(row=1, column=0, sticky='nsew')
            image = canvas.create_image(0, 0, anchor='center')
            cross = [canvas.create_line(0, 0, 1, 1, width=3, fill='#647c87') for _ in range(2)]
            message = canvas.create_text(0, 0, text='等待图像', fill='#91a8b2',
                                         font=('Noto Sans CJK SC', 9), justify='center')
            self.views[kind] = dict(canvas=canvas, image=image, cross=cross, message=message,
                                    photo=None, revision=None, status=None)
            canvas.bind('<Configure>', self.resized)

    def resized(self, _=None):
        for view in self.views.values():
            canvas = view['canvas']
            x, y = canvas.winfo_width()/2, canvas.winfo_height()/2
            canvas.coords(view['image'], x, y)
            canvas.coords(view['cross'][0], x-18, y-28, x+18, y+8)
            canvas.coords(view['cross'][1], x-18, y+8, x+18, y-28)
            canvas.coords(view['message'], x, y+40)
            canvas.itemconfigure(view['message'], width=max(1, canvas.winfo_width()-20))
        if self.source is not None and self.views:
            self.source.set_size(min(v['canvas'].winfo_width()-4 for v in self.views.values()),
                                 min(v['canvas'].winfo_height()-4 for v in self.views.values()))

    def set_visible(self, visible):
        self.visible = visible
        if self.source is not None:
            self.source.set_enabled(visible)
        self.next_update = 0.0
        for kind in self.views:
            self.show_missing(kind, '等待图像' if visible else '预览已暂停')

    def show_missing(self, kind, reason):
        view = self.views[kind]
        if view['status'] == reason and view['photo'] is None:
            return
        canvas = view['canvas']
        canvas.itemconfigure(view['image'], image='')
        view['photo'], view['revision'] = None, None
        for cross in view['cross']:
            canvas.itemconfigure(cross, state='normal')
        canvas.itemconfigure(view['message'], text=reason[:100], state='normal')
        if reason not in ('等待图像', '预览已暂停'):
            self.log.add(f'相机 {kind}：{reason}', 'WARN')
        view['status'] = reason

    def update(self, now):
        if not self.visible or now < self.next_update:
            return
        self.next_update = now + 1 / self.settings['fps']
        try:
            frames = self.source.snapshot() if self.source is not None else {}
        except Exception as exc:
            frames = {kind: (None, f'预览读取失败：{exc}') for kind in self.views}
        for kind, view in self.views.items():
            frame, reason = frames.get(kind, (None, '等待图像'))
            if self.error or frame is None:
                self.show_missing(kind, self.error or reason)
                continue
            if view['revision'] == frame.revision:
                continue
            try:
                pixels = Image.fromarray(frame.rgb)
                photo = view['photo']
                if photo is None or (photo.width(), photo.height()) != pixels.size:
                    photo = ImageTk.PhotoImage(pixels, master=view['canvas'])
                    view['canvas'].itemconfigure(view['image'], image=photo)
                    view['photo'] = photo
                else:
                    photo.paste(pixels)
                for cross in view['cross']:
                    view['canvas'].itemconfigure(cross, state='hidden')
                view['canvas'].itemconfigure(view['message'], state='hidden')
                if view['status'] != '图像正常':
                    self.log.add(f'相机 {kind}：图像已接入 / 恢复')
                view['status'], view['revision'] = '图像正常', frame.revision
            except Exception as exc:
                self.show_missing(kind, f'显示失败：{exc}')
