"""Always-visible device summary and independent RGB-D thumbnails."""
from PyQt5.QtCore import QRect, Qt
from PyQt5.QtGui import QColor, QImage, QPainter, QPen
from PyQt5.QtWidgets import QFrame, QGridLayout, QLayout, QVBoxLayout, QWidget

from .hardware import LABELS
from .hardware_page import label


COLORS = {'off': '#69776f', 'ok': '#15633e', 'wait': '#665a2e', 'warn': '#925100', 'bad': '#a02d2a'}


class ImagePane(QWidget):
    def __init__(self):
        super().__init__()
        self.setMinimumHeight(64)
        self.revision = None
        self.reason = '等待图像'
        self.image = QImage()

    def present(self, frame, reason):
        revision = frame.revision if frame else None
        if (revision, reason) == (self.revision, self.reason):
            return
        self.revision, self.reason = revision, reason
        if frame is None:
            self.image = QImage()
        else:
            rgb = frame.rgb
            h, w = rgb.shape[:2]
            self.image = QImage(rgb.data, w, h, rgb.strides[0], QImage.Format_RGB888).copy()
        self.setToolTip(reason)
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor('#182d2a'))
        if self.image.isNull():
            painter.setPen(QPen(QColor('#506761'), 2))
            x, y = self.width() // 2, self.height() // 2 - 8
            painter.drawLine(x-10, y-10, x+10, y+10)
            painter.drawLine(x-10, y+10, x+10, y-10)
            painter.setPen(QColor('#b8cbbf'))
            painter.drawText(QRect(4, y+11, self.width()-8, 26), Qt.AlignCenter,
                             self.fontMetrics().elidedText(self.reason, Qt.ElideRight, self.width()-12))
        else:
            rect = QRect(self.rect().topLeft(), self.image.size().scaled(self.size(), Qt.KeepAspectRatio))
            rect.moveCenter(self.rect().center())
            painter.drawImage(rect, self.image)


class StatusRail(QFrame):
    def __init__(self):
        super().__init__()
        self.setObjectName('status')
        layout = QVBoxLayout(self)
        # A previous large viewport must not set the minimum size of the window.
        layout.setSizeConstraint(QLayout.SetNoConstraint)
        layout.setContentsMargins(14, 16, 14, 14)
        layout.setSpacing(8)
        self.header = QWidget()
        summary = QVBoxLayout(self.header)
        summary.setContentsMargins(0, 0, 0, 0)
        summary.addWidget(label('设备状态', 'section'))
        grid = QGridLayout()
        grid.setContentsMargins(0, 0, 0, 0)
        grid.setVerticalSpacing(2)
        summary.addLayout(grid, 1)
        self.rows = {}
        for i, (key, name) in enumerate(LABELS.items()):
            title, device = label('', 'state'), label(name, 'device')
            title.setAlignment(Qt.AlignVCenter | Qt.AlignRight)
            grid.addWidget(device, i, 0)
            grid.addWidget(title, i, 1)
            self.rows[key] = title, device
        layout.addWidget(self.header)
        self.panes = {}
        self.captions = []
        for key, name in [('color', 'RGB   /   彩色'), ('depth', 'DEPTH   /   对齐深度')]:
            block = QVBoxLayout()
            block.setSpacing(4)
            caption = label(name, 'section')
            self.captions.append(caption)
            block.addWidget(caption)
            pane = ImagePane()
            self.panes[key] = pane
            block.addWidget(pane)
            layout.addLayout(block)
        layout.addStretch(1)
        self.previous = {}

    def fit_workspace(self, width, height, nav_width):
        layout = self.layout()
        margins = layout.contentsMargins()
        sides = margins.left() + margins.right()
        usable = height - margins.top() - margins.bottom()
        header_h = max(self.header.layout().minimumSize().height(), round(usable * .32))
        # Three inter-section gaps (including the bottom stretch) and two captions.
        non_image = header_h + 3 * layout.spacing() + sum(c.sizeHint().height() + 4 for c in self.captions)
        units = max(1, min((round(width * 300 / 1160) - sides) // 4,
                           (width - nav_width - 440 - sides) // 4,
                           (usable - non_image) // 6))
        self.setFixedWidth(sides + 4 * units)
        self.header.setFixedHeight(header_h)
        for pane in self.panes.values():
            pane.setFixedHeight(3 * units)

    def preview_size(self):
        pane = self.panes['color']
        scale = pane.devicePixelRatioF()
        return round(pane.width() * scale), round(pane.height() * scale)

    def show_states(self, states):
        for key, value in states.items():
            if value == self.previous.get(key):
                continue
            self.previous[key] = value
            title, device = self.rows[key]
            title.setText('●  ' + value.title)
            title.setStyleSheet(f'color: {COLORS[value.level]}')
            for widget in (title, device):
                widget.setToolTip(value.detail)

    def show_images(self, images):
        for key, (frame, reason) in images.items():
            self.panes[key].present(frame, reason)
