from PyQt5.QtWidgets import QComboBox, QStackedWidget, QVBoxLayout, QWidget

from ..experiments import PROJECTS


class ExperimentsPage(QWidget):
    def __init__(self):
        super().__init__()
        layout = QVBoxLayout(self)
        self.selector = QComboBox()
        self.selector.setAccessibleName('测试项目')
        self.selector.setPlaceholderText('请选择测试项目')
        self.selector.addItems([title for title, _ in PROJECTS])
        self.selector.setCurrentIndex(-1)
        layout.addWidget(self.selector)
        self.stack = QStackedWidget()
        self.empty = QWidget()
        self.stack.addWidget(self.empty)
        layout.addWidget(self.stack, 1)
        self.views = {}
        self.selector.currentIndexChanged.connect(self._select)

    def _select(self, index):
        if index < 0:
            self.stack.setCurrentWidget(self.empty)
            return
        if index not in self.views:
            _, create_page = PROJECTS[index]
            self.views[index] = create_page()
            self.stack.addWidget(self.views[index])
        self.stack.setCurrentWidget(self.views[index])
