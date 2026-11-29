"""Main window and navigation between the five workspaces."""

from pathlib import Path

from PySide6.QtWidgets import (
    QHBoxLayout,
    QListWidget,
    QMainWindow,
    QStackedWidget,
    QWidget,
)

from .compare import CompareView
from .i18n import tr
from .model_view import ModelView
from .run_view import RunView
from .scenario import ScenarioEditor
from .verification import VerificationView
from .workers import TaskHub


class MainWindow(QMainWindow):
    def __init__(self, root=None):
        super().__init__()
        root = Path(root) if root is not None else Path.cwd()
        self.setWindowTitle(tr("title"))
        self.resize(1320, 860)
        self.hub = TaskHub(self)
        self.editor = ScenarioEditor(root, self.hub)
        self.run = RunView(root, self.hub, self.editor.validate, self.open_sample)
        self.compare = CompareView(root, self.hub, self.open_sample)
        self.verification = VerificationView(
            root, self.hub, self.editor.validate, self.open_sample
        )
        self.model = ModelView(root, self.hub)
        self.nav, self.pages = QListWidget(), QStackedWidget()
        self.nav.setMaximumWidth(155)
        for key, page in (
            ("scenario", self.editor),
            ("run", self.run),
            ("compare", self.compare),
            ("verification", self.verification),
            ("model_view", self.model),
        ):
            self.nav.addItem(tr(key))
            self.pages.addWidget(page)
        self.nav.currentRowChanged.connect(self.pages.setCurrentIndex)
        self.nav.setCurrentRow(0)
        wrapper = QWidget()
        layout = QHBoxLayout(wrapper)
        layout.addWidget(self.nav)
        layout.addWidget(self.pages, 1)
        self.setCentralWidget(wrapper)

    def open_sample(self, bundle, index):
        self.nav.setCurrentRow(self.pages.indexOf(self.model))
        self.model.open(bundle, index)

    def closeEvent(self, event):
        self.hub.shutdown()
        super().closeEvent(event)
