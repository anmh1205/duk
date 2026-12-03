"""Main window and navigation between the five workspaces."""

from pathlib import Path

from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (
    QApplication,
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
    CLOSE_TIMEOUT_MS = 2000

    def __init__(self, root=None):
        super().__init__()
        root = Path(root) if root is not None else Path.cwd()
        self.setWindowTitle(tr("title"))
        self.resize(1320, 860)
        self.hub = TaskHub(self)
        self.hub.drained.connect(self.finish_close)
        self.dismissed_for_shutdown = False
        self.close_timer = QTimer(self)
        self.close_timer.setSingleShot(True)
        # The fallback dismisses the window while Qt still owns the active threads.
        # The last finished signal closes it and lets the application exit.
        self.close_timer.timeout.connect(self.dismiss_for_shutdown)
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
        for view in (self.run, self.verification):
            self.editor.configured.connect(view.empty_state.hide)
            view.empty_state.linkActivated.connect(
                lambda _link: self.nav.setCurrentRow(0)
            )
            view.status.linkActivated.connect(
                lambda _link, source=view: self.open_field(
                    source.status.toolTip(), source.status.property("field_summary")
                )
            )
        self.nav.currentRowChanged.connect(self.pages.setCurrentIndex)
        self.nav.setCurrentRow(0)
        wrapper = QWidget()
        layout = QHBoxLayout(wrapper)
        layout.addWidget(self.nav)
        layout.addWidget(self.pages, 1)
        self.setCentralWidget(wrapper)

    def open_field(self, path, summary):
        self.nav.setCurrentRow(0)
        self.editor.form.route_error(path, summary or "")

    def open_sample(self, bundle, index, run_id=None):
        self.nav.setCurrentRow(self.pages.indexOf(self.model))
        self.model.open(bundle, index, run_id=run_id)

    def dismiss_for_shutdown(self):
        self.dismissed_for_shutdown = self.isVisible()
        self.hide()

    def finish_close(self):
        self.close()
        app = QApplication.instance()
        if (
            self.dismissed_for_shutdown
            and app.quitOnLastWindowClosed()
            and not any(
                widget.isVisible()
                and widget.testAttribute(Qt.WidgetAttribute.WA_QuitOnClose)
                for widget in app.topLevelWidgets()
            )
        ):
            app.quit()

    def closeEvent(self, event):
        if self.hub.active:
            event.ignore()
            if not self.hub.closing:
                self.centralWidget().setEnabled(False)
                self.statusBar().showMessage(tr("closing"))
                self.close_timer.start(self.CLOSE_TIMEOUT_MS)
                self.hub.shutdown()
            return
        self.close_timer.stop()
        self.hub.closing = True
        super().closeEvent(event)
