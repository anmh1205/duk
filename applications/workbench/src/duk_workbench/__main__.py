"""Launch the Qt workbench from the repository root."""

import sys

from PySide6.QtCore import QLocale
from PySide6.QtWidgets import QApplication

from .i18n import VI
from .window import MainWindow


def main():
    QLocale.setDefault(VI)
    app = QApplication(sys.argv)
    window = MainWindow()
    window.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
