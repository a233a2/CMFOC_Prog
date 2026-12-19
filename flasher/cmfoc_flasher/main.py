"""Application entry point for CMFOC Firmware Flasher."""

from __future__ import annotations

import sys
from pathlib import Path

from PySide6.QtCore import Qt
from PySide6.QtGui import QIcon
from PySide6.QtWidgets import QApplication

from .core.config import APP_NAME, APP_VERSION, BUNDLE_ROOT
from .core.self_updater import cleanup_leftover_backup
from .ui.main_window import MainWindow
from .ui.theme import APP_STYLESHEET


def main() -> int:
    cleanup_leftover_backup()
    QApplication.setHighDpiScaleFactorRoundingPolicy(
        Qt.HighDpiScaleFactorRoundingPolicy.PassThrough
    )
    app = QApplication(sys.argv)
    app.setApplicationName(APP_NAME)
    app.setApplicationVersion(APP_VERSION)
    app.setStyleSheet(APP_STYLESHEET)

    for icon_path in (
        BUNDLE_ROOT / "ui" / "cmfoc_icon.svg",
        Path(__file__).resolve().parent / "ui" / "cmfoc_icon.svg",
    ):
        if icon_path.is_file():
            app.setWindowIcon(QIcon(str(icon_path)))
            break

    smoke = "--smoke-test" in sys.argv
    win = MainWindow(auto_check_updates=not smoke, auto_fetch=not smoke)
    if smoke:
        win.show()
        app.processEvents()
        win.close()
        return 0
    win.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
