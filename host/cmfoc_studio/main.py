"""Entry point for CMFOC Studio desktop application."""

from __future__ import annotations

import sys

from PySide6.QtGui import QSurfaceFormat
from PySide6.QtWidgets import QApplication

from .ui.main_window import MainWindow
from .ui.theme import STYLESHEET
from .updater import cleanup_leftover_backup


def _configure_gpu_surface() -> None:
    """Request hardware OpenGL + 4x MSAA + VSync for silky 60 FPS GPU widgets."""
    try:
        fmt = QSurfaceFormat()
        fmt.setRenderableType(QSurfaceFormat.RenderableType.OpenGL)
        fmt.setSamples(4)
        fmt.setSwapBehavior(QSurfaceFormat.SwapBehavior.DoubleBuffer)
        fmt.setSwapInterval(1)
        QSurfaceFormat.setDefaultFormat(fmt)
    except Exception:
        pass


def main() -> int:
    cleanup_leftover_backup()
    _configure_gpu_surface()
    app = QApplication(sys.argv)
    app.setApplicationName("CMFOC Studio")
    app.setStyleSheet(STYLESHEET)
    smoke = "--smoke-test" in sys.argv
    win = MainWindow(auto_check_updates=not smoke)
    if smoke:
        win.show()
        for i in range(win._tabs.count()):
            win._tabs.setCurrentIndex(i)
            app.processEvents()
        win.close()
        return 0
    win.show()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
