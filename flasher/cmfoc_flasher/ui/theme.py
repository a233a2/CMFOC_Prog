"""Luminous Sapphire-Obsidian design system for CMFOC Firmware Flasher."""

APP_STYLESHEET = """
QMainWindow, QDialog {
    background-color: #071121;
    color: #f1f5f9;
    font-family: "Microsoft YaHei UI", "Segoe UI", "Inter", sans-serif;
    font-size: 13px;
}

QWidget {
    color: #e2e8f0;
    font-family: "Microsoft YaHei UI", "Segoe UI", "Inter", sans-serif;
}

/* Glass Cards */
QFrame#GlassCard {
    background-color: rgba(13, 27, 50, 0.86);
    border: 1px solid rgba(148, 184, 224, 0.16);
    border-radius: 16px;
}

QFrame#SubCard {
    background-color: rgba(9, 20, 38, 0.78);
    border: 1px solid rgba(148, 184, 224, 0.12);
    border-radius: 12px;
}

/* Typography */
QLabel#SectionTitle {
    color: #f8fafc;
    font-size: 14px;
    font-weight: 700;
    letter-spacing: 0.4px;
}

QLabel#MutedLabel {
    color: #8aa2c0;
    font-size: 12px;
}

QLabel#MonoLabel {
    color: #cbd5e1;
    font-family: "JetBrains Mono", "Cascadia Mono", "Consolas", monospace;
    font-size: 12px;
}

/* Badges */
QLabel#BadgeCyan {
    background-color: rgba(56, 189, 248, 0.15);
    color: #7dd3fc;
    border: 1px solid rgba(56, 189, 248, 0.35);
    border-radius: 9px;
    padding: 2px 9px;
    font-size: 11px;
    font-weight: 700;
}

QLabel#BadgeEmerald {
    background-color: rgba(52, 211, 153, 0.15);
    color: #6ee7b7;
    border: 1px solid rgba(52, 211, 153, 0.35);
    border-radius: 9px;
    padding: 2px 9px;
    font-size: 11px;
    font-weight: 700;
}

QLabel#BadgeAmber {
    background-color: rgba(245, 158, 11, 0.16);
    color: #fcd34d;
    border: 1px solid rgba(245, 158, 11, 0.38);
    border-radius: 9px;
    padding: 2px 9px;
    font-size: 11px;
    font-weight: 700;
}

QLabel#BadgeMuted {
    background-color: rgba(148, 163, 184, 0.14);
    color: #94a3b8;
    border: 1px solid rgba(148, 163, 184, 0.25);
    border-radius: 9px;
    padding: 2px 9px;
    font-size: 11px;
    font-weight: 600;
}

/* Buttons */
QPushButton {
    background-color: rgba(22, 42, 74, 0.85);
    color: #e2e8f0;
    border: 1px solid rgba(148, 184, 224, 0.22);
    border-radius: 10px;
    padding: 8px 14px;
    font-weight: 600;
}

QPushButton:hover {
    background-color: rgba(30, 58, 98, 0.95);
    border-color: rgba(56, 189, 248, 0.5);
    color: #ffffff;
}

QPushButton:pressed {
    background-color: rgba(16, 34, 62, 1.0);
}

QPushButton:disabled {
    background-color: rgba(15, 28, 50, 0.45);
    color: #546982;
    border-color: rgba(148, 184, 224, 0.08);
}

QPushButton#PrimaryFlashBtn {
    background: qlineargradient(x1:0, y1:0, x2:1, y2:0,
        stop:0 #0284c7, stop:0.5 #0ea5e9, stop:1 #22d3ee);
    color: #031525;
    border: 1px solid rgba(125, 211, 252, 0.6);
    border-radius: 12px;
    padding: 12px 20px;
    font-size: 14px;
    font-weight: 800;
}

QPushButton#PrimaryFlashBtn:hover {
    background: qlineargradient(x1:0, y1:0, x2:1, y2:0,
        stop:0 #0ea5e9, stop:0.5 #38bdf8, stop:1 #67e8f9);
}

QPushButton#PrimaryFlashBtn:disabled {
    background: rgba(30, 50, 78, 0.6);
    color: #64748b;
    border-color: rgba(148, 184, 224, 0.12);
}

QPushButton#AutoLatestBtn {
    background: qlineargradient(x1:0, y1:0, x2:1, y2:0,
        stop:0 #059669, stop:0.5 #10b981, stop:1 #34d399);
    color: #022017;
    border: 1px solid rgba(110, 231, 183, 0.55);
    border-radius: 12px;
    padding: 11px 18px;
    font-size: 13.5px;
    font-weight: 800;
}

QPushButton#AutoLatestBtn:hover {
    background: qlineargradient(x1:0, y1:0, x2:1, y2:0,
        stop:0 #10b981, stop:0.5 #34d399, stop:1 #6ee7b7);
}

QPushButton#AutoLatestBtn:disabled {
    background: rgba(20, 48, 44, 0.45);
    color: #54726a;
    border-color: rgba(52, 211, 153, 0.12);
}

QPushButton#DangerBtn {
    background-color: rgba(190, 18, 60, 0.22);
    color: #fda4af;
    border: 1px solid rgba(251, 113, 133, 0.42);
    border-radius: 10px;
    padding: 8px 14px;
    font-weight: 700;
}

QPushButton#DangerBtn:hover {
    background-color: rgba(225, 29, 72, 0.36);
    color: #fff1f2;
}

QPushButton#GhostBtn {
    background-color: transparent;
    color: #94a3b8;
    border: 1px solid rgba(148, 184, 224, 0.16);
    border-radius: 8px;
    padding: 5px 11px;
    font-size: 12px;
}

QPushButton#GhostBtn:hover {
    background-color: rgba(56, 189, 248, 0.1);
    color: #f8fafc;
    border-color: rgba(56, 189, 248, 0.4);
}

QPushButton#VerUpdateBtn {
    background-color: rgba(56, 189, 248, 0.14);
    color: #7dd3fc;
    border: 1px solid rgba(56, 189, 248, 0.38);
    border-radius: 10px;
    padding: 3px 10px;
    font-size: 11.5px;
    font-weight: 700;
}
QPushButton#VerUpdateBtn:hover {
    background-color: rgba(56, 189, 248, 0.26);
    border-color: #38bdf8;
    color: #f0f9ff;
}

QPushButton#VerUpdateAvailBtn {
    background-color: rgba(16, 185, 129, 0.22);
    color: #6ee7b7;
    border: 1px solid rgba(52, 211, 153, 0.65);
    border-radius: 10px;
    padding: 3px 10px;
    font-size: 11.5px;
    font-weight: 800;
}
QPushButton#VerUpdateAvailBtn:hover {
    background-color: rgba(16, 185, 129, 0.34);
    border-color: #34d399;
    color: #ecfdf5;
}

QFrame#UpdateBanner {
    background-color: rgba(6, 78, 59, 0.85);
    border-bottom: 1px solid rgba(52, 211, 153, 0.55);
}

QProgressBar {
    background-color: rgba(7, 17, 33, 0.9);
    border: 1px solid rgba(148, 184, 224, 0.22);
    border-radius: 7px;
    text-align: center;
    color: #f8fafc;
    font-family: "JetBrains Mono", "Cascadia Mono", "Consolas", monospace;
    font-size: 12px;
    min-height: 22px;
}
QProgressBar::chunk {
    background-color: #0ea5e9;
    border-radius: 6px;
}

/* Inputs & ComboBoxes */
QLineEdit, QComboBox, QSpinBox {
    background-color: rgba(7, 17, 33, 0.9);
    color: #f1f5f9;
    border: 1px solid rgba(148, 184, 224, 0.2);
    border-radius: 9px;
    padding: 7px 11px;
    selection-background-color: #0284c7;
}

QLineEdit:focus, QComboBox:focus, QSpinBox:focus {
    border-color: #38bdf8;
}

QComboBox::drop-down {
    border: none;
    width: 26px;
}

QComboBox QAbstractItemView {
    background-color: #0b182e;
    color: #f1f5f9;
    border: 1px solid rgba(56, 189, 248, 0.35);
    selection-background-color: rgba(56, 189, 248, 0.22);
    selection-color: #ffffff;
    outline: none;
    padding: 4px;
}

/* Lists & Text */
QListWidget {
    background-color: rgba(7, 16, 31, 0.72);
    border: 1px solid rgba(148, 184, 224, 0.14);
    border-radius: 12px;
    padding: 5px;
    outline: none;
}

QListWidget::item {
    border-radius: 9px;
    padding: 9px 11px;
    margin: 2px 0px;
    color: #cbd5e1;
    border: 1px solid transparent;
}

QListWidget::item:hover {
    background-color: rgba(30, 58, 98, 0.45);
    border-color: rgba(148, 184, 224, 0.18);
}

QListWidget::item:selected {
    background-color: rgba(56, 189, 248, 0.16);
    border: 1px solid rgba(56, 189, 248, 0.48);
    color: #ffffff;
}

QTextBrowser#ReleaseNotes {
    background-color: rgba(7, 16, 31, 0.72);
    border: 1px solid rgba(148, 184, 224, 0.13);
    border-radius: 11px;
    padding: 10px 12px;
    color: #cbd5e1;
    font-size: 12.5px;
}

QPlainTextEdit#ConsoleLog {
    background-color: #050c18;
    border: 1px solid rgba(148, 184, 224, 0.14);
    border-radius: 12px;
    padding: 8px 10px;
    color: #94a3b8;
    font-family: "JetBrains Mono", "Cascadia Mono", "Consolas", monospace;
    font-size: 11.5px;
}

/* CheckBox */
QCheckBox {
    color: #cbd5e1;
    spacing: 7px;
    font-size: 12.5px;
}

QCheckBox::indicator {
    width: 16px;
    height: 16px;
    border-radius: 5px;
    border: 1px solid rgba(148, 184, 224, 0.35);
    background-color: rgba(7, 17, 33, 0.9);
}

QCheckBox::indicator:checked {
    background-color: #0ea5e9;
    border-color: #38bdf8;
}

/* Scrollbars */
QScrollBar:vertical {
    background: transparent;
    width: 8px;
    margin: 4px 1px;
}
QScrollBar::handle:vertical {
    background: rgba(148, 184, 224, 0.24);
    border-radius: 4px;
    min-height: 28px;
}
QScrollBar::handle:vertical:hover {
    background: rgba(56, 189, 248, 0.5);
}
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {
    height: 0px;
}
QScrollBar:horizontal {
    background: transparent;
    height: 8px;
}
QScrollBar::handle:horizontal {
    background: rgba(148, 184, 224, 0.24);
    border-radius: 4px;
    min-width: 28px;
}
QScrollBar::add-line:horizontal, QScrollBar::sub-line:horizontal {
    width: 0px;
}
"""
