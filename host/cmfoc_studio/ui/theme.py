"""Obsidian Lab precision-instrument theme for CMFOC Studio."""

M1_CYAN = "#22D3EE"
M1_CYAN_DIM = "#67E8F9"
M1_BLUE = "#38BDF8"

M2_AMBER = "#F59E0B"
M2_AMBER_DIM = "#FCD34D"
M2_ORANGE = "#FB923C"

OK_GREEN = "#10B981"
WARN_YELLOW = "#F59E0B"
FAULT_RED = "#EF4444"
BG_BASE = "#0B0F17"
BG_CARD = "#121826"
BG_INPUT = "#171F30"
BORDER = "#263147"
TEXT_MAIN = "#E2E8F0"
TEXT_MUTED = "#94A3B8"

STYLESHEET = f"""
QMainWindow, QWidget {{
    background-color: {BG_BASE};
    color: {TEXT_MAIN};
    font-family: "Segoe UI", "Microsoft YaHei UI", sans-serif;
    font-size: 13px;
}}

QLabel, QCheckBox {{
    background-color: transparent;
}}

QFrame#HudBar {{
    background-color: #0F1522;
    border-bottom: 1px solid {BORDER};
}}

QFrame.Card {{
    background-color: {BG_CARD};
    border: 1px solid {BORDER};
    border-radius: 10px;
}}

QFrame.CardM1 {{
    background-color: {BG_CARD};
    border: 1px solid #1E4E5F;
    border-top: 3px solid {M1_CYAN};
    border-radius: 10px;
}}

QFrame.CardM2 {{
    background-color: {BG_CARD};
    border: 1px solid #5F4217;
    border-top: 3px solid {M2_AMBER};
    border-radius: 10px;
}}

QLabel#BrandTitle {{
    font-size: 17px;
    font-weight: 700;
    color: #F8FAFC;
    letter-spacing: 0.5px;
}}

QLabel.SectionTitle {{
    font-size: 14px;
    font-weight: 700;
    color: #F1F5F9;
}}

QLabel.Muted {{
    color: {TEXT_MUTED};
    font-size: 12px;
}}

QLabel.MonoValue {{
    font-family: "Cascadia Mono", "Consolas", monospace;
    font-size: 14px;
    font-weight: 600;
    color: #F8FAFC;
}}

QLabel.Pill {{
    background-color: #192235;
    border: 1px solid {BORDER};
    border-radius: 11px;
    padding: 3px 10px;
    font-family: "Cascadia Mono", "Consolas", monospace;
    font-size: 12px;
    color: #CBD5E1;
}}

QLabel.PillOk {{
    background-color: #0C2D24;
    border: 1px solid #10B981;
    border-radius: 11px;
    padding: 3px 10px;
    font-family: "Cascadia Mono", "Consolas", monospace;
    font-size: 12px;
    color: #34D399;
}}

QLabel.PillWarn {{
    background-color: #33220A;
    border: 1px solid #F59E0B;
    border-radius: 11px;
    padding: 3px 10px;
    font-family: "Cascadia Mono", "Consolas", monospace;
    font-size: 12px;
    color: #FBBF24;
}}

QLabel.PillFault {{
    background-color: #3A1216;
    border: 1px solid #EF4444;
    border-radius: 11px;
    padding: 3px 10px;
    font-family: "Cascadia Mono", "Consolas", monospace;
    font-size: 12px;
    font-weight: 700;
    color: #FCA5A5;
}}

QLabel.PillHw30 {{
    background-color: #0B2538;
    border: 1px solid #38BDF8;
    border-radius: 11px;
    padding: 3px 11px;
    font-family: "Cascadia Mono", "Consolas", monospace;
    font-size: 12px;
    font-weight: 700;
    color: #7DD3FC;
}}

QLabel.PillHw31 {{
    background-color: #0A2E25;
    border: 1px solid #10B981;
    border-radius: 11px;
    padding: 3px 11px;
    font-family: "Cascadia Mono", "Consolas", monospace;
    font-size: 12px;
    font-weight: 700;
    color: #34D399;
}}

QTabWidget::pane {{
    border: none;
    background-color: {BG_BASE};
}}

QTabBar::tab {{
    background-color: #0F1522;
    color: {TEXT_MUTED};
    border: 1px solid transparent;
    border-bottom: 2px solid transparent;
    padding: 9px 18px;
    margin-right: 4px;
    font-weight: 600;
}}

QTabBar::tab:selected {{
    color: #F8FAFC;
    background-color: {BG_CARD};
    border-bottom: 2px solid {M1_CYAN};
    border-top-left-radius: 6px;
    border-top-right-radius: 6px;
}}

QTabBar::tab:hover:!selected {{
    color: #CBD5E1;
    background-color: #141C2B;
}}

QPushButton {{
    background-color: #1D283E;
    color: #E2E8F0;
    border: 1px solid #33425E;
    border-radius: 6px;
    padding: 6px 13px;
    font-weight: 600;
}}

QPushButton:hover {{
    background-color: #263552;
    border-color: #475D85;
}}

QPushButton:pressed {{
    background-color: #162033;
}}

QPushButton:disabled {{
    background-color: #131926;
    color: #475569;
    border-color: #1E293B;
}}

QPushButton#PrimaryBtn {{
    background-color: #0E7490;
    border: 1px solid #22D3EE;
    color: #FFFFFF;
}}
QPushButton#PrimaryBtn:hover {{
    background-color: #0891B2;
}}

QPushButton#SuccessBtn {{
    background-color: #065F46;
    border: 1px solid #10B981;
    color: #ECFDF5;
}}
QPushButton#SuccessBtn:hover {{
    background-color: #047857;
}}

QPushButton#WarnBtn {{
    background-color: #78350F;
    border: 1px solid #F59E0B;
    color: #FFFBEB;
}}
QPushButton#WarnBtn:hover {{
    background-color: #92400E;
}}

QPushButton#EStopBtn {{
    background-color: #B91C1C;
    border: 2px solid #F87171;
    border-radius: 7px;
    color: #FFFFFF;
    font-size: 13px;
    font-weight: 800;
    padding: 7px 18px;
}}
QPushButton#EStopBtn:hover {{
    background-color: #DC2626;
}}
QPushButton#EStopBtn:pressed {{
    background-color: #991B1B;
}}

QPushButton#HpBtnOff {{
    background-color: #192235;
    border: 1px solid #475569;
    border-radius: 7px;
    color: #CBD5E1;
    font-size: 12px;
    font-weight: 700;
    padding: 5px 12px;
}}
QPushButton#HpBtnOff:hover {{
    background-color: #2B2112;
    border-color: #F59E0B;
    color: #FCD34D;
}}

QPushButton#HpBtnOn {{
    background-color: #7C2D12;
    border: 2px solid #FB923C;
    border-radius: 7px;
    color: #FFF7ED;
    font-size: 12px;
    font-weight: 800;
    padding: 5px 12px;
}}
QPushButton#HpBtnOn:hover {{
    background-color: #9A3412;
    border-color: #FDBA74;
}}

QPushButton#VerPillBtn {{
    background-color: #142238;
    border: 1px solid #2E4B70;
    border-radius: 12px;
    padding: 4px 11px;
    font-family: "Segoe UI", "Microsoft YaHei UI", sans-serif;
    font-size: 12px;
    font-weight: 600;
    color: #7DD3FC;
}}
QPushButton#VerPillBtn:hover {{
    background-color: #1B3354;
    border-color: {M1_CYAN};
    color: #F0F9FF;
}}

QPushButton#VerPillUpdate {{
    background-color: #0C2D24;
    border: 1px solid {OK_GREEN};
    border-radius: 12px;
    padding: 4px 11px;
    font-family: "Segoe UI", "Microsoft YaHei UI", sans-serif;
    font-size: 12px;
    font-weight: 700;
    color: #34D399;
}}
QPushButton#VerPillUpdate:hover {{
    background-color: #065F46;
    border-color: #34D399;
    color: #ECFDF5;
}}

QFrame#UpdateBannerStudio {{
    background-color: #0B2538;
    border-bottom: 1px solid #22D3EE;
}}
QFrame#UpdateBannerFw {{
    background-color: #33220A;
    border-bottom: 1px solid #F59E0B;
}}

QProgressBar {{
    background-color: #0E1525;
    border: 1px solid {BORDER};
    border-radius: 6px;
    text-align: center;
    color: #F8FAFC;
    font-family: "Cascadia Mono", "Consolas", monospace;
    font-size: 12px;
    min-height: 20px;
}}
QProgressBar::chunk {{
    background-color: #0891B2;
    border-radius: 5px;
}}

QLabel.PillHpOn {{
    background-color: #431407;
    border: 1px solid #FB923C;
    border-radius: 11px;
    padding: 3px 10px;
    font-family: "Cascadia Mono", "Consolas", monospace;
    font-size: 12px;
    font-weight: 700;
    color: #FDBA74;
}}

QPushButton.PresetBtn {{
    background-color: #161F31;
    border: 1px solid #293650;
    padding: 4px 10px;
    font-size: 12px;
    border-radius: 5px;
}}
QPushButton.PresetBtn:checked {{
    background-color: #164E63;
    border-color: {M1_CYAN};
    color: #ECFEFF;
}}

QComboBox, QSpinBox, QDoubleSpinBox, QLineEdit {{
    background-color: {BG_INPUT};
    color: #F8FAFC;
    border: 1px solid #30405C;
    border-radius: 6px;
    padding: 5px 8px;
    font-family: "Cascadia Mono", "Consolas", monospace;
}}

QComboBox:focus, QSpinBox:focus, QDoubleSpinBox:focus, QLineEdit:focus {{
    border-color: {M1_CYAN};
}}

QComboBox QAbstractItemView {{
    background-color: #131B2C;
    color: #F8FAFC;
    selection-background-color: #164E63;
    border: 1px solid #33425E;
}}

QSlider::groove:horizontal {{
    height: 6px;
    background: #1E293B;
    border-radius: 3px;
}}
QSlider::handle:horizontal {{
    background: {M1_CYAN};
    width: 14px;
    height: 14px;
    margin: -4px 0;
    border-radius: 7px;
}}

QPlainTextEdit, QTextEdit {{
    background-color: #080C13;
    color: #CBD5E1;
    border: 1px solid {BORDER};
    border-radius: 8px;
    font-family: "Cascadia Mono", "Consolas", monospace;
    font-size: 12px;
}}

QTableWidget {{
    background-color: #090D16;
    alternate-background-color: #0F1524;
    gridline-color: #1E293B;
    border: 1px solid {BORDER};
    border-radius: 8px;
    font-family: "Cascadia Mono", "Consolas", monospace;
    font-size: 12px;
}}
QHeaderView::section {{
    background-color: #141C2E;
    color: #94A3B8;
    border: none;
    border-bottom: 1px solid {BORDER};
    padding: 5px 8px;
    font-weight: 700;
}}

QCheckBox {{
    spacing: 6px;
    color: #CBD5E1;
}}
QCheckBox::indicator {{
    width: 15px;
    height: 15px;
    border-radius: 4px;
    border: 1px solid #475569;
    background-color: #111827;
}}
QCheckBox::indicator:checked {{
    background-color: #0891B2;
    border-color: {M1_CYAN};
}}

QScrollArea {{
    border: none;
    background: transparent;
}}
QScrollBar:vertical {{
    background: #0D1320;
    width: 9px;
    border-radius: 4px;
}}
QScrollBar::handle:vertical {{
    background: #2C3A54;
    min-height: 24px;
    border-radius: 4px;
}}
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {{
    height: 0px;
}}
"""
