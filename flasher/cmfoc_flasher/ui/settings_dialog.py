"""Settings dialog for CMFOC Firmware Flasher."""

from __future__ import annotations

import shutil
from pathlib import Path
from typing import Optional

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QComboBox,
    QDialog,
    QFileDialog,
    QFormLayout,
    QFrame,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMessageBox,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from ..core.config import (
    CACHE_DIR,
    AppSettings,
    discover_openocd,
    resolve_effective_token,
    resolve_target_cfg,
)


class SettingsDialog(QDialog):
    """Modal dialog for GitHub, OpenOCD/DAPLink, and cache configuration."""

    def __init__(self, settings: AppSettings, parent: Optional[QWidget] = None):
        super().__init__(parent)
        self.settings = settings
        self.setWindowTitle("CMFOC Flasher — 系统与烧录设置")
        self.setMinimumWidth(580)
        self.setModal(True)

        root = QVBoxLayout(self)
        root.setContentsMargins(20, 18, 20, 18)
        root.setSpacing(14)

        # Section 1: GitHub
        gh_card = QFrame()
        gh_card.setObjectName("GlassCard")
        gh_lay = QVBoxLayout(gh_card)
        gh_lay.setContentsMargins(16, 14, 16, 14)
        gh_lay.setSpacing(10)

        gh_title = QLabel("GitHub 固件源与网络设置")
        gh_title.setObjectName("SectionTitle")
        gh_lay.addWidget(gh_title)

        gh_form = QFormLayout()
        gh_form.setSpacing(9)
        gh_form.setLabelAlignment(Qt.AlignRight | Qt.AlignVCenter)

        self.prog_repo_edit = QLineEdit(settings.prog_repo)
        self.prog_repo_edit.setPlaceholderText("a233a2/CMFOC_Prog")

        self.xcp_repo_edit = QLineEdit(settings.xcp_repo)
        self.xcp_repo_edit.setPlaceholderText("a233a2/CMFOC_XCP_Simulink")

        _, token_src = resolve_effective_token(settings)
        self.token_edit = QLineEdit(settings.github_token)
        self.token_edit.setEchoMode(QLineEdit.Password)
        self.token_edit.setPlaceholderText(f"留空自动使用：{token_src}（私有库或防限流可填入 ghp_...）")

        proxy_row = QHBoxLayout()
        proxy_row.setSpacing(8)
        self.proxy_edit = QLineEdit(settings.github_proxy)
        self.proxy_edit.setPlaceholderText("可选下载加速前缀，如 https://ghfast.top/（留空直连）")
        btn_ghfast = QPushButton("ghfast")
        btn_ghfast.setObjectName("GhostBtn")
        btn_ghfast.clicked.connect(lambda: self.proxy_edit.setText("https://ghfast.top/"))
        btn_clear_proxy = QPushButton("直连")
        btn_clear_proxy.setObjectName("GhostBtn")
        btn_clear_proxy.clicked.connect(lambda: self.proxy_edit.setText(""))
        proxy_row.addWidget(self.proxy_edit, 1)
        proxy_row.addWidget(btn_ghfast)
        proxy_row.addWidget(btn_clear_proxy)

        gh_form.addRow("原始固件仓库:", self.prog_repo_edit)
        gh_form.addRow("XCP 固件仓库:", self.xcp_repo_edit)
        gh_form.addRow("GitHub Token:", self.token_edit)
        gh_form.addRow("下载镜像加速:", proxy_row)
        gh_lay.addLayout(gh_form)
        root.addWidget(gh_card)

        # Section 2: DAPLink / OpenOCD
        ocd_card = QFrame()
        ocd_card.setObjectName("GlassCard")
        ocd_lay = QVBoxLayout(ocd_card)
        ocd_lay.setContentsMargins(16, 14, 16, 14)
        ocd_lay.setSpacing(10)

        ocd_title = QLabel("DAPLink (CMSIS-DAP) 与 OpenOCD 烧录引擎")
        ocd_title.setObjectName("SectionTitle")
        ocd_lay.addWidget(ocd_title)

        ocd_form = QFormLayout()
        ocd_form.setSpacing(9)
        ocd_form.setLabelAlignment(Qt.AlignRight | Qt.AlignVCenter)

        detected_exe, _ = discover_openocd(settings.openocd_path)
        ocd_row = QHBoxLayout()
        ocd_row.setSpacing(8)
        self.ocd_edit = QLineEdit(settings.openocd_path)
        self.ocd_edit.setPlaceholderText(
            f"自动检测：{detected_exe}" if detected_exe else "未检测到 OpenOCD，请手动选择 openocd.exe"
        )
        btn_browse_ocd = QPushButton("浏览...")
        btn_browse_ocd.clicked.connect(self._browse_openocd)
        ocd_row.addWidget(self.ocd_edit, 1)
        ocd_row.addWidget(btn_browse_ocd)

        detected_cfg = resolve_target_cfg(settings.target_cfg_path)
        cfg_lbl = QLabel(str(detected_cfg) if detected_cfg else "未找到 gd32f527rm.cfg")
        cfg_lbl.setObjectName("MonoLabel")
        cfg_lbl.setWordWrap(True)

        self.speed_combo = QComboBox()
        for khz in (500, 1000, 2000, 4000):
            self.speed_combo.addItem(f"{khz} kHz" + (" (稳健推荐)" if khz == 500 else ""), khz)
        idx = self.speed_combo.findData(settings.swd_speed_khz)
        self.speed_combo.setCurrentIndex(idx if idx >= 0 else 0)

        self.reset_combo = QComboBox()
        self.reset_combo.addItem("SRST 硬件复位下连接 (推荐)", "srst_under_reset")
        self.reset_combo.addItem("SYSRESETREQ 软复位 (未接 NRST 时使用)", "sysresetreq")
        r_idx = self.reset_combo.findData(settings.reset_mode)
        self.reset_combo.setCurrentIndex(r_idx if r_idx >= 0 else 0)

        ocd_form.addRow("OpenOCD 路径:", ocd_row)
        ocd_form.addRow("目标芯片配置:", cfg_lbl)
        ocd_form.addRow("SWD 时钟速率:", self.speed_combo)
        ocd_form.addRow("复位连接模式:", self.reset_combo)
        ocd_lay.addLayout(ocd_form)
        root.addWidget(ocd_card)

        # Section 3: Cache
        cache_card = QFrame()
        cache_card.setObjectName("SubCard")
        cache_row = QHBoxLayout(cache_card)
        cache_row.setContentsMargins(14, 10, 14, 10)
        self.cache_lbl = QLabel(self._cache_summary())
        self.cache_lbl.setObjectName("MutedLabel")
        btn_clear_cache = QPushButton("清理固件缓存")
        btn_clear_cache.setObjectName("DangerBtn")
        btn_clear_cache.clicked.connect(self._clear_cache)
        cache_row.addWidget(self.cache_lbl, 1)
        cache_row.addWidget(btn_clear_cache)
        root.addWidget(cache_card)

        # Dialog actions
        btn_row = QHBoxLayout()
        btn_row.addStretch()
        cancel_btn = QPushButton("取消")
        cancel_btn.clicked.connect(self.reject)
        save_btn = QPushButton("保存设置")
        save_btn.setObjectName("PrimaryFlashBtn")
        save_btn.setMinimumWidth(130)
        save_btn.clicked.connect(self._save)
        btn_row.addWidget(cancel_btn)
        btn_row.addWidget(save_btn)
        root.addLayout(btn_row)

    def _browse_openocd(self) -> None:
        path, _ = QFileDialog.getOpenFileName(
            self,
            "选择 OpenOCD 可执行文件",
            str(Path.home()),
            "Executable (openocd.exe *.exe);;All Files (*)",
        )
        if path:
            self.ocd_edit.setText(path)

    def _cache_summary(self) -> str:
        if not CACHE_DIR.is_dir():
            return "本地离线缓存：0 MB"
        total = sum(p.stat().st_size for p in CACHE_DIR.rglob("*") if p.is_file())
        count = sum(1 for p in CACHE_DIR.rglob("*") if p.is_file() and p.suffix.lower() in (".hex", ".bin", ".elf"))
        return f"本地离线缓存：{count} 个固件文件 · 共 {total / (1024 * 1024):.2f} MB（{CACHE_DIR}）"

    def _clear_cache(self) -> None:
        ans = QMessageBox.question(
            self,
            "清理缓存",
            "确定要清空本地已下载的固件与 Release 元数据缓存吗？",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No,
        )
        if ans == QMessageBox.Yes and CACHE_DIR.is_dir():
            shutil.rmtree(CACHE_DIR, ignore_errors=True)
            CACHE_DIR.mkdir(parents=True, exist_ok=True)
            self.cache_lbl.setText(self._cache_summary())

    def _save(self) -> None:
        self.settings.prog_repo = self.prog_repo_edit.text().strip() or "a233a2/CMFOC_Prog"
        self.settings.xcp_repo = self.xcp_repo_edit.text().strip() or "a233a2/CMFOC_XCP_Simulink"
        self.settings.github_token = self.token_edit.text().strip()
        self.settings.github_proxy = self.proxy_edit.text().strip()
        self.settings.openocd_path = self.ocd_edit.text().strip()
        self.settings.swd_speed_khz = int(self.speed_combo.currentData() or 500)
        self.settings.reset_mode = str(self.reset_combo.currentData() or "srst_under_reset")
        self.settings.save()
        self.accept()
