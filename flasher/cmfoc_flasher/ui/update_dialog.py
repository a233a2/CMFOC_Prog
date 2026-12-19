"""GitHub Self-Update Dialog & Workers for CMFOC Firmware Flasher."""

from __future__ import annotations

import threading
import time
from pathlib import Path
from typing import Callable, Optional

from PySide6.QtCore import QThread, QUrl, Signal
from PySide6.QtGui import QDesktopServices
from PySide6.QtWidgets import (
    QDialog,
    QFrame,
    QHBoxLayout,
    QLabel,
    QMessageBox,
    QPlainTextEdit,
    QProgressBar,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from ..core.config import APP_VERSION
from ..core.self_updater import (
    DEFAULT_FLASHER_RELEASES_URL,
    DEFAULT_FLASHER_REPO,
    FlasherReleaseInfo,
    FlasherUpdateCheckResult,
    GitHubFlasherUpdater,
    is_frozen_exe,
)


class FlasherUpdateCheckWorker(QThread):
    finishedOk = Signal(object)  # FlasherUpdateCheckResult
    failed = Signal(str)

    def __init__(
        self,
        repo: str = DEFAULT_FLASHER_REPO,
        current_version: str = APP_VERSION,
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self._repo = repo
        self._current_version = current_version

    def run(self) -> None:
        try:
            updater = GitHubFlasherUpdater(repo=self._repo, current_version=self._current_version)
            res = updater.check_updates()
            self.finishedOk.emit(res)
        except Exception as e:
            self.failed.emit(str(e))


class FlasherUpdateDownloadWorker(QThread):
    progress = Signal(int, int, float)
    finishedOk = Signal(str, str, object)  # file_path, sha256_hex, verified
    failed = Signal(str)

    def __init__(
        self,
        release: FlasherReleaseInfo,
        repo: str = DEFAULT_FLASHER_REPO,
        current_version: str = APP_VERSION,
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self._release = release
        self._repo = repo
        self._current_version = current_version
        self._cancel_event = threading.Event()

    def request_cancel(self) -> None:
        self._cancel_event.set()

    def run(self) -> None:
        t0 = time.monotonic()
        last_emit = 0.0

        def _cb(done: int, total: int) -> None:
            nonlocal last_emit
            now = time.monotonic()
            if done == 0 or done >= total or (now - last_emit) >= 0.08:
                last_emit = now
                elapsed = max(now - t0, 1e-3)
                self.progress.emit(done, total, done / elapsed)

        try:
            updater = GitHubFlasherUpdater(repo=self._repo, current_version=self._current_version)
            dest, sha_hex, verified = updater.download_update(
                self._release,
                progress_cb=_cb,
                cancel_event=self._cancel_event,
            )
            self.finishedOk.emit(str(dest), sha_hex, verified)
        except Exception as e:
            self.failed.emit(str(e))


class FlasherUpdateDialog(QDialog):
    """Modal dialog for checking GitHub Releases and self-updating CMFOC Flasher in-place."""

    def __init__(
        self,
        repo: str = DEFAULT_FLASHER_REPO,
        initial_result: Optional[FlasherUpdateCheckResult] = None,
        on_apply_update: Optional[Callable[[Path], bool]] = None,
        on_result_refreshed: Optional[Callable[[FlasherUpdateCheckResult], None]] = None,
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self._repo = repo.strip() or DEFAULT_FLASHER_REPO
        self._result: Optional[FlasherUpdateCheckResult] = initial_result
        self._on_apply_update = on_apply_update
        self._on_result_refreshed = on_result_refreshed
        self._check_worker: Optional[FlasherUpdateCheckWorker] = None
        self._dl_worker: Optional[FlasherUpdateDownloadWorker] = None

        self.setWindowTitle("检查烧录器更新 · CMFOC Firmware Flasher")
        self.setMinimumWidth(620)
        self.setModal(True)
        self._build_ui()

        if self._result is not None:
            self._render_result(self._result)
        else:
            self._start_check()

    def _build_ui(self) -> None:
        root = QVBoxLayout(self)
        root.setContentsMargins(18, 16, 18, 16)
        root.setSpacing(12)

        card = QFrame()
        card.setObjectName("GlassCard")
        lay = QVBoxLayout(card)
        lay.setContentsMargins(16, 14, 16, 14)
        lay.setSpacing(10)

        hdr = QHBoxLayout()
        title = QLabel("⚡ CMFOC Firmware Flasher 软件升级")
        title.setObjectName("SectionTitle")
        hdr.addWidget(title)
        hdr.addStretch(1)
        self._badge_state = QLabel("待检查")
        self._badge_state.setObjectName("BadgeMuted")
        hdr.addWidget(self._badge_state)
        lay.addLayout(hdr)

        ver_row = QHBoxLayout()
        self._lbl_cur = QLabel(f"当前版本：v{APP_VERSION}")
        self._lbl_cur.setObjectName("MonoLabel")
        self._lbl_latest = QLabel("GitHub 最新：--")
        self._lbl_latest.setObjectName("MonoLabel")
        ver_row.addWidget(self._lbl_cur)
        ver_row.addSpacing(22)
        ver_row.addWidget(self._lbl_latest)
        ver_row.addStretch(1)
        lay.addLayout(ver_row)

        self._lbl_meta = QLabel(f"正在连接 github.com/{self._repo}/releases（匿名公开访问，无需登录或 gh CLI）...")
        self._lbl_meta.setObjectName("MutedLabel")
        self._lbl_meta.setWordWrap(True)
        lay.addWidget(self._lbl_meta)

        self._txt_notes = QPlainTextEdit()
        self._txt_notes.setObjectName("ConsoleLog")
        self._txt_notes.setReadOnly(True)
        self._txt_notes.setMinimumHeight(140)
        self._txt_notes.setMaximumHeight(220)
        self._txt_notes.setPlaceholderText("更新日志将在此显示...")
        lay.addWidget(self._txt_notes)

        self._pbar = QProgressBar()
        self._pbar.setRange(0, 100)
        self._pbar.setValue(0)
        self._pbar.setVisible(False)
        lay.addWidget(self._pbar)

        self._lbl_dl_status = QLabel("")
        self._lbl_dl_status.setObjectName("MutedLabel")
        self._lbl_dl_status.setWordWrap(True)
        self._lbl_dl_status.setVisible(False)
        lay.addWidget(self._lbl_dl_status)

        act_row = QHBoxLayout()
        self._btn_upgrade = QPushButton("⬇ 下载并覆盖重启")
        self._btn_upgrade.setObjectName("AutoLatestBtn")
        self._btn_upgrade.setEnabled(False)
        self._btn_upgrade.clicked.connect(self._on_click_upgrade)
        act_row.addWidget(self._btn_upgrade)

        self._btn_cancel = QPushButton("取消下载")
        self._btn_cancel.setVisible(False)
        self._btn_cancel.clicked.connect(self._on_cancel_download)
        act_row.addWidget(self._btn_cancel)

        act_row.addStretch(1)
        if not is_frozen_exe():
            tip = QLabel("当前为源码模式（打包 .exe 后支持原地覆盖重启）")
            tip.setObjectName("MutedLabel")
            act_row.addWidget(tip)
        lay.addLayout(act_row)

        root.addWidget(card)

        foot = QHBoxLayout()
        lbl_repo = QLabel(f"更新源：github.com/{self._repo}（公开直连）")
        lbl_repo.setObjectName("MutedLabel")
        foot.addWidget(lbl_repo)
        foot.addStretch(1)

        self._btn_recheck = QPushButton("重新检查")
        self._btn_recheck.clicked.connect(self._start_check)
        foot.addWidget(self._btn_recheck)

        btn_web = QPushButton("GitHub Releases ↗")
        btn_web.clicked.connect(self._on_open_releases)
        foot.addWidget(btn_web)

        btn_close = QPushButton("关闭")
        btn_close.clicked.connect(self.reject)
        foot.addWidget(btn_close)
        root.addLayout(foot)

    @staticmethod
    def _set_badge(lbl: QLabel, text: str, obj_name: str) -> None:
        lbl.setText(text)
        if lbl.objectName() != obj_name:
            lbl.setObjectName(obj_name)
            lbl.style().unpolish(lbl)
            lbl.style().polish(lbl)

    def _start_check(self) -> None:
        if self._check_worker is not None and self._check_worker.isRunning():
            return
        self._btn_recheck.setEnabled(False)
        self._btn_upgrade.setEnabled(False)
        self._set_badge(self._badge_state, "检查中...", "BadgeCyan")
        self._lbl_meta.setText(f"正在查询 github.com/{self._repo}/releases ...")

        self._check_worker = FlasherUpdateCheckWorker(repo=self._repo, parent=self)
        self._check_worker.finishedOk.connect(self._on_check_ok)
        self._check_worker.failed.connect(self._on_check_err)
        self._check_worker.start()

    def _on_check_ok(self, res: FlasherUpdateCheckResult) -> None:
        self._btn_recheck.setEnabled(True)
        self._result = res
        if self._on_result_refreshed:
            self._on_result_refreshed(res)
        self._render_result(res)

    def _on_check_err(self, err: str) -> None:
        self._btn_recheck.setEnabled(True)
        self._set_badge(self._badge_state, "检查失败", "BadgeAmber")
        self._lbl_meta.setText(err)
        self._txt_notes.setPlainText(err)

    def _render_result(self, res: FlasherUpdateCheckResult) -> None:
        rel = res.latest_release
        if rel is None:
            self._lbl_latest.setText("GitHub 最新：暂无 Flasher .exe")
            self._set_badge(self._badge_state, "未找到安装包", "BadgeAmber")
            self._lbl_meta.setText(
                f"已连接仓库 {res.repo}（检查时间 {res.checked_at}），未找到 CMFOC_Flasher*.exe 附件。"
            )
            self._txt_notes.setPlainText("请在 GitHub Releases 发布包含 CMFOC_Flasher_vX.Y.Z.exe 的正式版本。")
            self._btn_upgrade.setEnabled(False)
            return

        self._lbl_latest.setText(f"GitHub 最新：v{rel.version} ({rel.tag_name})")
        sha_note = "含 SHA256 校验" if (rel.sha256_asset or rel.body_sha256) else "无独立 SHA256 文件"
        self._lbl_meta.setText(
            f"发布标题：{rel.name}  ·  发布时间：{rel.published_short}  ·  "
            f"文件：{rel.asset.name} ({rel.asset.size_human}，{sha_note})"
        )
        self._txt_notes.setPlainText(rel.body.strip() or "(该版本未填写更新说明)")

        if res.update_available:
            self._set_badge(self._badge_state, f"发现新版本 v{rel.version}", "BadgeEmerald")
            if is_frozen_exe():
                self._btn_upgrade.setText(f"⬇ 下载 v{rel.version} 并覆盖重启")
            else:
                self._btn_upgrade.setText(f"🌐 打开 v{rel.version} 发布页")
            self._btn_upgrade.setEnabled(True)
        else:
            self._set_badge(self._badge_state, "已是最新版本", "BadgeEmerald")
            if is_frozen_exe():
                self._btn_upgrade.setText("重新下载并覆盖当前版本")
                self._btn_upgrade.setEnabled(True)
            else:
                self._btn_upgrade.setText("已是最新版本")
                self._btn_upgrade.setEnabled(False)

    def _on_click_upgrade(self) -> None:
        if self._result is None or self._result.latest_release is None:
            return
        rel = self._result.latest_release
        if not is_frozen_exe():
            QDesktopServices.openUrl(QUrl(rel.html_url or DEFAULT_FLASHER_RELEASES_URL))
            return

        if not self._result.update_available:
            ans = QMessageBox.question(
                self,
                "确认重新覆盖安装",
                f"当前已经是最新版本 v{APP_VERSION}。\n是否仍要重新下载 v{rel.version} 并覆盖当前 exe 重启？",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No,
            )
            if ans != QMessageBox.StandardButton.Yes:
                return

        self._btn_upgrade.setEnabled(False)
        self._btn_recheck.setEnabled(False)
        self._btn_cancel.setVisible(True)
        self._btn_cancel.setEnabled(True)
        self._pbar.setVisible(True)
        self._pbar.setRange(0, 100)
        self._pbar.setValue(0)
        self._lbl_dl_status.setVisible(True)
        self._lbl_dl_status.setText("正在连接 GitHub 下载烧录器更新包...")

        self._dl_worker = FlasherUpdateDownloadWorker(rel, repo=self._repo, parent=self)
        self._dl_worker.progress.connect(self._on_dl_progress)
        self._dl_worker.finishedOk.connect(self._on_dl_finished)
        self._dl_worker.failed.connect(self._on_dl_failed)
        self._dl_worker.start()

    def _on_cancel_download(self) -> None:
        if self._dl_worker is not None and self._dl_worker.isRunning():
            self._dl_worker.request_cancel()
            self._btn_cancel.setEnabled(False)
            self._lbl_dl_status.setText("正在取消下载...")

    def _on_dl_progress(self, done: int, total: int, speed_bps: float) -> None:
        speed_mb = speed_bps / (1024.0 * 1024.0)
        done_mb = done / (1024.0 * 1024.0)
        if total > 0:
            pct = max(0, min(100, int(done * 100 / total)))
            total_mb = total / (1024.0 * 1024.0)
            self._pbar.setRange(0, 100)
            self._pbar.setValue(pct)
            self._lbl_dl_status.setText(f"正在下载：{done_mb:.2f} MB / {total_mb:.2f} MB  ({speed_mb:.2f} MB/s)")
        else:
            self._pbar.setRange(0, 0)
            self._lbl_dl_status.setText(f"正在下载：{done_mb:.2f} MB  ({speed_mb:.2f} MB/s)")

    def _on_dl_finished(self, file_path: str, sha_hex: str, verified: object) -> None:
        self._btn_cancel.setVisible(False)
        self._pbar.setRange(0, 100)
        self._pbar.setValue(100)
        sha_desc = "SHA256 校验通过" if verified is True else f"SHA256: {sha_hex[:12]}..."
        self._lbl_dl_status.setText(f"下载完成（{sha_desc}），准备覆盖原程序并自动重启...")

        if self._on_apply_update is not None:
            if self._on_apply_update(Path(file_path)):
                self.accept()
                return

        self._btn_upgrade.setEnabled(True)
        self._btn_recheck.setEnabled(True)
        self._lbl_dl_status.setText("已取消重启；更新包仍保留在临时目录。")

    def _on_dl_failed(self, err: str) -> None:
        self._btn_cancel.setVisible(False)
        self._btn_upgrade.setEnabled(True)
        self._btn_recheck.setEnabled(True)
        self._pbar.setVisible(False)
        self._lbl_dl_status.setText(f"下载未完成：{err}")
        if "取消" not in err:
            QMessageBox.warning(self, "下载更新失败", err)

    def _on_open_releases(self) -> None:
        url = self._result.releases_url if self._result else DEFAULT_FLASHER_RELEASES_URL
        QDesktopServices.openUrl(QUrl(url))

    def closeEvent(self, event) -> None:
        if self._dl_worker is not None and self._dl_worker.isRunning():
            self._dl_worker.request_cancel()
            self._dl_worker.wait(2000)
        if self._check_worker is not None and self._check_worker.isRunning():
            self._check_worker.wait(1000)
        super().closeEvent(event)
