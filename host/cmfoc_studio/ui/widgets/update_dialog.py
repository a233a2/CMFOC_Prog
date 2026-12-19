"""GitHub Update Dialog & Background Workers for CMFOC Studio."""

from __future__ import annotations

import subprocess
import threading
import time
from pathlib import Path
from typing import Callable, Optional

from PySide6.QtCore import Qt, QThread, QUrl, Signal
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

from ... import __version__
from ...updater import (
    DEFAULT_GITHUB_REPO,
    DEFAULT_RELEASES_URL,
    GitHubStudioUpdater,
    ReleaseInfo,
    UpdateCheckResult,
    current_executable_path,
    evaluate_firmware_status,
    is_frozen_exe,
)


class UpdateCheckWorker(QThread):
    """Background worker that queries GitHub Releases anonymously."""

    finished_ok = Signal(object)  # UpdateCheckResult
    failed = Signal(str)

    def __init__(
        self,
        repo: str = DEFAULT_GITHUB_REPO,
        current_version: str = __version__,
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self._repo = repo
        self._current_version = current_version

    def run(self) -> None:
        try:
            updater = GitHubStudioUpdater(repo=self._repo, current_version=self._current_version)
            res = updater.check_updates()
            self.finished_ok.emit(res)
        except Exception as e:
            self.failed.emit(str(e))


class UpdateDownloadWorker(QThread):
    """Background worker that streams the Studio .exe update and checks SHA256."""

    progress = Signal(int, int, float)  # downloaded_bytes, total_bytes, speed_bps
    finished_ok = Signal(str, str, object)  # file_path, sha256_hex, verified (True|None)
    failed = Signal(str)

    def __init__(
        self,
        release: ReleaseInfo,
        repo: str = DEFAULT_GITHUB_REPO,
        current_version: str = __version__,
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
                speed = done / elapsed
                self.progress.emit(done, total, speed)

        try:
            updater = GitHubStudioUpdater(repo=self._repo, current_version=self._current_version)
            dest, sha_hex, verified = updater.download_studio_update(
                self._release,
                progress_cb=_cb,
                cancel_event=self._cancel_event,
            )
            self.finished_ok.emit(str(dest), sha_hex, verified)
        except Exception as e:
            self.failed.emit(str(e))


def find_local_flasher_exe() -> Optional[Path]:
    """Locate a nearby CMFOC_Flasher*.exe so users can launch it directly if present."""
    search_dirs = []
    if is_frozen_exe():
        exe_dir = current_executable_path().parent
        search_dirs.extend([exe_dir, exe_dir.parent])
    else:
        repo_root = Path(__file__).resolve().parents[4]
        search_dirs.extend([repo_root / "dist", repo_root])

    for d in search_dirs:
        if not d.is_dir():
            continue
        matches = sorted(d.glob("CMFOC_Flasher*.exe"), reverse=True)
        if matches:
            return matches[0]
    return None


class UpdateDialog(QDialog):
    """Modal dialog for checking GitHub updates, upgrading Studio in-place, and viewing firmware status."""

    def __init__(
        self,
        initial_result: Optional[UpdateCheckResult] = None,
        board_hw: Optional[str] = None,
        board_fw: Optional[str] = None,
        on_apply_update: Optional[Callable[[Path], bool]] = None,
        on_result_refreshed: Optional[Callable[[UpdateCheckResult], None]] = None,
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self._result: Optional[UpdateCheckResult] = initial_result
        self._board_hw = board_hw
        self._board_fw = board_fw
        self._on_apply_update = on_apply_update
        self._on_result_refreshed = on_result_refreshed
        self._check_worker: Optional[UpdateCheckWorker] = None
        self._dl_worker: Optional[UpdateDownloadWorker] = None
        self._flasher_exe = find_local_flasher_exe()

        self.setWindowTitle("检查更新 · CMFOC Studio & 固件版本")
        self.setMinimumWidth(680)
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

        # --- Card 1: CMFOC Studio Self-Update ---
        studio_card = QFrame()
        studio_card.setProperty("class", "CardM1")
        s_lay = QVBoxLayout(studio_card)
        s_lay.setContentsMargins(14, 12, 14, 12)
        s_lay.setSpacing(8)

        hdr = QHBoxLayout()
        lbl_s_title = QLabel("🖥 CMFOC Studio 上位机升级")
        lbl_s_title.setProperty("class", "SectionTitle")
        hdr.addWidget(lbl_s_title)
        hdr.addStretch(1)
        self._pill_studio_state = QLabel("待检查")
        self._pill_studio_state.setProperty("class", "Pill")
        hdr.addWidget(self._pill_studio_state)
        s_lay.addLayout(hdr)

        ver_row = QHBoxLayout()
        self._lbl_studio_cur = QLabel(f"当前版本：v{__version__}")
        self._lbl_studio_cur.setProperty("class", "MonoValue")
        self._lbl_studio_latest = QLabel("GitHub 最新：--")
        self._lbl_studio_latest.setProperty("class", "MonoValue")
        ver_row.addWidget(self._lbl_studio_cur)
        ver_row.addSpacing(20)
        ver_row.addWidget(self._lbl_studio_latest)
        ver_row.addStretch(1)
        s_lay.addLayout(ver_row)

        self._lbl_studio_meta = QLabel("正在连接 GitHub Releases（匿名公开访问，无需登录或 gh CLI）...")
        self._lbl_studio_meta.setProperty("class", "Muted")
        self._lbl_studio_meta.setWordWrap(True)
        s_lay.addWidget(self._lbl_studio_meta)

        self._txt_notes = QPlainTextEdit()
        self._txt_notes.setReadOnly(True)
        self._txt_notes.setMinimumHeight(140)
        self._txt_notes.setMaximumHeight(210)
        self._txt_notes.setPlaceholderText("更新日志将在此显示...")
        s_lay.addWidget(self._txt_notes)

        self._pbar = QProgressBar()
        self._pbar.setRange(0, 100)
        self._pbar.setValue(0)
        self._pbar.setTextVisible(True)
        self._pbar.setVisible(False)
        s_lay.addWidget(self._pbar)

        self._lbl_dl_status = QLabel("")
        self._lbl_dl_status.setProperty("class", "Muted")
        self._lbl_dl_status.setWordWrap(True)
        self._lbl_dl_status.setVisible(False)
        s_lay.addWidget(self._lbl_dl_status)

        s_btn_row = QHBoxLayout()
        self._btn_upgrade = QPushButton("⬇ 立即下载并覆盖更新")
        self._btn_upgrade.setObjectName("SuccessBtn")
        self._btn_upgrade.setEnabled(False)
        self._btn_upgrade.clicked.connect(self._on_click_upgrade)
        s_btn_row.addWidget(self._btn_upgrade)

        self._btn_cancel_dl = QPushButton("取消下载")
        self._btn_cancel_dl.setVisible(False)
        self._btn_cancel_dl.clicked.connect(self._on_cancel_download)
        s_btn_row.addWidget(self._btn_cancel_dl)

        s_btn_row.addStretch(1)
        if not is_frozen_exe():
            mode_tip = QLabel("当前为源码运行模式（打包为 .exe 后支持原地覆盖并自动重启）")
            mode_tip.setProperty("class", "Muted")
            s_btn_row.addWidget(mode_tip)
        s_lay.addLayout(s_btn_row)
        root.addWidget(studio_card)

        # --- Card 2: Board Firmware Reminder ---
        fw_card = QFrame()
        fw_card.setProperty("class", "CardM2")
        f_lay = QVBoxLayout(fw_card)
        f_lay.setContentsMargins(14, 12, 14, 12)
        f_lay.setSpacing(8)

        f_hdr = QHBoxLayout()
        lbl_f_title = QLabel("🔧 驱动板固件版本提醒")
        lbl_f_title.setProperty("class", "SectionTitle")
        f_hdr.addWidget(lbl_f_title)
        f_hdr.addStretch(1)
        self._pill_fw_state = QLabel("未连接驱动板")
        self._pill_fw_state.setProperty("class", "Pill")
        f_hdr.addWidget(self._pill_fw_state)
        f_lay.addLayout(f_hdr)

        fw_ver_row = QHBoxLayout()
        hw_text = self._board_hw or "未连接"
        fw_text = f"v{self._board_fw}" if self._board_fw else "--"
        self._lbl_fw_cur = QLabel(f"当前板载固件：{fw_text}  ({hw_text})")
        self._lbl_fw_cur.setProperty("class", "MonoValue")
        self._lbl_fw_latest = QLabel("GitHub 最新固件：--")
        self._lbl_fw_latest.setProperty("class", "MonoValue")
        fw_ver_row.addWidget(self._lbl_fw_cur)
        fw_ver_row.addSpacing(20)
        fw_ver_row.addWidget(self._lbl_fw_latest)
        fw_ver_row.addStretch(1)
        f_lay.addLayout(fw_ver_row)

        self._lbl_fw_hint = QLabel("连接驱动板后将自动比对板载固件与 GitHub 最新发布版本；固件烧录请使用 CMFOC Flasher。")
        self._lbl_fw_hint.setProperty("class", "Muted")
        self._lbl_fw_hint.setWordWrap(True)
        f_lay.addWidget(self._lbl_fw_hint)

        f_btn_row = QHBoxLayout()
        self._btn_open_flasher = QPushButton("⚡ 启动本地 CMFOC Flasher")
        self._btn_open_flasher.setObjectName("WarnBtn")
        self._btn_open_flasher.setVisible(self._flasher_exe is not None)
        self._btn_open_flasher.clicked.connect(self._on_launch_flasher)
        f_btn_row.addWidget(self._btn_open_flasher)

        self._btn_fw_release = QPushButton("查看固件 Release ↗")
        self._btn_fw_release.clicked.connect(self._on_open_fw_release)
        f_btn_row.addWidget(self._btn_fw_release)
        f_btn_row.addStretch(1)
        f_lay.addLayout(f_btn_row)
        root.addWidget(fw_card)

        # --- Footer ---
        foot = QHBoxLayout()
        lbl_repo = QLabel(f"更新源：github.com/{DEFAULT_GITHUB_REPO}（公开直连）")
        lbl_repo.setProperty("class", "Muted")
        foot.addWidget(lbl_repo)
        foot.addStretch(1)

        self._btn_recheck = QPushButton("重新检查")
        self._btn_recheck.clicked.connect(self._start_check)
        foot.addWidget(self._btn_recheck)

        btn_web = QPushButton("GitHub Releases ↗")
        btn_web.clicked.connect(self._on_open_releases)
        foot.addWidget(btn_web)

        self._btn_close = QPushButton("关闭")
        self._btn_close.clicked.connect(self.reject)
        foot.addWidget(self._btn_close)
        root.addLayout(foot)

    @staticmethod
    def _set_pill(lbl: QLabel, text: str, cls: str) -> None:
        lbl.setText(text)
        if lbl.property("class") != cls:
            lbl.setProperty("class", cls)
            lbl.style().unpolish(lbl)
            lbl.style().polish(lbl)

    def _start_check(self) -> None:
        if self._check_worker is not None and self._check_worker.isRunning():
            return
        self._btn_recheck.setEnabled(False)
        self._btn_upgrade.setEnabled(False)
        self._set_pill(self._pill_studio_state, "检查中...", "Pill")
        self._lbl_studio_meta.setText(f"正在查询 github.com/{DEFAULT_GITHUB_REPO}/releases ...")

        self._check_worker = UpdateCheckWorker(parent=self)
        self._check_worker.finished_ok.connect(self._on_check_ok)
        self._check_worker.failed.connect(self._on_check_err)
        self._check_worker.start()

    def _on_check_ok(self, res: UpdateCheckResult) -> None:
        self._btn_recheck.setEnabled(True)
        self._result = res
        if self._on_result_refreshed:
            self._on_result_refreshed(res)
        self._render_result(res)

    def _on_check_err(self, err: str) -> None:
        self._btn_recheck.setEnabled(True)
        self._set_pill(self._pill_studio_state, "检查失败", "PillFault")
        self._lbl_studio_meta.setText(err)
        self._txt_notes.setPlainText(err)

    def _render_result(self, res: UpdateCheckResult) -> None:
        studio = res.latest_studio
        if studio is None or studio.asset is None:
            self._lbl_studio_latest.setText("GitHub 最新：暂无 Studio .exe")
            self._set_pill(self._pill_studio_state, "未找到安装包", "PillWarn")
            self._lbl_studio_meta.setText(
                f"已连接仓库 {res.repo}（检查时间 {res.checked_at}），但尚未在 Release 中找到 CMFOC_Studio*.exe 附件。"
            )
            self._txt_notes.setPlainText("请在 GitHub Releases 发布包含 CMFOC_Studio_vX.Y.Z.exe 的正式版本。")
            self._btn_upgrade.setEnabled(False)
        else:
            self._lbl_studio_latest.setText(f"GitHub 最新：v{studio.version}")
            asset = studio.asset
            sha_note = "含 SHA256 校验" if (studio.sha256_asset or studio.body_sha256) else "无独立 SHA256 文件"
            self._lbl_studio_meta.setText(
                f"发布标题：{studio.name}  ·  发布时间：{studio.published_short}  ·  "
                f"文件：{asset.name} ({asset.size_human}，{sha_note})"
            )
            self._txt_notes.setPlainText(studio.body.strip() or "(该版本未填写更新说明)")

            if res.studio_update_available:
                self._set_pill(self._pill_studio_state, f"发现新版本 v{studio.version}", "PillOk")
                if is_frozen_exe():
                    self._btn_upgrade.setText(f"⬇ 下载 v{studio.version} 并覆盖重启")
                else:
                    self._btn_upgrade.setText(f"🌐 打开 v{studio.version} 发布页")
                self._btn_upgrade.setEnabled(True)
            else:
                self._set_pill(self._pill_studio_state, "已是最新版本", "PillOk")
                if is_frozen_exe():
                    self._btn_upgrade.setText("重新下载并覆盖当前版本")
                    self._btn_upgrade.setEnabled(True)
                else:
                    self._btn_upgrade.setText("已是最新版本")
                    self._btn_upgrade.setEnabled(False)

        # Render firmware reminder card
        fw_rel = res.latest_firmware
        if fw_rel is not None:
            self._lbl_fw_latest.setText(f"GitHub 最新固件：v{fw_rel.version} ({fw_rel.tag_name})")
        else:
            self._lbl_fw_latest.setText("GitHub 最新固件：暂无")

        fw_status = evaluate_firmware_status(self._board_fw, fw_rel)
        if not self._board_fw:
            self._set_pill(self._pill_fw_state, "未连接驱动板", "Pill")
            self._lbl_fw_hint.setText(
                "当前未连接驱动板。连接串口后会自动读取板载固件版本号并与 GitHub 最新固件比对。"
            )
        elif fw_status.needs_reminder:
            self._set_pill(self._pill_fw_state, f"可升级至 v{fw_status.latest_version}", "PillWarn")
            self._lbl_fw_hint.setText(
                f"⚠ 检测到驱动板固件为 v{fw_status.board_version}，与 GitHub 最新固件 v{fw_status.latest_version} 不一致。"
                "请使用 CMFOC Flasher（固件烧录终端）通过 DAPLink 升级驱动板固件。"
            )
        elif fw_status.status == "up_to_date":
            self._set_pill(self._pill_fw_state, "固件已是最新", "PillOk")
            self._lbl_fw_hint.setText(
                f"当前驱动板固件 v{fw_status.board_version} 与 GitHub 最新正式版一致，无需升级。"
            )
        elif fw_status.status == "ahead":
            self._set_pill(self._pill_fw_state, "高于线上正式版", "Pill")
            self._lbl_fw_hint.setText(
                f"当前驱动板固件 v{fw_status.board_version} 高于 GitHub 最新正式版 v{fw_status.latest_version}（开发/测试固件）。"
            )
        else:
            self._set_pill(self._pill_fw_state, "无法比对", "Pill")

    def _on_click_upgrade(self) -> None:
        if self._result is None or self._result.latest_studio is None:
            return
        studio = self._result.latest_studio
        if not is_frozen_exe():
            QDesktopServices.openUrl(QUrl(studio.html_url or DEFAULT_RELEASES_URL))
            return

        if not self._result.studio_update_available:
            ans = QMessageBox.question(
                self,
                "确认重新覆盖安装",
                f"当前已经是最新版本 v{__version__}。\n是否仍要重新下载 v{studio.version} 并覆盖当前 exe 重启？",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No,
            )
            if ans != QMessageBox.StandardButton.Yes:
                return

        self._btn_upgrade.setEnabled(False)
        self._btn_recheck.setEnabled(False)
        self._btn_cancel_dl.setVisible(True)
        self._btn_cancel_dl.setEnabled(True)
        self._pbar.setVisible(True)
        self._pbar.setRange(0, 100)
        self._pbar.setValue(0)
        self._lbl_dl_status.setVisible(True)
        self._lbl_dl_status.setText("正在连接 GitHub 下载更新包...")

        self._dl_worker = UpdateDownloadWorker(studio, parent=self)
        self._dl_worker.progress.connect(self._on_dl_progress)
        self._dl_worker.finished_ok.connect(self._on_dl_finished)
        self._dl_worker.failed.connect(self._on_dl_failed)
        self._dl_worker.start()

    def _on_cancel_download(self) -> None:
        if self._dl_worker is not None and self._dl_worker.isRunning():
            self._dl_worker.request_cancel()
            self._btn_cancel_dl.setEnabled(False)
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
        self._btn_cancel_dl.setVisible(False)
        self._pbar.setRange(0, 100)
        self._pbar.setValue(100)
        sha_desc = "SHA256 校验通过" if verified is True else f"SHA256: {sha_hex[:12]}..."
        self._lbl_dl_status.setText(f"下载完成（{sha_desc}），准备覆盖原程序并自动重启...")

        if self._on_apply_update is not None:
            ok = self._on_apply_update(Path(file_path))
            if ok:
                self.accept()
                return

        self._btn_upgrade.setEnabled(True)
        self._btn_recheck.setEnabled(True)
        self._lbl_dl_status.setText("已取消重启；更新包仍保留在临时目录。")

    def _on_dl_failed(self, err: str) -> None:
        self._btn_cancel_dl.setVisible(False)
        self._btn_upgrade.setEnabled(True)
        self._btn_recheck.setEnabled(True)
        self._pbar.setVisible(False)
        self._lbl_dl_status.setText(f"下载未完成：{err}")
        if "取消" not in err:
            QMessageBox.warning(self, "下载更新失败", err)

    def _on_open_releases(self) -> None:
        url = self._result.releases_url if self._result else DEFAULT_RELEASES_URL
        QDesktopServices.openUrl(QUrl(url))

    def _on_open_fw_release(self) -> None:
        if self._result and self._result.latest_firmware and self._result.latest_firmware.html_url:
            url = self._result.latest_firmware.html_url
        else:
            url = DEFAULT_RELEASES_URL
        QDesktopServices.openUrl(QUrl(url))

    def _on_launch_flasher(self) -> None:
        if self._flasher_exe is None or not self._flasher_exe.is_file():
            QMessageBox.information(self, "未找到本地烧录器", "请前往 GitHub Releases 下载 CMFOC Flasher。")
            return
        try:
            subprocess.Popen([str(self._flasher_exe)], cwd=str(self._flasher_exe.parent))
        except Exception as e:
            QMessageBox.warning(self, "启动失败", f"无法启动 {self._flasher_exe.name}：{e}")

    def closeEvent(self, event) -> None:
        if self._dl_worker is not None and self._dl_worker.isRunning():
            self._dl_worker.request_cancel()
            self._dl_worker.wait(2000)
        if self._check_worker is not None and self._check_worker.isRunning():
            self._check_worker.wait(1000)
        super().closeEvent(event)
