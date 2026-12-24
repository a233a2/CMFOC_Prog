"""Main window and background worker threads for CMFOC Firmware Flasher."""

from __future__ import annotations

from datetime import datetime
from pathlib import Path
import time
from typing import Dict, List, Optional

from PySide6.QtCore import Qt, QThread, QTimer, QUrl, Signal
from PySide6.QtGui import QDesktopServices, QDragEnterEvent, QDropEvent, QTextCursor
from PySide6.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QFileDialog,
    QFrame,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QListWidget,
    QListWidgetItem,
    QMainWindow,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QSizePolicy,
    QStackedWidget,
    QTextBrowser,
    QVBoxLayout,
    QWidget,
)

from ..core.config import (
    APP_NAME,
    APP_VERSION,
    TRACK_LOCAL,
    TRACK_PROG,
    TRACK_XCP,
    TRACKS,
    AppSettings,
    resolve_effective_token,
)
from ..core.flasher import FlashResult, OpenOCDFlasher, ProbeResult
from ..core.github_client import (
    FirmwareAsset,
    FirmwareRelease,
    GitHubFirmwareClient,
    compute_sha256,
    list_cached_firmwares,
)
from ..core.self_updater import (
    FlasherUpdateCheckResult,
    launch_windows_self_update,
)
from .settings_dialog import SettingsDialog
from .update_dialog import FlasherUpdateCheckWorker, FlasherUpdateDialog
from .widgets import CircularGauge, DropZoneWidget, FocWaveHeader, TrackCard


class FetchReleasesWorker(QThread):
    finishedOk = Signal(str, list, bool, str)  # track_key, releases, from_cache, msg
    failed = Signal(str, str)

    def __init__(self, track_key: str, repo: str, token: str, proxy: str):
        super().__init__()
        self.track_key = track_key
        self.repo = repo
        self.token = token
        self.proxy = proxy

    def run(self) -> None:
        try:
            client = GitHubFirmwareClient(token=self.token, proxy_prefix=self.proxy)
            releases, from_cache, msg = client.fetch_releases(self.track_key, self.repo)
            self.finishedOk.emit(self.track_key, releases, from_cache, msg)
        except Exception as e:
            self.failed.emit(self.track_key, str(e))


class ProbeWorker(QThread):
    logSignal = Signal(str, str)
    doneSignal = Signal(object)  # ProbeResult

    def __init__(self, settings: AppSettings):
        super().__init__()
        self.settings = settings

    def run(self) -> None:
        flasher = OpenOCDFlasher(
            openocd_custom_path=self.settings.openocd_path,
            target_cfg_custom_path=self.settings.target_cfg_path,
            swd_speed_khz=self.settings.swd_speed_khz,
            reset_mode=self.settings.reset_mode,
        )
        res = flasher.probe(log_cb=lambda lvl, txt: self.logSignal.emit(lvl, txt))
        self.doneSignal.emit(res)


class ResetWorker(QThread):
    logSignal = Signal(str, str)
    doneSignal = Signal(object)  # FlashResult

    def __init__(self, settings: AppSettings):
        super().__init__()
        self.settings = settings

    def run(self) -> None:
        flasher = OpenOCDFlasher(
            openocd_custom_path=self.settings.openocd_path,
            target_cfg_custom_path=self.settings.target_cfg_path,
            swd_speed_khz=self.settings.swd_speed_khz,
            reset_mode=self.settings.reset_mode,
        )
        res = flasher.reset_target(log_cb=lambda lvl, txt: self.logSignal.emit(lvl, txt))
        self.doneSignal.emit(res)


class FlashWorker(QThread):
    """Unified background worker: optional GitHub download + SHA256 verify + OpenOCD DAPLink flash."""

    logSignal = Signal(str, str)
    progressSignal = Signal(float, str, str)  # pct (0..100), stage, detail
    doneSignal = Signal(object)  # FlashResult

    def __init__(
        self,
        settings: AppSettings,
        local_path: Optional[Path] = None,
        release: Optional[FirmwareRelease] = None,
        asset: Optional[FirmwareAsset] = None,
        token: str = "",
        bin_base_addr: str = "0x08000000",
    ):
        super().__init__()
        self.settings = settings
        self.local_path = local_path
        self.release = release
        self.asset = asset
        self.token = token
        self.bin_base_addr = bin_base_addr
        self._flasher: Optional[OpenOCDFlasher] = None

    def cancel(self) -> None:
        if self._flasher:
            self._flasher.cancel()

    def run(self) -> None:
        try:
            target_file = self.local_path
            downloaded_online = False
            if self.release and self.asset:
                is_cached = self.asset.is_cached
                if is_cached:
                    self.logSignal.emit("info", f"命中本地离线缓存：{self.asset.name}")
                    self.progressSignal.emit(3.0, "读取本地缓存", self.asset.name)
                else:
                    downloaded_online = True
                    self.logSignal.emit("info", f"正在从 GitHub 下载 {self.release.tag_name} / {self.asset.name} ...")
                    self.progressSignal.emit(2.0, "正在下载固件", self.asset.name)

                client = GitHubFirmwareClient(token=self.token, proxy_prefix=self.settings.github_proxy)

                def _dl_cb(done_b: int, total_b: int) -> None:
                    if downloaded_online and total_b > 0:
                        pct = 2.0 + (done_b / total_b) * 16.0  # 2% -> 18%
                        self.progressSignal.emit(
                            pct,
                            "正在下载固件",
                            f"{done_b / 1024:.0f}/{total_b / 1024:.0f} KB",
                        )

                target_file, sha, verified = client.download_firmware(
                    self.release,
                    self.asset,
                    progress_cb=_dl_cb,
                )
                if verified is True:
                    self.logSignal.emit("ok", f"SHA256 校验通过 ({sha[:16]}...)")
                else:
                    self.logSignal.emit("info", f"镜像 SHA256: {sha[:16]}...")
                if downloaded_online:
                    self.progressSignal.emit(18.0, "下载完成 · 准备烧录", target_file.name)

            if not target_file or not target_file.is_file():
                self.doneSignal.emit(FlashResult(False, "未指定有效的固件文件。"))
                return

            self.logSignal.emit("info", f"开始通过 DAPLink 烧录：{target_file.name}")
            self._flasher = OpenOCDFlasher(
                openocd_custom_path=self.settings.openocd_path,
                target_cfg_custom_path=self.settings.target_cfg_path,
                swd_speed_khz=self.settings.swd_speed_khz,
                reset_mode=self.settings.reset_mode,
            )

            def _ocd_progress(pct: float, stage: str, detail: str) -> None:
                # Only compress OpenOCD range when we actually spent time downloading
                mapped = (18.0 + pct * 0.82) if downloaded_online else pct
                self.progressSignal.emit(mapped, stage, detail or target_file.name)

            res = self._flasher.flash(
                firmware_path=target_file,
                bin_base_addr=self.bin_base_addr,
                log_cb=lambda lvl, txt: self.logSignal.emit(lvl, txt),
                progress_cb=_ocd_progress,
            )
            self.doneSignal.emit(res)
        except Exception as e:
            self.logSignal.emit("err", str(e))
            self.doneSignal.emit(FlashResult(False, str(e)))


class MainWindow(QMainWindow):
    """Main desktop window for CMFOC Firmware Flasher."""

    def __init__(self, auto_check_updates: bool = True, auto_fetch: bool = True):
        super().__init__()
        self.setWindowTitle(f"{APP_NAME} v{APP_VERSION}")
        self.resize(1160, 790)
        self.setMinimumSize(980, 680)
        self.setAcceptDrops(True)

        self.settings = AppSettings.load()
        self.current_track: str = TRACK_PROG.key
        self.releases_by_track: Dict[str, List[FirmwareRelease]] = {"prog": [], "xcp": []}
        self.track_from_cache: Dict[str, bool] = {"prog": False, "xcp": False}
        self.selected_local_file: Optional[Path] = None

        self._fetch_workers: Dict[str, FetchReleasesWorker] = {}
        self._probe_worker: Optional[ProbeWorker] = None
        self._flash_worker: Optional[FlashWorker] = None
        self._reset_worker: Optional[ResetWorker] = None
        self._update_worker: Optional[FlasherUpdateCheckWorker] = None
        self._update_result: Optional[FlasherUpdateCheckResult] = None
        self._dismissed_update_ver: Optional[str] = None
        self._busy = False

        self._build_ui()
        self._select_track(TRACK_PROG.key)
        self._restore_last_local_file()
        self._refresh_cached_list()

        # Startup diagnostics & async sync
        self._log("info", f"{APP_NAME} v{APP_VERSION} 已启动")
        _, token_src = resolve_effective_token(self.settings)
        self._log("info", f"GitHub 鉴权方式：{token_src}")
        flasher = OpenOCDFlasher(self.settings.openocd_path, self.settings.target_cfg_path)
        if flasher.is_ready():
            self._log("ok", f"OpenOCD 引擎就绪：{flasher.openocd_exe}")
        else:
            self._log("warn", "未自动检测到 OpenOCD，请在右上角「设置」中指定路径。")

        if auto_fetch:
            self._fetch_all_tracks()
        if auto_check_updates:
            QTimer.singleShot(2500, self._check_self_update_silent)

    # ------------------------------------------------------------------ UI setup
    def _build_ui(self) -> None:
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)

        # 1. Animated FOC Wave Header
        self.header = FocWaveHeader()
        self.header.probeClicked.connect(self._on_probe_clicked)
        self.header.settingsClicked.connect(self._on_settings_clicked)
        self.header.updateClicked.connect(self._on_update_clicked)
        root.addWidget(self.header)
        root.addWidget(self._build_update_banner())

        # Main padded body
        body = QWidget()
        body_lay = QVBoxLayout(body)
        body_lay.setContentsMargins(20, 16, 20, 18)
        body_lay.setSpacing(14)
        root.addWidget(body, 1)

        # 2. Dual-Core + Offline Track Selector Cards
        cards_row = QHBoxLayout()
        cards_row.setSpacing(14)
        self.track_cards: Dict[str, TrackCard] = {}
        for key in (TRACK_PROG.key, TRACK_XCP.key, TRACK_LOCAL.key):
            card = TrackCard(TRACKS[key])
            card.clicked.connect(self._select_track)
            self.track_cards[key] = card
            cards_row.addWidget(card, 1)
        body_lay.addLayout(cards_row)

        # 3. Main 2-column workspace
        cols = QHBoxLayout()
        cols.setSpacing(16)
        body_lay.addLayout(cols, 1)

        # ---- Left Column: Firmware Explorer / Local DropZone ----
        self.left_stack = QStackedWidget()
        self.left_stack.addWidget(self._build_online_pane())  # index 0
        self.left_stack.addWidget(self._build_local_pane())   # index 1
        cols.addWidget(self.left_stack, 13)

        # ---- Right Column: Circular Gauge, Action Buttons & Live Console ----
        right_card = QFrame()
        right_card.setObjectName("GlassCard")
        right_lay = QVBoxLayout(right_card)
        right_lay.setContentsMargins(18, 16, 18, 16)
        right_lay.setSpacing(12)

        r_head = QHBoxLayout()
        r_title = QLabel("DAPLink 烧录控制台")
        r_title.setObjectName("SectionTitle")
        self.target_badge = QLabel("SWD 500 kHz")
        self.target_badge.setObjectName("BadgeCyan")
        r_head.addWidget(r_title)
        r_head.addStretch()
        r_head.addWidget(self.target_badge)
        right_lay.addLayout(r_head)

        # Gauge
        self.gauge = CircularGauge()
        right_lay.addWidget(self.gauge)

        # Live numeric telemetry strip (bytes, speed, ETA, elapsed)
        self.flash_telemetry_lbl = QLabel("待机中 · 等待 DAPLink 烧录指令")
        self.flash_telemetry_lbl.setAlignment(Qt.AlignCenter)
        self.flash_telemetry_lbl.setStyleSheet(
            "color: #7dd3fc; font-family: 'JetBrains Mono', 'Cascadia Mono', Consolas, monospace; "
            "font-size: 11.5px; background: rgba(7, 17, 33, 0.72); "
            "border: 1px solid rgba(56, 189, 248, 0.16); border-radius: 8px; padding: 5px 10px;"
        )
        right_lay.addWidget(self.flash_telemetry_lbl)

        self._flash_started_at: Optional[float] = None
        self._last_flash_stage = ""
        self._last_flash_detail = ""
        self._flash_clock = QTimer(self)
        self._flash_clock.setInterval(200)
        self._flash_clock.timeout.connect(self._tick_flash_telemetry)

        # Selected firmware summary strip
        summary_box = QFrame()
        summary_box.setObjectName("SubCard")
        sum_lay = QVBoxLayout(summary_box)
        sum_lay.setContentsMargins(12, 9, 12, 9)
        sum_lay.setSpacing(3)
        self.target_fw_title = QLabel("当前待烧录：未选择固件")
        self.target_fw_title.setStyleSheet("font-weight: 700; color: #f8fafc; font-size: 12.5px;")
        self.target_fw_meta = QLabel("请在左侧选择版本号或本地文件")
        self.target_fw_meta.setObjectName("MutedLabel")
        self.target_fw_meta.setWordWrap(True)
        sum_lay.addWidget(self.target_fw_title)
        sum_lay.addWidget(self.target_fw_meta)
        right_lay.addWidget(summary_box)

        # Primary CTA Buttons
        self.btn_flash_selected = QPushButton("⚡  烧录当前所选固件")
        self.btn_flash_selected.setObjectName("PrimaryFlashBtn")
        self.btn_flash_selected.setCursor(Qt.PointingHandCursor)
        self.btn_flash_selected.clicked.connect(self._on_flash_selected_clicked)
        right_lay.addWidget(self.btn_flash_selected)

        self.btn_auto_latest = QPushButton("🚀  一键自动烧录最新固件")
        self.btn_auto_latest.setObjectName("AutoLatestBtn")
        self.btn_auto_latest.setCursor(Qt.PointingHandCursor)
        self.btn_auto_latest.clicked.connect(self._on_auto_latest_clicked)
        right_lay.addWidget(self.btn_auto_latest)

        # Secondary utility buttons
        util_row = QHBoxLayout()
        util_row.setSpacing(8)
        self.btn_probe = QPushButton("🔌 检测 DAPLink")
        self.btn_probe.setCursor(Qt.PointingHandCursor)
        self.btn_probe.clicked.connect(self._on_probe_clicked)

        self.btn_reset = QPushButton("↻ 复位芯片")
        self.btn_reset.setCursor(Qt.PointingHandCursor)
        self.btn_reset.clicked.connect(self._on_reset_clicked)

        self.btn_cancel = QPushButton("✕ 停止")
        self.btn_cancel.setObjectName("DangerBtn")
        self.btn_cancel.setCursor(Qt.PointingHandCursor)
        self.btn_cancel.setVisible(False)
        self.btn_cancel.clicked.connect(self._on_cancel_clicked)

        util_row.addWidget(self.btn_probe, 1)
        util_row.addWidget(self.btn_reset, 1)
        util_row.addWidget(self.btn_cancel)
        right_lay.addLayout(util_row)

        # Console header + log
        log_head = QHBoxLayout()
        log_lbl = QLabel("实时烧录终端")
        log_lbl.setStyleSheet("color: #94a3b8; font-size: 12px; font-weight: 700;")
        btn_copy_log = QPushButton("复制")
        btn_copy_log.setObjectName("GhostBtn")
        btn_copy_log.clicked.connect(self._copy_log)
        btn_clear_log = QPushButton("清空")
        btn_clear_log.setObjectName("GhostBtn")
        btn_clear_log.clicked.connect(lambda: self.console.clear())
        log_head.addWidget(log_lbl)
        log_head.addStretch()
        log_head.addWidget(btn_copy_log)
        log_head.addWidget(btn_clear_log)
        right_lay.addLayout(log_head)

        self.console = QPlainTextEdit()
        self.console.setObjectName("ConsoleLog")
        self.console.setReadOnly(True)
        self.console.setMaximumBlockCount(600)
        self.console.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        right_lay.addWidget(self.console, 1)

        cols.addWidget(right_card, 10)
        self._update_target_badge()

    def _build_online_pane(self) -> QWidget:
        card = QFrame()
        card.setObjectName("GlassCard")
        lay = QVBoxLayout(card)
        lay.setContentsMargins(18, 16, 18, 16)
        lay.setSpacing(11)

        # Header row
        top = QHBoxLayout()
        top.setSpacing(8)
        self.online_title = QLabel("GitHub 云端固件版本")
        self.online_title.setObjectName("SectionTitle")
        self.online_repo_btn = QPushButton("↗ GitHub")
        self.online_repo_btn.setObjectName("GhostBtn")
        self.online_repo_btn.setCursor(Qt.PointingHandCursor)
        self.online_repo_btn.clicked.connect(self._open_current_repo)

        self.btn_refresh = QPushButton("↻ 刷新版本")
        self.btn_refresh.setObjectName("GhostBtn")
        self.btn_refresh.setCursor(Qt.PointingHandCursor)
        self.btn_refresh.clicked.connect(self._on_refresh_clicked)

        top.addWidget(self.online_title)
        top.addStretch()
        top.addWidget(self.online_repo_btn)
        top.addWidget(self.btn_refresh)
        lay.addLayout(top)

        # Filter bar
        flt = QHBoxLayout()
        flt.setSpacing(12)

        self.board_label = QLabel("硬件板型:")
        self.board_label.setObjectName("MutedLabel")
        self.board_combo = QComboBox()
        self.board_combo.addItem("CMFOC 3.1 (推荐)", "CMFOC31")
        self.board_combo.addItem("CMFOC 3.0", "CMFOC30")
        self.board_combo.addItem("显示全部板型", "ALL")
        b_idx = self.board_combo.findData(self.settings.board_variant)
        self.board_combo.setCurrentIndex(b_idx if b_idx >= 0 else 0)
        self.board_combo.currentIndexChanged.connect(self._on_board_filter_changed)

        self.prerelease_chk = QCheckBox("包含 Beta / 预览版")
        self.prerelease_chk.stateChanged.connect(self._on_prerelease_toggled)

        self.sync_status_lbl = QLabel("正在同步 GitHub Releases...")
        self.sync_status_lbl.setObjectName("MutedLabel")

        flt.addWidget(self.board_label)
        flt.addWidget(self.board_combo)
        flt.addWidget(self.prerelease_chk)
        flt.addStretch()
        flt.addWidget(self.sync_status_lbl)
        lay.addLayout(flt)

        # Release list
        self.release_list = QListWidget()
        self.release_list.setMinimumHeight(185)
        self.release_list.currentRowChanged.connect(self._on_release_selected)
        lay.addWidget(self.release_list, 5)

        # Asset selector row
        asset_row = QHBoxLayout()
        asset_row.setSpacing(10)
        a_lbl = QLabel("固件镜像:")
        a_lbl.setObjectName("MutedLabel")
        self.asset_combo = QComboBox()
        self.asset_combo.currentIndexChanged.connect(self._update_selected_summary)
        self.cache_badge = QLabel("云端待下载")
        self.cache_badge.setObjectName("BadgeMuted")
        asset_row.addWidget(a_lbl)
        asset_row.addWidget(self.asset_combo, 1)
        asset_row.addWidget(self.cache_badge)
        lay.addLayout(asset_row)

        # Release Notes
        notes_lbl = QLabel("版本更新说明 (Release Notes)")
        notes_lbl.setStyleSheet("color: #94a3b8; font-size: 12px; font-weight: 700;")
        lay.addWidget(notes_lbl)

        self.release_notes = QTextBrowser()
        self.release_notes.setObjectName("ReleaseNotes")
        self.release_notes.setOpenExternalLinks(True)
        self.release_notes.setMinimumHeight(130)
        lay.addWidget(self.release_notes, 4)

        return card

    def _build_local_pane(self) -> QWidget:
        card = QFrame()
        card.setObjectName("GlassCard")
        lay = QVBoxLayout(card)
        lay.setContentsMargins(18, 16, 18, 16)
        lay.setSpacing(12)

        top = QHBoxLayout()
        t = QLabel("本地离线固件烧录")
        t.setObjectName("SectionTitle")
        btn_pick = QPushButton("📂 浏览本地文件...")
        btn_pick.setCursor(Qt.PointingHandCursor)
        btn_pick.clicked.connect(self._browse_local_file)
        top.addWidget(t)
        top.addStretch()
        top.addWidget(btn_pick)
        lay.addLayout(top)

        self.drop_zone = DropZoneWidget()
        self.drop_zone.fileSelected.connect(self._set_local_file)
        self.drop_zone.browseRequested.connect(self._browse_local_file)
        lay.addWidget(self.drop_zone)

        # .bin base address bar
        addr_row = QHBoxLayout()
        addr_row.setSpacing(10)
        addr_lbl = QLabel(".bin 烧录基址 (仅 .bin 生效):")
        addr_lbl.setObjectName("MutedLabel")
        self.bin_addr_edit = QLineEdit(self.settings.bin_base_addr or "0x08000000")
        self.bin_addr_edit.setFixedWidth(128)
        self.bin_addr_edit.setPlaceholderText("0x08000000")
        self.bin_addr_edit.textChanged.connect(self._on_bin_addr_changed)
        hint_lbl = QLabel("GD32F527RM Flash 起始地址默认为 0x08000000；.hex/.elf 自动包含地址")
        hint_lbl.setObjectName("MutedLabel")
        addr_row.addWidget(addr_lbl)
        addr_row.addWidget(self.bin_addr_edit)
        addr_row.addWidget(hint_lbl, 1)
        lay.addLayout(addr_row)

        # Cached firmwares quick picker (for offline reuse!)
        cache_head = QHBoxLayout()
        c_lbl = QLabel("本地离线缓存库（断网可直接重刷历史已下载固件）")
        c_lbl.setStyleSheet("color: #94a3b8; font-size: 12px; font-weight: 700;")
        btn_rescan = QPushButton("↻ 刷新缓存")
        btn_rescan.setObjectName("GhostBtn")
        btn_rescan.clicked.connect(self._refresh_cached_list)
        cache_head.addWidget(c_lbl)
        cache_head.addStretch()
        cache_head.addWidget(btn_rescan)
        lay.addLayout(cache_head)

        self.cached_list = QListWidget()
        self.cached_list.itemClicked.connect(self._on_cached_item_clicked)
        lay.addWidget(self.cached_list, 1)

        return card

    # ------------------------------------------------------------------ Track switching & lists
    def _select_track(self, track_key: str) -> None:
        self.current_track = track_key
        track = TRACKS[track_key]

        for k, card in self.track_cards.items():
            card.set_selected(k == track_key)

        self.gauge.set_accent(track.accent_hex)

        if track_key == TRACK_LOCAL.key:
            self.left_stack.setCurrentIndex(1)
            self.btn_auto_latest.setVisible(False)
            self._refresh_cached_list()
        else:
            self.left_stack.setCurrentIndex(0)
            self.btn_auto_latest.setVisible(True)
            self.online_title.setText(f"{track.title} · 版本库")
            self.board_label.setVisible(track.supports_board_filter)
            self.board_combo.setVisible(track.supports_board_filter)

            self.prerelease_chk.blockSignals(True)
            if track_key == TRACK_XCP.key:
                self.prerelease_chk.setChecked(self.settings.include_prerelease_xcp)
            else:
                self.prerelease_chk.setChecked(self.settings.include_prerelease_prog)
            self.prerelease_chk.blockSignals(False)

            self._populate_release_list()

        self._update_selected_summary()

    def _filtered_releases(self, track_key: str) -> List[FirmwareRelease]:
        all_rels = self.releases_by_track.get(track_key, [])
        include_pre = (
            self.settings.include_prerelease_xcp
            if track_key == TRACK_XCP.key
            else self.settings.include_prerelease_prog
        )
        if include_pre:
            return list(all_rels)
        stable = [r for r in all_rels if not r.prerelease]
        return stable if stable else list(all_rels)

    def _populate_release_list(self) -> None:
        self.release_list.clear()
        self.asset_combo.clear()
        self.release_notes.clear()

        if self.current_track not in ("prog", "xcp"):
            return

        rels = self._filtered_releases(self.current_track)
        if not rels:
            if self.current_track in self._fetch_workers:
                self.sync_status_lbl.setText("正在从 GitHub 拉取版本列表...")
            else:
                self.sync_status_lbl.setText("暂无可用版本（可点击刷新或在设置检查 Token/网络）")
            self._update_selected_summary()
            return

        from_cache = self.track_from_cache.get(self.current_track, False)
        self.sync_status_lbl.setText(
            f"{'离线缓存' if from_cache else 'GitHub 已同步'} · 共 {len(rels)} 个版本"
        )

        for i, rel in enumerate(rels):
            tag_prefix = "★ 最新  " if i == 0 else "        "
            pre_badge = "  [Beta]" if rel.prerelease else "  [Stable]"
            cached_mark = "  ●已缓存" if any(a.is_cached for a in rel.assets) else ""
            line1 = f"{tag_prefix}{rel.tag_name}{pre_badge}{cached_mark}"
            line2 = f"        {rel.published_short}  ·  {rel.name}"
            item = QListWidgetItem(f"{line1}\n{line2}")
            item.setData(Qt.UserRole, rel)
            self.release_list.addItem(item)

        self.release_list.setCurrentRow(0)

    def _on_release_selected(self, row: int) -> None:
        self.asset_combo.blockSignals(True)
        self.asset_combo.clear()
        self.release_notes.clear()

        item = self.release_list.item(row)
        if not item:
            self.asset_combo.blockSignals(False)
            self._update_selected_summary()
            return

        rel: FirmwareRelease = item.data(Qt.UserRole)
        board = self.settings.board_variant if self.current_track == TRACK_PROG.key else "ALL"
        assets = rel.filter_assets(board)

        for asset in assets:
            hint = f" [{asset.board_hint}]" if asset.board_hint else ""
            cached = " ✓已缓存" if asset.is_cached else ""
            self.asset_combo.addItem(f"{asset.name}{hint}  ({asset.size_human}){cached}", asset)

        self.asset_combo.blockSignals(False)
        if self.asset_combo.count() > 0:
            self.asset_combo.setCurrentIndex(0)

        body_md = rel.body.strip() or f"### {rel.name}\n\n发布时间：{rel.published_short}\n\n（该版本未附带详细更新日志）"
        self.release_notes.setMarkdown(body_md)
        self._update_selected_summary()

    def _current_online_selection(self) -> tuple[Optional[FirmwareRelease], Optional[FirmwareAsset]]:
        item = self.release_list.currentItem()
        if not item:
            return None, None
        rel: FirmwareRelease = item.data(Qt.UserRole)
        asset: Optional[FirmwareAsset] = self.asset_combo.currentData()
        return rel, asset

    def _update_selected_summary(self) -> None:
        if self.current_track == TRACK_LOCAL.key:
            if self.selected_local_file and self.selected_local_file.is_file():
                p = self.selected_local_file
                self.target_fw_title.setText(f"本地文件：{p.name}")
                extra = f" · 基址 {self.bin_addr_edit.text().strip()}" if p.suffix.lower() == ".bin" else ""
                self.target_fw_meta.setText(f"{p.stat().st_size / 1024:.1f} KB · {p.suffix.upper()}{extra}")
                self.btn_flash_selected.setEnabled(not self._busy)
            else:
                self.target_fw_title.setText("当前待烧录：未选择本地文件")
                self.target_fw_meta.setText("请拖入 .hex / .bin / .elf 文件，或从下方缓存库点选")
                self.btn_flash_selected.setEnabled(False)
            return

        rel, asset = self._current_online_selection()
        if rel and asset:
            self.target_fw_title.setText(f"{TRACKS[self.current_track].title} · {rel.tag_name}")
            sha_note = "支持 SHA256 校验" if rel.sha256_asset else "标准镜像"
            state_note = "已缓存到本地（离线可刷）" if asset.is_cached else "烧录时自动下载并缓存"
            self.target_fw_meta.setText(f"{asset.name} ({asset.size_human}) · {sha_note} · {state_note}")
            self.cache_badge.setText("✓ 已缓存" if asset.is_cached else "☁ 云端镜像")
            self.cache_badge.setObjectName("BadgeEmerald" if asset.is_cached else "BadgeCyan")
            self.cache_badge.style().unpolish(self.cache_badge)
            self.cache_badge.style().polish(self.cache_badge)
            self.btn_flash_selected.setEnabled(not self._busy)
        else:
            self.target_fw_title.setText("当前待烧录：暂无选中版本")
            self.target_fw_meta.setText("等待 GitHub 同步完成或点击「刷新版本」")
            self.cache_badge.setText("未就绪")
            self.cache_badge.setObjectName("BadgeMuted")
            self.cache_badge.style().unpolish(self.cache_badge)
            self.cache_badge.style().polish(self.cache_badge)
            self.btn_flash_selected.setEnabled(False)

        self.btn_auto_latest.setEnabled((not self._busy) and bool(self._filtered_releases(self.current_track)))

    # ------------------------------------------------------------------ GitHub Fetch
    def _fetch_all_tracks(self) -> None:
        self._fetch_track(TRACK_PROG.key)
        self._fetch_track(TRACK_XCP.key)

    def _fetch_track(self, track_key: str) -> None:
        if track_key in self._fetch_workers:
            return
        repo = self.settings.repo_for_track(track_key)
        if not repo:
            return
        token, _ = resolve_effective_token(self.settings)
        self.track_cards[track_key].set_meta_text("同步中...")
        if self.current_track == track_key:
            self.sync_status_lbl.setText(f"正在查询 {repo} ...")

        worker = FetchReleasesWorker(track_key, repo, token, self.settings.github_proxy)
        worker.finishedOk.connect(self._on_fetch_ok)
        worker.failed.connect(self._on_fetch_failed)
        worker.finished.connect(lambda tk=track_key: self._fetch_workers.pop(tk, None))
        self._fetch_workers[track_key] = worker
        worker.start()

    def _on_fetch_ok(self, track_key: str, releases: list, from_cache: bool, msg: str) -> None:
        self.releases_by_track[track_key] = releases
        self.track_from_cache[track_key] = from_cache
        self._log("warn" if from_cache else "ok", msg)

        if releases:
            latest = releases[0].tag_name
            short_tag = latest if len(latest) <= 18 else latest[-16:]
            self.track_cards[track_key].set_meta_text(f"{'缓存 ' if from_cache else ''}{short_tag} ({len(releases)})")
        else:
            self.track_cards[track_key].set_meta_text("无固件发布")

        any_online = any(not self.track_from_cache.get(k, True) and bool(self.releases_by_track.get(k)) for k in ("prog", "xcp"))
        self.header.set_network_status(any_online, "GitHub 已联网" if any_online else "离线缓存模式")

        if self.current_track == track_key:
            self._populate_release_list()
        self._update_selected_summary()

    def _on_fetch_failed(self, track_key: str, err: str) -> None:
        self._log("err", f"[{TRACKS[track_key].title}] {err}")
        self.track_cards[track_key].set_meta_text("离线 / 获取失败")
        if self.current_track == track_key:
            self.sync_status_lbl.setText("获取失败（断网可切换「本地离线烧录」）")
            self._populate_release_list()
        if not any(self.releases_by_track.values()):
            self.header.set_network_status(False, "离线模式")

    # ------------------------------------------------------------------ Local / Offline
    def _restore_last_local_file(self) -> None:
        if self.settings.last_local_file:
            p = Path(self.settings.last_local_file)
            if p.is_file():
                self._set_local_file(str(p), save=False)

    def _browse_local_file(self) -> None:
        start_dir = str(self.selected_local_file.parent) if self.selected_local_file else str(Path.cwd())
        path, _ = QFileDialog.getOpenFileName(
            self,
            "选择 CMFOC 固件文件",
            start_dir,
            "Firmware Files (*.hex *.bin *.elf);;All Files (*)",
        )
        if path:
            self._set_local_file(path)

    def _set_local_file(self, path_str: str, save: bool = True) -> None:
        p = Path(path_str)
        if not p.is_file():
            return
        self.selected_local_file = p
        sha_short = compute_sha256(p)[:12]
        self.drop_zone.set_file(p, sha_short=sha_short)
        if save:
            self.settings.last_local_file = str(p)
            self.settings.save()
        self._log("info", f"已选择本地固件：{p.name} (SHA256: {sha_short}...)")
        self._update_selected_summary()

    def _refresh_cached_list(self) -> None:
        self.cached_list.clear()
        items = list_cached_firmwares()
        self.track_cards[TRACK_LOCAL.key].set_meta_text(f"离线可用 · {len(items)} 缓存")
        if not items:
            placeholder = QListWidgetItem("暂无已下载的缓存固件（联网烧录一次后会自动缓存，断网也可随时重刷）")
            placeholder.setFlags(Qt.NoItemFlags)
            self.cached_list.addItem(placeholder)
            return
        for info in items:
            track_name = "原始固件" if info["track"] == "prog" else ("XCP固件" if info["track"] == "xcp" else info["track"])
            li = QListWidgetItem(f"[{track_name}]  {info['tag']}  ·  {info['name']}  ({info['size']})")
            li.setData(Qt.UserRole, info["path"])
            self.cached_list.addItem(li)

    def _on_cached_item_clicked(self, item: QListWidgetItem) -> None:
        path_str = item.data(Qt.UserRole)
        if path_str:
            self._set_local_file(str(path_str))

    # Global drag-and-drop onto MainWindow
    def dragEnterEvent(self, event: QDragEnterEvent) -> None:  # noqa: N802
        if event.mimeData().hasUrls():
            for url in event.mimeData().urls():
                if url.isLocalFile() and Path(url.toLocalFile()).suffix.lower() in (".hex", ".bin", ".elf"):
                    event.acceptProposedAction()
                    return
        event.ignore()

    def dropEvent(self, event: QDropEvent) -> None:  # noqa: N802
        for url in event.mimeData().urls():
            if url.isLocalFile():
                p = Path(url.toLocalFile())
                if p.suffix.lower() in (".hex", ".bin", ".elf"):
                    self._select_track(TRACK_LOCAL.key)
                    self._set_local_file(str(p))
                    event.acceptProposedAction()
                    return

    # ------------------------------------------------------------------ Actions (Probe / Flash / Reset)
    def _set_busy(self, busy: bool) -> None:
        self._busy = busy
        self.btn_probe.setEnabled(not busy)
        self.btn_reset.setEnabled(not busy)
        self.btn_refresh.setEnabled(not busy)
        self.btn_cancel.setVisible(busy and self._flash_worker is not None)
        self._update_selected_summary()

    def _on_probe_clicked(self) -> None:
        if self._busy:
            return
        self._set_busy(True)
        self.header.set_dap_status("probing", "正在探测 DAPLink...")
        self._log("info", "开始探测 DAPLink (CMSIS-DAP) 与 GD32F527RM...")
        self._probe_worker = ProbeWorker(self.settings)
        self._probe_worker.logSignal.connect(self._log)
        self._probe_worker.doneSignal.connect(self._on_probe_done)
        self._probe_worker.start()

    def _on_probe_done(self, res: ProbeResult) -> None:
        self._probe_worker = None
        self._set_busy(False)
        if res.connected:
            self.header.set_dap_status("connected", f"DAPLink 已连接 · {res.target_name}")
            self._log("ok", res.summary)
        else:
            self.header.set_dap_status("error", "未检测到 DAPLink / 目标")
            self._log("err", res.summary)

    def _on_reset_clicked(self) -> None:
        if self._busy:
            return
        self._set_busy(True)
        self._log("info", "正在通过 DAPLink 复位 GD32F527RM...")
        self._reset_worker = ResetWorker(self.settings)
        self._reset_worker.logSignal.connect(self._log)
        self._reset_worker.doneSignal.connect(self._on_reset_done)
        self._reset_worker.start()

    def _on_reset_done(self, res: FlashResult) -> None:
        self._reset_worker = None
        self._set_busy(False)
        if res.success:
            self._log("ok", res.message)
        else:
            self._log("err", res.message)

    def _on_flash_selected_clicked(self) -> None:
        if self._busy:
            return
        if self.current_track == TRACK_LOCAL.key:
            if not self.selected_local_file or not self.selected_local_file.is_file():
                QMessageBox.warning(self, "未选择固件", "请先选择或拖入本地 .hex / .bin / .elf 固件文件。")
                return
            self._start_flash(local_path=self.selected_local_file)
            return

        rel, asset = self._current_online_selection()
        if not rel or not asset:
            QMessageBox.warning(self, "未选择固件", "请先在列表中选择一个固件版本与镜像文件。")
            return
        self._start_flash(release=rel, asset=asset)

    def _on_auto_latest_clicked(self) -> None:
        if self._busy or self.current_track not in ("prog", "xcp"):
            return
        rels = self._filtered_releases(self.current_track)
        if not rels:
            QMessageBox.warning(self, "暂无版本", "尚未获取到该固件源的 Release 列表，请先点击刷新或检查网络。")
            return
        latest_rel = rels[0]
        board = self.settings.board_variant if self.current_track == TRACK_PROG.key else "ALL"
        asset = latest_rel.preferred_asset(board)
        if not asset:
            QMessageBox.warning(self, "无匹配镜像", f"最新版本 {latest_rel.tag_name} 中未找到可烧录固件。")
            return

        # Sync UI selection to latest
        self.release_list.setCurrentRow(0)
        for i in range(self.asset_combo.count()):
            a: FirmwareAsset = self.asset_combo.itemData(i)
            if a and a.name == asset.name:
                self.asset_combo.setCurrentIndex(i)
                break

        self._log("info", f"一键自动烧录最新固件：{latest_rel.tag_name} -> {asset.name}")
        self._start_flash(release=latest_rel, asset=asset)

    def _start_flash(
        self,
        local_path: Optional[Path] = None,
        release: Optional[FirmwareRelease] = None,
        asset: Optional[FirmwareAsset] = None,
    ) -> None:
        token, _ = resolve_effective_token(self.settings)
        fw_name = asset.name if asset else (local_path.name if local_path else "")
        self._flash_started_at = time.monotonic()
        self._last_flash_stage = "初始化烧录任务"
        self._last_flash_detail = fw_name
        self.gauge.set_progress(2.0, self._last_flash_stage, fw_name, "active")
        self._tick_flash_telemetry()
        self._flash_clock.start()

        self._flash_worker = FlashWorker(
            settings=self.settings,
            local_path=local_path,
            release=release,
            asset=asset,
            token=token,
            bin_base_addr=self.bin_addr_edit.text().strip() or "0x08000000",
        )
        self._flash_worker.logSignal.connect(self._log)
        self._flash_worker.progressSignal.connect(self._on_flash_progress)
        self._flash_worker.doneSignal.connect(self._on_flash_done)
        self._set_busy(True)
        self._flash_worker.start()

    def _on_flash_progress(self, pct: float, stage: str, sub: str) -> None:
        self._last_flash_stage = stage
        self._last_flash_detail = sub
        # Keep short telemetry inside the circle, full detail in the telemetry bar below
        circle_sub = sub.split("·")[0].strip() if "·" in sub else sub
        self.gauge.set_progress(pct, stage, circle_sub, "active")
        self._tick_flash_telemetry()

    def _tick_flash_telemetry(self) -> None:
        if self._flash_started_at is None:
            return
        elapsed = time.monotonic() - self._flash_started_at
        detail = f" · {self._last_flash_detail}" if self._last_flash_detail else ""
        self.flash_telemetry_lbl.setText(f"{self._last_flash_stage}{detail} · {elapsed:.1f}s")

    def _on_flash_done(self, res: FlashResult) -> None:
        self._flash_clock.stop()
        self._flash_started_at = None
        self._flash_worker = None
        self._set_busy(False)
        self._refresh_cached_list()
        if self.current_track in ("prog", "xcp"):
            row = self.release_list.currentRow()
            self._populate_release_list()
            if 0 <= row < self.release_list.count():
                self.release_list.setCurrentRow(row)

        if res.success:
            self.gauge.set_progress(100.0, "烧录并校验成功", f"耗时 {res.elapsed_sec:.1f}s", "success")
            self.flash_telemetry_lbl.setText(f"✓ {res.message}")
            self.header.set_dap_status("connected", "DAPLink 已连接 · 烧录完成")
            self._log("ok", f"★ {res.message}")
        else:
            self.gauge.set_progress(100.0, "烧录失败", "请查看下方终端日志", "error")
            self.flash_telemetry_lbl.setText(f"✕ {res.message}")
            self._log("err", f"✕ {res.message}")

    def _on_cancel_clicked(self) -> None:
        if self._flash_worker:
            self._log("warn", "正在中止当前烧录进程...")
            self._flash_worker.cancel()

    # ------------------------------------------------------------------ Misc handlers
    def _on_refresh_clicked(self) -> None:
        if self.current_track in ("prog", "xcp"):
            self._fetch_track(self.current_track)

    def _on_board_filter_changed(self) -> None:
        self.settings.board_variant = str(self.board_combo.currentData() or "CMFOC31")
        self.settings.save()
        self._on_release_selected(self.release_list.currentRow())

    def _on_prerelease_toggled(self) -> None:
        checked = self.prerelease_chk.isChecked()
        if self.current_track == TRACK_XCP.key:
            self.settings.include_prerelease_xcp = checked
        else:
            self.settings.include_prerelease_prog = checked
        self.settings.save()
        self._populate_release_list()

    def _on_bin_addr_changed(self, text: str) -> None:
        self.settings.bin_base_addr = text.strip() or "0x08000000"
        self.settings.save()
        self._update_selected_summary()

    def _on_settings_clicked(self) -> None:
        dlg = SettingsDialog(self.settings, self)
        if dlg.exec() == SettingsDialog.Accepted:
            self._update_target_badge()
            self._refresh_cached_list()
            self._log("info", "设置已保存，正在重新同步 GitHub 固件列表...")
            self._fetch_all_tracks()

    def _update_target_badge(self) -> None:
        mode = "SRST" if self.settings.reset_mode == "srst_under_reset" else "SOFT"
        self.target_badge.setText(f"SWD {self.settings.swd_speed_khz} kHz · {mode}")

    def _open_current_repo(self) -> None:
        repo = self.settings.repo_for_track(self.current_track)
        if repo:
            QDesktopServices.openUrl(QUrl(f"https://github.com/{repo}/releases"))

    def _copy_log(self) -> None:
        QApplication.clipboard().setText(self.console.toPlainText())
        self._log("info", "日志已复制到剪贴板")

    def _build_update_banner(self) -> QFrame:
        bar = QFrame()
        bar.setObjectName("UpdateBanner")
        bar.setVisible(False)
        lay = QHBoxLayout(bar)
        lay.setContentsMargins(20, 6, 20, 6)
        lay.setSpacing(10)

        self._lbl_update_banner = QLabel("")
        self._lbl_update_banner.setStyleSheet("color: #ecfdf5; font-weight: 700; background: transparent;")
        lay.addWidget(self._lbl_update_banner, 1)

        btn_go = QPushButton("立即升级")
        btn_go.setObjectName("AutoLatestBtn")
        btn_go.setStyleSheet("padding: 4px 12px; font-size: 12px;")
        btn_go.clicked.connect(self._on_update_clicked)
        lay.addWidget(btn_go)

        btn_later = QPushButton("稍后")
        btn_later.setObjectName("GhostBtn")
        btn_later.clicked.connect(self._dismiss_update_banner)
        lay.addWidget(btn_later)
        self._update_banner = bar
        return bar

    def _check_self_update_silent(self) -> None:
        if self._update_worker is not None and self._update_worker.isRunning():
            return
        repo = self.settings.repo_for_track(TRACK_PROG.key)
        self._update_worker = FlasherUpdateCheckWorker(repo=repo, parent=self)
        self._update_worker.finishedOk.connect(self._on_self_update_result)
        self._update_worker.failed.connect(self._on_self_update_silent_err)
        self._update_worker.start()

    def _on_self_update_silent_err(self, err: str) -> None:
        first_line = err.splitlines()[0] if err else "未知错误"
        self._log("info", f"后台检查烧录器更新未成功：{first_line}")

    def _on_self_update_result(self, res: FlasherUpdateCheckResult) -> None:
        self._update_result = res
        if res.update_available and res.latest_release is not None:
            new_ver = res.latest_release.version
            self.header.set_update_available(new_ver)
            if self._dismissed_update_ver != new_ver:
                self._lbl_update_banner.setText(
                    f"🚀 发现 CMFOC Flasher 新版本 v{new_ver}（当前 v{APP_VERSION}），支持一键下载覆盖并自动重启。"
                )
                self._update_banner.setVisible(True)
            self._log("ok", f"发现 CMFOC Flasher 新版本 v{new_ver}（当前 v{APP_VERSION}），点击顶栏按钮即可升级")
        else:
            self.header.set_update_available(None)
            self._update_banner.setVisible(False)

    def _dismiss_update_banner(self) -> None:
        if self._update_result and self._update_result.latest_release:
            self._dismissed_update_ver = self._update_result.latest_release.version
        self._update_banner.setVisible(False)

    def _on_update_clicked(self) -> None:
        repo = self.settings.repo_for_track(TRACK_PROG.key)
        dlg = FlasherUpdateDialog(
            repo=repo,
            initial_result=self._update_result,
            on_apply_update=self._apply_self_update,
            on_result_refreshed=self._on_self_update_result,
            parent=self,
        )
        dlg.exec()

    def _apply_self_update(self, staged_exe: Path) -> bool:
        if self._busy:
            QMessageBox.warning(
                self,
                "烧录进行中",
                "当前正在执行 DAPLink 烧录/探测任务，请等待完成后再执行覆盖更新。",
            )
            return False
        try:
            launch_windows_self_update(staged_exe)
        except Exception as e:
            QMessageBox.critical(self, "启动更新失败", str(e))
            return False
        self._log("ok", "已启动原地覆盖更新脚本，CMFOC Flasher 即将退出并自动重启...")
        app = QApplication.instance()
        if app is not None:
            QTimer.singleShot(120, app.quit)
        return True

    def closeEvent(self, event) -> None:
        if self._update_worker is not None and self._update_worker.isRunning():
            self._update_worker.wait(1000)
        super().closeEvent(event)

    def _log(self, level: str, text: str) -> None:
        ts = datetime.now().strftime("%H:%M:%S")
        colors = {
            "info": "#7dd3fc",
            "ok": "#34d399",
            "warn": "#fbbf24",
            "err": "#fb7185",
            "raw": "#94a3b8",
        }
        tags = {
            "info": "INFO",
            "ok": " OK ",
            "warn": "WARN",
            "err": "ERR ",
            "raw": "OCD ",
        }
        color = colors.get(level, "#94a3b8")
        tag = tags.get(level, "LOG ")
        safe = (
            text.replace("&", "&amp;")
            .replace("<", "&lt;")
            .replace(">", "&gt;")
        )
        html = (
            f'<span style="color:#475569;">[{ts}]</span> '
            f'<span style="color:{color}; font-weight:700;">[{tag}]</span> '
            f'<span style="color:{"#f1f5f9" if level != "raw" else "#94a3b8"};">{safe}</span>'
        )
        self.console.appendHtml(html)
        self.console.moveCursor(QTextCursor.End)
