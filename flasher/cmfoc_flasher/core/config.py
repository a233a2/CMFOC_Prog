"""Configuration, track definitions, and OpenOCD discovery for CMFOC Flasher."""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Tuple


APP_NAME = "CMFOC Firmware Flasher"
APP_VERSION = "1.1.0"

IS_FROZEN = bool(getattr(sys, "frozen", False))
PACKAGE_ROOT = Path(__file__).resolve().parent.parent
PROJECT_ROOT = PACKAGE_ROOT.parent
BUNDLE_ROOT = Path(getattr(sys, "_MEIPASS", PROJECT_ROOT)).resolve() if IS_FROZEN else PROJECT_ROOT

if IS_FROZEN:
    _local_app = os.environ.get("LOCALAPPDATA") or str(Path.home() / "AppData" / "Local")
    DATA_ROOT = Path(_local_app) / "CMFOC_Flasher"
else:
    DATA_ROOT = PROJECT_ROOT

CONFIG_DIR = DATA_ROOT / "config"
CACHE_DIR = DATA_ROOT / "cache"
SETTINGS_FILE = CONFIG_DIR / "settings.json"
DEFAULT_TARGET_CFG = BUNDLE_ROOT / "config" / "gd32f527rm.cfg"


@dataclass(frozen=True)
class FirmwareTrack:
    key: str
    title: str
    subtitle: str
    description: str
    default_repo: str
    accent_hex: str
    badge_text: str
    supports_board_filter: bool = False
    default_include_prerelease: bool = False


TRACK_PROG = FirmwareTrack(
    key="prog",
    title="CMFOC_Prog 原始固件",
    subtitle="官方双路 FOC 伺服 · CMFOC Studio",
    description="双路有感/无感闭环控制、反齿槽校准、CAN MIT 协议与 CMFOC Studio 上位机全套生态。",
    default_repo="a233a2/CMFOC_Prog",
    accent_hex="#38bdf8",
    badge_text="OFFICIAL SERVO",
    supports_board_filter=True,
    default_include_prerelease=False,
)

TRACK_XCP = FirmwareTrack(
    key="xcp",
    title="CMFOC_XCP 科研固件",
    subtitle="Simulink External Mode · 实时标定",
    description="MATLAB/Simulink XCP 协议直连、1 kHz 实时信号监测、ABZ + SMO 统一固件与快环调参。",
    default_repo="a233a2/CMFOC_XCP_Simulink",
    accent_hex="#34d399",
    badge_text="SIMULINK XCP",
    supports_board_filter=False,
    default_include_prerelease=True,
)

TRACK_LOCAL = FirmwareTrack(
    key="local",
    title="本地离线烧录",
    subtitle="断网可用 · 拖拽 .hex / .bin / .elf",
    description="无需网络连接，直接选择或拖入本地编译产物，或从历史缓存库中一键重刷任意固件。",
    default_repo="",
    accent_hex="#f59e0b",
    badge_text="OFFLINE / LOCAL",
    supports_board_filter=False,
    default_include_prerelease=False,
)

TRACKS: Dict[str, FirmwareTrack] = {
    TRACK_PROG.key: TRACK_PROG,
    TRACK_XCP.key: TRACK_XCP,
    TRACK_LOCAL.key: TRACK_LOCAL,
}


@dataclass
class AppSettings:
    prog_repo: str = TRACK_PROG.default_repo
    xcp_repo: str = TRACK_XCP.default_repo
    github_token: str = ""
    github_proxy: str = ""  # Optional download acceleration prefix, e.g. https://ghfast.top/
    openocd_path: str = ""
    target_cfg_path: str = ""
    swd_speed_khz: int = 500
    reset_mode: str = "srst_under_reset"  # "srst_under_reset" | "sysresetreq"
    board_variant: str = "CMFOC31"  # "CMFOC31" | "CMFOC30" | "ALL"
    include_prerelease_xcp: bool = True
    include_prerelease_prog: bool = False
    last_local_file: str = ""
    bin_base_addr: str = "0x08000000"
    recent_files: List[str] = field(default_factory=list)

    def repo_for_track(self, track_key: str) -> str:
        if track_key == "prog":
            return self.prog_repo.strip() or TRACK_PROG.default_repo
        if track_key == "xcp":
            return self.xcp_repo.strip() or TRACK_XCP.default_repo
        return ""

    def save(self) -> None:
        CONFIG_DIR.mkdir(parents=True, exist_ok=True)
        SETTINGS_FILE.write_text(
            json.dumps(asdict(self), indent=2, ensure_ascii=False),
            encoding="utf-8",
        )

    @classmethod
    def load(cls) -> "AppSettings":
        if not SETTINGS_FILE.is_file():
            return cls()
        try:
            raw = json.loads(SETTINGS_FILE.read_text(encoding="utf-8"))
            valid_keys = {f.name for f in cls.__dataclass_fields__.values()}
            filtered = {k: v for k, v in raw.items() if k in valid_keys}
            return cls(**filtered)
        except Exception:
            return cls()


def detect_gh_cli_token() -> str:
    """Try reading an active GitHub token from `gh auth token` if installed."""
    gh_exe = shutil.which("gh")
    if not gh_exe:
        return ""
    try:
        creationflags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
        proc = subprocess.run(
            [gh_exe, "auth", "token"],
            capture_output=True,
            text=True,
            timeout=3,
            creationflags=creationflags,
        )
        if proc.returncode == 0:
            token = proc.stdout.strip()
            if token and not token.startswith("error"):
                return token
    except Exception:
        pass
    return ""


def resolve_effective_token(settings: AppSettings) -> Tuple[str, str]:
    """Return (token, source_label)."""
    if settings.github_token.strip():
        return settings.github_token.strip(), "自定义 Token"
    env_token = os.environ.get("GITHUB_TOKEN") or os.environ.get("GH_TOKEN") or ""
    if env_token.strip():
        return env_token.strip(), "环境变量"
    gh_token = detect_gh_cli_token()
    if gh_token:
        return gh_token, "GitHub CLI (gh)"
    return "", "匿名公开访问"


def discover_openocd(custom_path: str = "") -> Tuple[Optional[Path], Optional[Path]]:
    """Locate openocd.exe and its scripts directory.

    Returns (openocd_exe, scripts_dir).
    """
    candidates: List[Path] = []
    if custom_path.strip():
        p = Path(custom_path.strip())
        if p.is_dir():
            candidates.append(p / "bin" / "openocd.exe")
            candidates.append(p / "openocd.exe")
        else:
            candidates.append(p)

    ws_parent = PROJECT_ROOT.parent
    candidates.extend(
        [
            BUNDLE_ROOT / "bundled_openocd" / "bin" / "openocd.exe",
            PROJECT_ROOT / "tools" / "openocd" / "bin" / "openocd.exe",
            ws_parent / ".tools" / "openocd" / "bin" / "openocd.exe",
            ws_parent / "CMFOC3.1" / "CMFOC3_Progrem" / ".tools" / "openocd" / "bin" / "openocd.exe",
            ws_parent / "CMFOC3_LED_Blink_EIDE" / ".tools" / "openocd" / "bin" / "openocd.exe",
        ]
    )

    eide_tools = Path.home() / ".eide" / "tools"
    if eide_tools.is_dir():
        for child in sorted(eide_tools.glob("openocd*")):
            candidates.append(child / "bin" / "openocd.exe")

    path_exe = shutil.which("openocd")
    if path_exe:
        candidates.append(Path(path_exe))

    for exe in candidates:
        if exe and exe.is_file():
            scripts = _infer_scripts_dir(exe)
            return exe.resolve(), scripts
    return None, None


def _infer_scripts_dir(openocd_exe: Path) -> Optional[Path]:
    root = openocd_exe.parent.parent
    for rel in (
        Path("openocd") / "scripts",
        Path("share") / "openocd" / "scripts",
        Path("scripts"),
    ):
        cand = root / rel
        if cand.is_dir():
            return cand.resolve()
    return None


def resolve_target_cfg(custom_path: str = "") -> Optional[Path]:
    if custom_path.strip():
        p = Path(custom_path.strip())
        if p.is_file():
            return p.resolve()
    if DEFAULT_TARGET_CFG.is_file():
        return DEFAULT_TARGET_CFG.resolve()
    ws_parent = PROJECT_ROOT.parent
    for cand in (
        ws_parent / ".eide" / "gd32f527rm.cfg",
        ws_parent / "CMFOC3.1" / "CMFOC3_Progrem" / ".eide" / "gd32f527rm.cfg",
        ws_parent / "CMFOC3_LED_Blink_EIDE" / ".eide" / "gd32f527rm.cfg",
    ):
        if cand.is_file():
            return cand.resolve()
    return None
