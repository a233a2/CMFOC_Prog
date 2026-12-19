"""GitHub Releases updater & firmware version checker for CMFOC Studio.

Uses Python standard library only (anonymous HTTPS GitHub REST API — no GitHub
CLI or user login required). Supports:
  - Checking latest CMFOC Studio Windows executable release from GitHub Releases
  - Checking latest CMFOC_Prog firmware version to remind users to flash updates
  - Streaming download with progress callback, cancellation, and SHA256 verification
  - Windows PyInstaller onefile in-place EXE overwrite and clean automatic restart
"""

from __future__ import annotations

import hashlib
import json
import os
import re
import ssl
import subprocess
import sys
import tempfile
import threading
import urllib.error
import urllib.request
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Callable, Dict, List, Optional, Tuple

from . import __version__

DEFAULT_GITHUB_REPO = "a233a2/CMFOC_Prog"
DEFAULT_RELEASES_URL = f"https://github.com/{DEFAULT_GITHUB_REPO}/releases"
GITHUB_API_TIMEOUT_S = 15
DOWNLOAD_TIMEOUT_S = 60

FIRMWARE_EXTS = (".hex", ".bin", ".elf")


@dataclass(frozen=True)
class ReleaseAsset:
    name: str
    size: int
    browser_download_url: str

    @property
    def size_human(self) -> str:
        if self.size < 1024:
            return f"{self.size} B"
        if self.size < 1024 * 1024:
            return f"{self.size / 1024:.1f} KB"
        return f"{self.size / (1024 * 1024):.2f} MB"


@dataclass(frozen=True)
class ReleaseInfo:
    repo: str
    tag_name: str
    version: str
    name: str
    body: str
    published_at: str
    html_url: str
    asset: Optional[ReleaseAsset] = None
    sha256_asset: Optional[ReleaseAsset] = None
    body_sha256: Optional[str] = None

    @property
    def published_short(self) -> str:
        if not self.published_at:
            return "-"
        try:
            dt = datetime.fromisoformat(self.published_at.replace("Z", "+00:00"))
            return dt.strftime("%Y-%m-%d %H:%M")
        except Exception:
            return self.published_at[:16]


@dataclass(frozen=True)
class UpdateCheckResult:
    repo: str
    current_studio_version: str
    latest_studio: Optional[ReleaseInfo]
    latest_firmware: Optional[ReleaseInfo]
    studio_update_available: bool
    checked_at: str

    @property
    def releases_url(self) -> str:
        if self.latest_studio and self.latest_studio.html_url:
            return self.latest_studio.html_url
        if self.latest_firmware and self.latest_firmware.html_url:
            return self.latest_firmware.html_url
        return f"https://github.com/{self.repo}/releases"


@dataclass(frozen=True)
class FirmwareStatus:
    """Comparison outcome between the connected board firmware and GitHub latest."""

    status: str  # "up_to_date" | "outdated" | "ahead" | "mismatch" | "unknown"
    board_version: str
    latest_version: str
    release: Optional[ReleaseInfo] = None

    @property
    def needs_reminder(self) -> bool:
        return self.status in ("outdated", "mismatch")


def is_frozen_exe() -> bool:
    """Return True only when running from a PyInstaller-packaged Windows .exe."""
    return bool(getattr(sys, "frozen", False)) and sys.platform == "win32"


def current_executable_path() -> Path:
    return Path(sys.executable).resolve()


def normalize_version_str(raw: str) -> str:
    """Extract a clean version token such as '1.4.0' or '1.4.0-rc.1' from a tag or string."""
    s = (raw or "").strip()
    m = re.search(r"(\d+\.\d+(?:\.\d+)?(?:[-+][0-9A-Za-z._-]+)?)", s)
    if m:
        return m.group(1)
    return s.lstrip("vV")


def parse_semver(raw: str) -> Optional[Tuple[int, int, int, int, str]]:
    """Parse semantic version into a comparable tuple: (major, minor, patch, is_final, pre).

    Final releases have is_final=1, pre-releases have is_final=0 so 1.4.0 > 1.4.0-rc.1.
    Returns None if the string does not contain a numeric version.
    """
    s = (raw or "").strip()
    m = re.search(r"(\d+)\.(\d+)(?:\.(\d+))?(?:-([0-9A-Za-z._-]+))?", s)
    if not m:
        return None
    major = int(m.group(1))
    minor = int(m.group(2))
    patch = int(m.group(3) or 0)
    pre = m.group(4) or ""
    is_final = 0 if pre else 1
    return (major, minor, patch, is_final, pre)


def compare_versions(a: str, b: str) -> Optional[int]:
    """Compare version strings a and b.

    Returns -1 if a < b, 0 if a == b, +1 if a > b, or None if either cannot be parsed.
    """
    pa = parse_semver(a)
    pb = parse_semver(b)
    if pa is None or pb is None:
        return None
    if pa < pb:
        return -1
    if pa > pb:
        return 1
    return 0


def evaluate_firmware_status(
    board_fw: Optional[str],
    latest_firmware: Optional[ReleaseInfo],
) -> FirmwareStatus:
    """Compare connected board firmware version against latest GitHub firmware release."""
    b_raw = (board_fw or "").strip()
    if not b_raw or latest_firmware is None or not latest_firmware.version:
        return FirmwareStatus(
            status="unknown",
            board_version=normalize_version_str(b_raw) if b_raw else "",
            latest_version=latest_firmware.version if latest_firmware else "",
            release=latest_firmware,
        )

    b_norm = normalize_version_str(b_raw)
    l_norm = normalize_version_str(latest_firmware.version)
    cmp_res = compare_versions(b_norm, l_norm)
    if cmp_res is None:
        status = "up_to_date" if b_norm.lower() == l_norm.lower() else "mismatch"
    elif cmp_res < 0:
        status = "outdated"
    elif cmp_res == 0:
        status = "up_to_date"
    else:
        status = "ahead"

    return FirmwareStatus(
        status=status,
        board_version=b_norm,
        latest_version=l_norm,
        release=latest_firmware,
    )


def compute_sha256(file_path: Path) -> str:
    h = hashlib.sha256()
    with file_path.open("rb") as f:
        while True:
            chunk = f.read(65536)
            if not chunk:
                break
            h.update(chunk)
    return h.hexdigest().lower()


def parse_sha256sums(text: str) -> Dict[str, str]:
    """Parse standard `sha256sum` or PowerShell hash tables into {filename_lower: hex}."""
    mapping: Dict[str, str] = {}
    for line in text.splitlines():
        s = line.strip()
        if not s or s.startswith("#"):
            continue
        parts = s.split()
        if len(parts) >= 2 and re.fullmatch(r"[0-9a-fA-F]{64}", parts[0]):
            fname = parts[-1].lstrip("*").split("/")[-1].split("\\")[-1]
            mapping[fname.lower()] = parts[0].lower()
    return mapping


def extract_sha256_from_body(body: str, asset_name: str) -> Optional[str]:
    """Attempt to extract an asset's SHA256 digest from GitHub Release markdown notes."""
    if not body or not asset_name:
        return None
    target = asset_name.lower()
    lines = body.splitlines()
    for i, line in enumerate(lines):
        if target in line.lower():
            m = re.search(r"\b([0-9a-fA-F]{64})\b", line)
            if m:
                return m.group(1).lower()
            if i + 1 < len(lines):
                m2 = re.search(r"\b([0-9a-fA-F]{64})\b", lines[i + 1])
                if m2:
                    return m2.group(1).lower()
    return None


def _is_studio_exe_name(filename: str) -> bool:
    low = filename.lower()
    if not low.endswith(".exe"):
        return False
    if "flasher" in low:
        return False
    return "studio" in low or "cmfoc_studio" in low or "cmfoc-studio" in low


def _is_sha256_asset_name(filename: str, prefer_studio: bool = False) -> bool:
    low = filename.lower()
    if not ("sha256" in low and low.endswith(".txt")):
        return False
    if prefer_studio and "flasher" in low:
        return False
    return True


def _pick_studio_sha_asset(assets_raw: list) -> Optional[ReleaseAsset]:
    studio_specific: Optional[ReleaseAsset] = None
    generic: Optional[ReleaseAsset] = None
    for a in assets_raw:
        fname = str(a.get("name") or "")
        low = fname.lower()
        if not _is_sha256_asset_name(fname, prefer_studio=True):
            continue
        obj = ReleaseAsset(
            name=fname,
            size=int(a.get("size") or 0),
            browser_download_url=str(a.get("browser_download_url") or ""),
        )
        if "studio" in low:
            studio_specific = obj
        elif generic is None:
            generic = obj
    return studio_specific or generic


def parse_releases_payload(
    raw_releases: list,
    repo: str = DEFAULT_GITHUB_REPO,
    current_version: str = __version__,
) -> UpdateCheckResult:
    """Parse GitHub `/releases` JSON payload into latest Studio and Firmware releases."""
    studio_candidates: List[Tuple[Tuple[int, int, int, int, str], int, ReleaseInfo]] = []
    fw_candidates: List[Tuple[Tuple[int, int, int, int, str], int, ReleaseInfo]] = []
    fallback_fw: Optional[ReleaseInfo] = None

    for idx, item in enumerate(raw_releases):
        if not isinstance(item, dict):
            continue
        if item.get("draft") or item.get("prerelease"):
            continue

        tag = str(item.get("tag_name") or "").strip()
        if not tag:
            continue
        ver_str = normalize_version_str(tag)
        ver_key = parse_semver(ver_str) or (0, 0, 0, 0, ver_str)
        name = str(item.get("name") or tag)
        body = str(item.get("body") or "")
        published_at = str(item.get("published_at") or "")
        html_url = str(item.get("html_url") or f"https://github.com/{repo}/releases/tag/{tag}")
        assets_raw = item.get("assets") or []

        sha_asset = _pick_studio_sha_asset(assets_raw)

        # 1) Studio executable asset
        studio_asset: Optional[ReleaseAsset] = None
        for a in assets_raw:
            fname = str(a.get("name") or "")
            if _is_studio_exe_name(fname):
                studio_asset = ReleaseAsset(
                    name=fname,
                    size=int(a.get("size") or 0),
                    browser_download_url=str(a.get("browser_download_url") or ""),
                )
                break

        if studio_asset is not None:
            # Prefer version embedded in exe filename if tag is e.g. studio-v1.5.0
            exe_ver = normalize_version_str(studio_asset.name)
            effective_ver = exe_ver if parse_semver(exe_ver) is not None else ver_str
            effective_key = parse_semver(effective_ver) or ver_key
            info = ReleaseInfo(
                repo=repo,
                tag_name=tag,
                version=effective_ver,
                name=name,
                body=body,
                published_at=published_at,
                html_url=html_url,
                asset=studio_asset,
                sha256_asset=sha_asset,
                body_sha256=extract_sha256_from_body(body, studio_asset.name),
            )
            studio_candidates.append((effective_key, -idx, info))

        # 2) Firmware assets (.hex / .bin / .elf)
        fw_asset: Optional[ReleaseAsset] = None
        for a in assets_raw:
            fname = str(a.get("name") or "")
            if Path(fname.lower()).suffix in FIRMWARE_EXTS:
                fw_asset = ReleaseAsset(
                    name=fname,
                    size=int(a.get("size") or 0),
                    browser_download_url=str(a.get("browser_download_url") or ""),
                )
                break

        if fw_asset is not None:
            fw_info = ReleaseInfo(
                repo=repo,
                tag_name=tag,
                version=ver_str,
                name=name,
                body=body,
                published_at=published_at,
                html_url=html_url,
                asset=fw_asset,
            )
            fw_candidates.append((ver_key, -idx, fw_info))
        elif fallback_fw is None and not tag.lower().startswith(("studio", "flasher")):
            fallback_fw = ReleaseInfo(
                repo=repo,
                tag_name=tag,
                version=ver_str,
                name=name,
                body=body,
                published_at=published_at,
                html_url=html_url,
                asset=None,
            )

    latest_studio: Optional[ReleaseInfo] = None
    if studio_candidates:
        studio_candidates.sort(key=lambda x: (x[0], x[1]), reverse=True)
        latest_studio = studio_candidates[0][2]

    latest_fw: Optional[ReleaseInfo] = None
    if fw_candidates:
        fw_candidates.sort(key=lambda x: (x[0], x[1]), reverse=True)
        latest_fw = fw_candidates[0][2]
    else:
        latest_fw = fallback_fw

    update_avail = False
    if latest_studio is not None and latest_studio.asset is not None:
        cmp_res = compare_versions(current_version, latest_studio.version)
        if cmp_res is not None:
            update_avail = cmp_res < 0
        else:
            update_avail = normalize_version_str(current_version) != normalize_version_str(latest_studio.version)

    return UpdateCheckResult(
        repo=repo,
        current_studio_version=normalize_version_str(current_version),
        latest_studio=latest_studio,
        latest_firmware=latest_fw,
        studio_update_available=update_avail,
        checked_at=datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
    )


class GitHubStudioUpdater:
    """Anonymous GitHub Releases client for CMFOC Studio self-update."""

    def __init__(
        self,
        repo: str = DEFAULT_GITHUB_REPO,
        current_version: str = __version__,
        timeout: int = GITHUB_API_TIMEOUT_S,
    ) -> None:
        self.repo = repo.strip() or DEFAULT_GITHUB_REPO
        self.current_version = current_version
        self.timeout = timeout
        self._ssl_ctx = ssl.create_default_context()

    def _headers(self, accept: str = "application/vnd.github+json") -> Dict[str, str]:
        return {
            "User-Agent": f"CMFOC-Studio/{self.current_version}",
            "Accept": accept,
            "X-GitHub-Api-Version": "2022-11-28",
        }

    def check_updates(self, per_page: int = 15) -> UpdateCheckResult:
        """Query GitHub Releases anonymously (no gh CLI or login needed)."""
        url = f"https://api.github.com/repos/{self.repo}/releases?per_page={per_page}"
        req = urllib.request.Request(url, headers=self._headers())
        try:
            with urllib.request.urlopen(req, timeout=self.timeout, context=self._ssl_ctx) as resp:
                raw_text = resp.read().decode("utf-8", errors="replace")
            payload = json.loads(raw_text)
            if not isinstance(payload, list):
                raise RuntimeError("GitHub API 返回的数据格式异常。")
            return parse_releases_payload(payload, repo=self.repo, current_version=self.current_version)
        except urllib.error.HTTPError as e:
            raise RuntimeError(self._format_http_error(e)) from e
        except urllib.error.URLError as e:
            raise RuntimeError(f"无法连接 GitHub（请检查网络或系统代理）：{e.reason}") from e
        except Exception as e:
            raise RuntimeError(f"检查更新失败：{e}") from e

    def _format_http_error(self, err: urllib.error.HTTPError) -> str:
        if err.code == 404:
            return (
                f"GitHub 仓库 {self.repo} 返回 404：仓库暂未公开或尚未发布 Release。\n"
                "（说明：公开仓库无需登录 GitHub 或安装 gh CLI 即可直接检查更新）"
            )
        if err.code == 403:
            return "GitHub 匿名 API 触发每小时频率限制 (HTTP 403)，请稍后再试或直接访问 GitHub Releases 页面。"
        return f"GitHub API 请求失败 (HTTP {err.code})。"

    def _fetch_text(self, url: str) -> str:
        req = urllib.request.Request(url, headers={"User-Agent": f"CMFOC-Studio/{self.current_version}"})
        with urllib.request.urlopen(req, timeout=self.timeout, context=self._ssl_ctx) as resp:
            return resp.read().decode("utf-8", errors="replace")

    def download_studio_update(
        self,
        release: ReleaseInfo,
        progress_cb: Optional[Callable[[int, int], None]] = None,
        cancel_event: Optional[threading.Event] = None,
    ) -> Tuple[Path, str, Optional[bool]]:
        """Download Studio .exe to a staging directory and verify SHA256 if published.

        Returns (downloaded_exe_path, actual_sha256, sha_verified) where sha_verified is:
          True  -> matched published SHA256
          None  -> no SHA256 published in this Release
        Raises RuntimeError on network failure, cancellation, or SHA256 mismatch.
        """
        if release.asset is None or not release.asset.browser_download_url:
            raise RuntimeError("该 Release 中未找到可下载的 CMFOC Studio 安装包 (.exe)。")

        asset = release.asset
        stage_dir = Path(tempfile.gettempdir()) / "CMFOC_Studio_Update"
        stage_dir.mkdir(parents=True, exist_ok=True)
        safe_name = re.sub(r"[^A-Za-z0-9._-]+", "_", asset.name) or "CMFOC_Studio_update.exe"
        dest = stage_dir / safe_name
        part = stage_dir / f"{safe_name}.part"

        req = urllib.request.Request(
            asset.browser_download_url,
            headers={"User-Agent": f"CMFOC-Studio/{self.current_version}"},
        )
        try:
            with urllib.request.urlopen(req, timeout=DOWNLOAD_TIMEOUT_S, context=self._ssl_ctx) as resp:
                total = int(resp.headers.get("Content-Length") or asset.size or 0)
                downloaded = 0
                if progress_cb:
                    progress_cb(0, total)
                with part.open("wb") as f:
                    while True:
                        if cancel_event is not None and cancel_event.is_set():
                            raise RuntimeError("已取消下载。")
                        chunk = resp.read(65536)
                        if not chunk:
                            break
                        f.write(chunk)
                        downloaded += len(chunk)
                        if progress_cb:
                            progress_cb(downloaded, total)
            if part.stat().st_size == 0:
                raise RuntimeError("下载的文件为空，请重试。")
            part.replace(dest)
        except Exception:
            try:
                part.unlink(missing_ok=True)
            except OSError:
                pass
            raise

        actual_sha = compute_sha256(dest)
        expected_sha = release.body_sha256

        if expected_sha is None and release.sha256_asset and release.sha256_asset.browser_download_url:
            try:
                sums_text = self._fetch_text(release.sha256_asset.browser_download_url)
                sums = parse_sha256sums(sums_text)
                expected_sha = sums.get(asset.name.lower())
            except Exception:
                expected_sha = None

        verified: Optional[bool] = None
        if expected_sha:
            if expected_sha.lower() != actual_sha:
                try:
                    dest.unlink(missing_ok=True)
                except OSError:
                    pass
                raise RuntimeError(
                    f"SHA256 完整性校验失败！\n"
                    f"期望：{expected_sha[:16]}...\n"
                    f"实际：{actual_sha[:16]}...\n"
                    "已自动删除损坏的下载文件，原程序未受影响。"
                )
            verified = True

        return dest, actual_sha, verified


def _is_dir_writable(directory: Path) -> bool:
    probe = directory / f".cmfoc_write_test_{os.getpid()}.tmp"
    try:
        probe.write_text("ok", encoding="ascii")
        probe.unlink(missing_ok=True)
        return True
    except OSError:
        try:
            probe.unlink(missing_ok=True)
        except OSError:
            pass
        return False


def _ps_single_quote(value: str) -> str:
    return "'" + value.replace("'", "''") + "'"


def build_windows_updater_ps1(
    old_pid: int,
    target_exe: Path,
    staged_exe: Path,
) -> str:
    """Build a self-contained PowerShell script that waits for old_pid, overwrites
    target_exe with staged_exe (with .bak rollback safety), relaunches target_exe,
    and deletes temporary files.
    """
    target_q = _ps_single_quote(str(target_exe))
    staged_q = _ps_single_quote(str(staged_exe))
    bak_q = _ps_single_quote(str(target_exe) + ".bak")
    workdir_q = _ps_single_quote(str(target_exe.parent))

    return f"""$ErrorActionPreference = 'Stop'
$OldPid    = {int(old_pid)}
$TargetExe = {target_q}
$StagedExe = {staged_q}
$BackupExe = {bak_q}
$WorkDir   = {workdir_q}

# 1. Wait for current CMFOC Studio process to exit completely (max 30s)
for ($i = 0; $i -lt 120; $i++) {{
    $proc = Get-Process -Id $OldPid -ErrorAction SilentlyContinue
    if ($null -eq $proc) {{ break }}
    Start-Sleep -Milliseconds 250
}}
Start-Sleep -Milliseconds 400

# 2. Safely overwrite target executable with backup & automatic rollback
$replaced = $false
$lastErr = ''
for ($attempt = 0; $attempt -lt 20; $attempt++) {{
    try {{
        if (Test-Path -LiteralPath $BackupExe) {{
            Remove-Item -LiteralPath $BackupExe -Force -ErrorAction SilentlyContinue
        }}
        if (Test-Path -LiteralPath $TargetExe) {{
            Move-Item -LiteralPath $TargetExe -Destination $BackupExe -Force
        }}
        Move-Item -LiteralPath $StagedExe -Destination $TargetExe -Force
        $replaced = $true
        break
    }} catch {{
        $lastErr = $_.Exception.Message
        if ((-not (Test-Path -LiteralPath $TargetExe)) -and (Test-Path -LiteralPath $BackupExe)) {{
            try {{ Move-Item -LiteralPath $BackupExe -Destination $TargetExe -Force }} catch {{}}
        }}
        Start-Sleep -Milliseconds 400
    }}
}}

if (-not $replaced) {{
    try {{
        Add-Type -AssemblyName System.Windows.Forms
        [System.Windows.Forms.MessageBox]::Show(
            "CMFOC Studio 覆盖更新失败，已保留原程序。`r`n原因：$lastErr",
            "CMFOC Studio 更新失败",
            [System.Windows.Forms.MessageBoxButtons]::OK,
            [System.Windows.Forms.MessageBoxIcon]::Error
        ) | Out-Null
    }} catch {{}}
    exit 1
}}

# 3. Clean stale PyInstaller env vars before relaunching new executable
foreach ($var in @('_MEIPASS2', 'TCL_LIBRARY', 'TK_LIBRARY')) {{
    Remove-Item -Path ("Env:" + $var) -ErrorAction SilentlyContinue
}}

# 4. Relaunch updated CMFOC Studio
Start-Process -FilePath $TargetExe -WorkingDirectory $WorkDir

# 5. Best-effort cleanup of .bak and this helper script
Start-Sleep -Seconds 2
Remove-Item -LiteralPath $BackupExe -Force -ErrorAction SilentlyContinue
Remove-Item -LiteralPath $MyInvocation.MyCommand.Path -Force -ErrorAction SilentlyContinue
"""


def launch_windows_self_update(staged_exe: Path) -> None:
    """Spawn detached PowerShell updater to overwrite current exe and relaunch it.

    Caller must exit the GUI process immediately after this function returns.
    """
    if not is_frozen_exe():
        raise RuntimeError("当前为源码运行模式，不支持原地覆盖可执行文件；请前往 GitHub Releases 下载。")

    target_exe = current_executable_path()
    if not staged_exe.is_file():
        raise RuntimeError(f"更新文件不存在：{staged_exe}")

    script_dir = Path(tempfile.gettempdir()) / "CMFOC_Studio_Update"
    script_dir.mkdir(parents=True, exist_ok=True)
    script_path = script_dir / f"apply_update_{os.getpid()}.ps1"
    script_body = build_windows_updater_ps1(
        old_pid=os.getpid(),
        target_exe=target_exe,
        staged_exe=staged_exe,
    )
    # Write UTF-8 with BOM so Windows PowerShell 5.1 parses Chinese paths & messages reliably
    script_path.write_text(script_body, encoding="utf-8-sig")

    needs_uac = not _is_dir_writable(target_exe.parent)
    creationflags = getattr(subprocess, "CREATE_NO_WINDOW", 0) | getattr(subprocess, "DETACHED_PROCESS", 0)

    if needs_uac:
        # Elevate via UAC when installed inside a protected folder such as Program Files
        ps_args = f"-NoProfile -ExecutionPolicy Bypass -WindowStyle Hidden -File { _ps_single_quote(str(script_path)) }"
        elevate_cmd = (
            f"Start-Process -FilePath 'powershell.exe' -Verb RunAs -WindowStyle Hidden "
            f"-ArgumentList {_ps_single_quote(ps_args)}"
        )
        subprocess.Popen(
            ["powershell.exe", "-NoProfile", "-ExecutionPolicy", "Bypass", "-WindowStyle", "Hidden", "-Command", elevate_cmd],
            creationflags=creationflags,
            close_fds=True,
        )
    else:
        subprocess.Popen(
            [
                "powershell.exe",
                "-NoProfile",
                "-ExecutionPolicy",
                "Bypass",
                "-WindowStyle",
                "Hidden",
                "-File",
                str(script_path),
            ],
            creationflags=creationflags,
            close_fds=True,
        )


def cleanup_leftover_backup() -> None:
    """Remove any leftover `<exe>.bak` from a prior update (best-effort)."""
    if not is_frozen_exe():
        return
    bak = Path(str(current_executable_path()) + ".bak")
    if bak.is_file():
        try:
            bak.unlink(missing_ok=True)
        except OSError:
            pass
