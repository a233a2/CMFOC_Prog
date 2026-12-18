"""GitHub Releases client with local cache, private-repo asset support, and SHA256 verification."""

from __future__ import annotations

import hashlib
import json
import re
import ssl
import urllib.error
import urllib.request
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Callable, Dict, List, Optional, Tuple

from .config import APP_VERSION, CACHE_DIR

FLASHABLE_EXTS = (".hex", ".bin", ".elf")
EXT_PRIORITY = {".hex": 0, ".bin": 1, ".elf": 2}


@dataclass
class FirmwareAsset:
    name: str
    size: int
    browser_download_url: str
    api_url: str
    asset_id: int
    ext: str
    board_hint: str = ""  # "CMFOC31", "CMFOC30", or ""
    local_cache_path: Optional[Path] = None

    @property
    def is_cached(self) -> bool:
        return bool(self.local_cache_path and self.local_cache_path.is_file() and self.local_cache_path.stat().st_size > 0)

    @property
    def size_human(self) -> str:
        if self.size < 1024:
            return f"{self.size} B"
        if self.size < 1024 * 1024:
            return f"{self.size / 1024:.1f} KB"
        return f"{self.size / (1024 * 1024):.2f} MB"


@dataclass
class FirmwareRelease:
    track_key: str
    repo: str
    tag_name: str
    name: str
    body: str
    published_at: str
    prerelease: bool
    html_url: str
    assets: List[FirmwareAsset] = field(default_factory=list)
    sha256_asset: Optional[FirmwareAsset] = None

    @property
    def published_short(self) -> str:
        if not self.published_at:
            return "-"
        try:
            dt = datetime.fromisoformat(self.published_at.replace("Z", "+00:00"))
            return dt.strftime("%Y-%m-%d %H:%M")
        except Exception:
            return self.published_at[:16]

    def filter_assets(self, board_variant: str = "ALL") -> List[FirmwareAsset]:
        if board_variant in ("", "ALL"):
            return list(self.assets)
        matched = [a for a in self.assets if a.board_hint == board_variant]
        return matched if matched else list(self.assets)

    def preferred_asset(self, board_variant: str = "ALL") -> Optional[FirmwareAsset]:
        candidates = self.filter_assets(board_variant)
        if not candidates:
            return None
        candidates.sort(key=lambda a: (EXT_PRIORITY.get(a.ext, 9), a.name))
        return candidates[0]


def _detect_board_hint(filename: str) -> str:
    upper = filename.upper()
    if "CMFOC31" in upper or "CM31" in upper:
        return "CMFOC31"
    if "CMFOC30" in upper or "CM30" in upper:
        return "CMFOC30"
    return ""


def _safe_segment(text: str) -> str:
    return re.sub(r"[^A-Za-z0-9._-]+", "_", text.strip()) or "unknown"


def firmware_cache_path(track_key: str, tag_name: str, filename: str) -> Path:
    return CACHE_DIR / "firmware" / _safe_segment(track_key) / _safe_segment(tag_name) / filename


def releases_meta_cache_path(track_key: str) -> Path:
    return CACHE_DIR / f"releases_{_safe_segment(track_key)}.json"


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
    mapping: Dict[str, str] = {}
    for line in text.splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.split()
        if len(parts) >= 2 and re.fullmatch(r"[0-9a-fA-F]{64}", parts[0]):
            fname = parts[-1].lstrip("*").split("/")[-1]
            mapping[fname] = parts[0].lower()
    return mapping


def _build_ssl_context() -> ssl.SSLContext:
    return ssl.create_default_context()


def _parse_releases_json(raw_list: list, track_key: str, repo: str) -> List[FirmwareRelease]:
    releases: List[FirmwareRelease] = []
    for item in raw_list:
        if not isinstance(item, dict) or item.get("draft"):
            continue
        tag = str(item.get("tag_name") or "")
        assets_raw = item.get("assets") or []
        fw_assets: List[FirmwareAsset] = []
        sha_asset: Optional[FirmwareAsset] = None

        for a in assets_raw:
            fname = str(a.get("name") or "")
            lower = fname.lower()
            ext = Path(lower).suffix
            asset_obj = FirmwareAsset(
                name=fname,
                size=int(a.get("size") or 0),
                browser_download_url=str(a.get("browser_download_url") or ""),
                api_url=str(a.get("url") or ""),
                asset_id=int(a.get("id") or 0),
                ext=ext,
                board_hint=_detect_board_hint(fname),
                local_cache_path=firmware_cache_path(track_key, tag, fname),
            )
            if "sha256" in lower and lower.endswith(".txt"):
                sha_asset = asset_obj
            elif ext in FLASHABLE_EXTS:
                fw_assets.append(asset_obj)

        if not fw_assets:
            continue

        fw_assets.sort(key=lambda x: (EXT_PRIORITY.get(x.ext, 9), x.name))
        releases.append(
            FirmwareRelease(
                track_key=track_key,
                repo=repo,
                tag_name=tag,
                name=str(item.get("name") or tag),
                body=str(item.get("body") or ""),
                published_at=str(item.get("published_at") or ""),
                prerelease=bool(item.get("prerelease")),
                html_url=str(item.get("html_url") or ""),
                assets=fw_assets,
                sha256_asset=sha_asset,
            )
        )
    return releases


class GitHubFirmwareClient:
    """Fetches GitHub Releases and downloads firmware images with offline cache fallback."""

    def __init__(self, token: str = "", proxy_prefix: str = "", timeout: int = 20):
        self.token = token.strip()
        self.proxy_prefix = proxy_prefix.strip()
        self.timeout = timeout
        self._ssl_ctx = _build_ssl_context()

    def _headers(self, accept: str = "application/vnd.github+json") -> Dict[str, str]:
        hdrs = {
            "User-Agent": f"CMFOC-Flasher/{APP_VERSION}",
            "Accept": accept,
            "X-GitHub-Api-Version": "2022-11-28",
        }
        if self.token:
            hdrs["Authorization"] = f"Bearer {self.token}"
        return hdrs

    def fetch_releases(
        self,
        track_key: str,
        repo: str,
        per_page: int = 30,
    ) -> Tuple[List[FirmwareRelease], bool, str]:
        """Fetch releases from GitHub API; fallback to cached metadata if offline.

        Returns (releases, from_cache, note_message).
        """
        url = f"https://api.github.com/repos/{repo}/releases?per_page={per_page}"
        req = urllib.request.Request(url, headers=self._headers())
        meta_path = releases_meta_cache_path(track_key)

        try:
            with urllib.request.urlopen(req, timeout=self.timeout, context=self._ssl_ctx) as resp:
                raw_text = resp.read().decode("utf-8", errors="replace")
            raw_list = json.loads(raw_text)
            CACHE_DIR.mkdir(parents=True, exist_ok=True)
            meta_path.write_text(
                json.dumps({"repo": repo, "releases": raw_list}, ensure_ascii=False, indent=2),
                encoding="utf-8",
            )
            releases = _parse_releases_json(raw_list, track_key, repo)
            return releases, False, f"已从 GitHub ({repo}) 同步 {len(releases)} 个固件版本"
        except urllib.error.HTTPError as e:
            err_msg = self._format_http_error(e, repo)
            cached = self._load_cached_releases(track_key, repo)
            if cached is not None:
                return cached, True, f"{err_msg}；已加载本地离线缓存（{len(cached)} 个版本）"
            raise RuntimeError(err_msg) from e
        except Exception as e:
            cached = self._load_cached_releases(track_key, repo)
            if cached is not None:
                return cached, True, f"网络不可用（{e}）；已自动切换至本地离线缓存（{len(cached)} 个版本）"
            raise RuntimeError(f"无法连接 GitHub ({repo})：{e}") from e

    def _format_http_error(self, err: urllib.error.HTTPError, repo: str) -> str:
        if err.code == 404:
            if not self.token:
                return f"仓库 {repo} 返回 404（若为私有仓库，请在设置中配置 GitHub Token 或先登录 gh CLI）"
            return f"仓库 {repo} 不存在或当前 Token 无访问权限 (HTTP 404)"
        if err.code == 403:
            return "GitHub API 触发频率限制或权限不足 (HTTP 403)，建议在设置中配置 GitHub Token"
        if err.code == 401:
            return "GitHub Token 无效或已过期 (HTTP 401)"
        return f"GitHub API 请求失败 (HTTP {err.code})"

    def _load_cached_releases(self, track_key: str, repo: str) -> Optional[List[FirmwareRelease]]:
        meta_path = releases_meta_cache_path(track_key)
        if not meta_path.is_file():
            return None
        try:
            payload = json.loads(meta_path.read_text(encoding="utf-8"))
            raw_list = payload.get("releases") if isinstance(payload, dict) else payload
            if isinstance(raw_list, list):
                return _parse_releases_json(raw_list, track_key, repo)
        except Exception:
            return None
        return None

    def _apply_proxy(self, url: str) -> str:
        if not self.proxy_prefix:
            return url
        prefix = self.proxy_prefix.rstrip("/") + "/"
        if url.startswith(prefix):
            return url
        return prefix + url

    def _download_bytes_to_file(
        self,
        asset: FirmwareAsset,
        dest: Path,
        progress_cb: Optional[Callable[[int, int], None]] = None,
    ) -> Path:
        dest.parent.mkdir(parents=True, exist_ok=True)
        tmp_path = dest.with_suffix(dest.suffix + ".part")

        # Try browser_download_url (with optional proxy) first if no token is required,
        # or API octet-stream endpoint when authenticated (works for both public and private repos).
        attempts: List[Tuple[str, Dict[str, str]]] = []
        if self.token and asset.api_url:
            attempts.append((asset.api_url, self._headers(accept="application/octet-stream")))
        if asset.browser_download_url:
            if self.proxy_prefix:
                attempts.append((self._apply_proxy(asset.browser_download_url), {"User-Agent": f"CMFOC-Flasher/{APP_VERSION}"}))
            attempts.append((asset.browser_download_url, {"User-Agent": f"CMFOC-Flasher/{APP_VERSION}"}))

        last_err: Optional[Exception] = None
        for url, headers in attempts:
            try:
                req = urllib.request.Request(url, headers=headers)
                with urllib.request.urlopen(req, timeout=max(self.timeout, 30), context=self._ssl_ctx) as resp:
                    total = int(resp.headers.get("Content-Length") or asset.size or 0)
                    downloaded = 0
                    with tmp_path.open("wb") as f:
                        while True:
                            chunk = resp.read(32768)
                            if not chunk:
                                break
                            f.write(chunk)
                            downloaded += len(chunk)
                            if progress_cb:
                                progress_cb(downloaded, total)
                tmp_path.replace(dest)
                return dest
            except Exception as e:
                last_err = e
                if tmp_path.exists():
                    try:
                        tmp_path.unlink()
                    except OSError:
                        pass
        raise RuntimeError(f"下载 {asset.name} 失败：{last_err}")

    def download_firmware(
        self,
        release: FirmwareRelease,
        asset: FirmwareAsset,
        force: bool = False,
        progress_cb: Optional[Callable[[int, int], None]] = None,
    ) -> Tuple[Path, str, Optional[bool]]:
        """Download firmware asset (or reuse cache) and verify SHA256 if SHA256SUMS.txt exists.

        Returns (local_path, sha256_hex, verified_status) where verified_status is:
          True  -> matched SHA256SUMS.txt
          False -> mismatch (raises RuntimeError before returning)
          None  -> no SHA256SUMS.txt available for this release/asset
        """
        dest = firmware_cache_path(release.track_key, release.tag_name, asset.name)
        if not force and dest.is_file() and dest.stat().st_size > 0:
            if progress_cb:
                sz = dest.stat().st_size
                progress_cb(sz, sz)
        else:
            self._download_bytes_to_file(asset, dest, progress_cb=progress_cb)

        actual_sha = compute_sha256(dest)
        verified: Optional[bool] = None

        if release.sha256_asset:
            sha_dest = firmware_cache_path(release.track_key, release.tag_name, release.sha256_asset.name)
            try:
                if not sha_dest.is_file() or force:
                    self._download_bytes_to_file(release.sha256_asset, sha_dest)
                sums = parse_sha256sums(sha_dest.read_text(encoding="utf-8", errors="replace"))
                expected = sums.get(asset.name)
                if expected:
                    if expected != actual_sha:
                        dest.unlink(missing_ok=True)
                        raise RuntimeError(
                            f"SHA256 校验失败！期望 {expected[:12]}...，实际 {actual_sha[:12]}...，已删除损坏文件。"
                        )
                    verified = True
            except RuntimeError:
                raise
            except Exception:
                verified = None

        asset.local_cache_path = dest
        return dest, actual_sha, verified


def list_cached_firmwares() -> List[Dict[str, str]]:
    """Scan local cache directory for all previously downloaded firmware files."""
    fw_root = CACHE_DIR / "firmware"
    items: List[Dict[str, str]] = []
    if not fw_root.is_dir():
        return items
    for path in sorted(fw_root.rglob("*"), key=lambda p: p.stat().st_mtime if p.is_file() else 0, reverse=True):
        if not path.is_file() or path.suffix.lower() not in FLASHABLE_EXTS:
            continue
        rel = path.relative_to(fw_root)
        parts = rel.parts
        track = parts[0] if len(parts) >= 3 else "local"
        tag = parts[1] if len(parts) >= 3 else "-"
        items.append(
            {
                "track": track,
                "tag": tag,
                "name": path.name,
                "path": str(path),
                "size": f"{path.stat().st_size / 1024:.1f} KB",
            }
        )
    return items
