"""Offline unit tests for CMFOC Studio GitHub updater & firmware version reminder."""

from __future__ import annotations

import hashlib
import http.server
import socketserver
import sys
import tempfile
import threading
import unittest
from pathlib import Path
from unittest import mock

HOST_DIR = Path(__file__).resolve().parents[1] / "host"
if str(HOST_DIR) not in sys.path:
    sys.path.insert(0, str(HOST_DIR))

from cmfoc_studio.updater import (
    GitHubStudioUpdater,
    ReleaseAsset,
    ReleaseInfo,
    build_windows_updater_ps1,
    compare_versions,
    evaluate_firmware_status,
    extract_sha256_from_body,
    launch_windows_self_update,
    normalize_version_str,
    parse_releases_payload,
    parse_semver,
    parse_sha256sums,
)


class TestUpdaterLogic(unittest.TestCase):
    def test_semver_parse_and_compare(self) -> None:
        self.assertEqual(normalize_version_str("v1.4.0"), "1.4.0")
        self.assertEqual(normalize_version_str("CMFOC_Studio_v1.5.2.exe"), "1.5.2")
        self.assertEqual(compare_versions("1.4.0", "1.5.0"), -1)
        self.assertEqual(compare_versions("v1.4.0", "1.4.0"), 0)
        self.assertEqual(compare_versions("1.5.0", "1.5.0-rc.1"), 1)
        self.assertEqual(compare_versions("1.10.0", "1.9.9"), 1)
        self.assertIsNone(parse_semver("dev-local"))

    def test_parse_releases_payload_separates_studio_and_firmware(self) -> None:
        raw = [
            {
                "tag_name": "v1.6.0-rc.1",
                "name": "Pre-release",
                "draft": False,
                "prerelease": True,
                "published_at": "2026-12-18T10:00:00Z",
                "html_url": "https://github.com/a233a2/CMFOC_Prog/releases/tag/v1.6.0-rc.1",
                "body": "RC",
                "assets": [
                    {
                        "name": "CMFOC_Studio_v1.6.0-rc.1.exe",
                        "size": 50_000_000,
                        "browser_download_url": "https://example.invalid/studio-rc.exe",
                    }
                ],
            },
            {
                "tag_name": "studio-v1.5.0",
                "name": "CMFOC Studio v1.5.0",
                "draft": False,
                "prerelease": False,
                "published_at": "2026-12-17T08:00:00Z",
                "html_url": "https://github.com/a233a2/CMFOC_Prog/releases/tag/studio-v1.5.0",
                "body": "Added GitHub auto-updater",
                "assets": [
                    {
                        "name": "CMFOC_Flasher_v1.1.0.exe",
                        "size": 20_000_000,
                        "browser_download_url": "https://example.invalid/flasher.exe",
                    },
                    {
                        "name": "CMFOC_Studio_v1.5.0.exe",
                        "size": 48_000_000,
                        "browser_download_url": "https://example.invalid/studio-150.exe",
                    },
                    {
                        "name": "CMFOC_Studio_v1.5.0_SHA256SUMS.txt",
                        "size": 120,
                        "browser_download_url": "https://example.invalid/studio-150-sha.txt",
                    },
                ],
            },
            {
                "tag_name": "v1.4.2",
                "name": "CMFOC_Prog v1.4.2 Firmware",
                "draft": False,
                "prerelease": False,
                "published_at": "2026-12-16T08:00:00Z",
                "html_url": "https://github.com/a233a2/CMFOC_Prog/releases/tag/v1.4.2",
                "body": "Firmware bugfixes",
                "assets": [
                    {
                        "name": "CMFOC31_Release_v1.4.2.hex",
                        "size": 300_000,
                        "browser_download_url": "https://example.invalid/fw-142.hex",
                    }
                ],
            },
        ]

        res = parse_releases_payload(raw, repo="a233a2/CMFOC_Prog", current_version="1.4.0")
        self.assertTrue(res.studio_update_available)
        self.assertIsNotNone(res.latest_studio)
        assert res.latest_studio is not None
        self.assertEqual(res.latest_studio.version, "1.5.0")
        self.assertEqual(res.latest_studio.asset.name, "CMFOC_Studio_v1.5.0.exe")
        self.assertIsNotNone(res.latest_studio.sha256_asset)
        assert res.latest_studio.sha256_asset is not None
        self.assertEqual(res.latest_studio.sha256_asset.name, "CMFOC_Studio_v1.5.0_SHA256SUMS.txt")

        self.assertIsNotNone(res.latest_firmware)
        assert res.latest_firmware is not None
        self.assertEqual(res.latest_firmware.version, "1.4.2")
        self.assertEqual(res.latest_firmware.asset.name, "CMFOC31_Release_v1.4.2.hex")

    def test_firmware_status_evaluation(self) -> None:
        fw_rel = ReleaseInfo(
            repo="a233a2/CMFOC_Prog",
            tag_name="v1.4.0",
            version="1.4.0",
            name="v1.4.0",
            body="",
            published_at="2026-12-16T00:00:00Z",
            html_url="https://github.com/a233a2/CMFOC_Prog/releases/tag/v1.4.0",
        )
        st_old = evaluate_firmware_status("1.3.0", fw_rel)
        self.assertEqual(st_old.status, "outdated")
        self.assertTrue(st_old.needs_reminder)

        st_same = evaluate_firmware_status("1.4.0", fw_rel)
        self.assertEqual(st_same.status, "up_to_date")
        self.assertFalse(st_same.needs_reminder)

        st_ahead = evaluate_firmware_status("1.5.0", fw_rel)
        self.assertEqual(st_ahead.status, "ahead")
        self.assertFalse(st_ahead.needs_reminder)

        st_custom = evaluate_firmware_status("custom-dev", fw_rel)
        self.assertEqual(st_custom.status, "mismatch")
        self.assertTrue(st_custom.needs_reminder)

    def test_sha256_parsing_and_body_extraction(self) -> None:
        digest = "a" * 64
        sums = parse_sha256sums(f"# comment\n{digest}  CMFOC_Studio_v1.5.0.exe\n")
        self.assertEqual(sums["cmfoc_studio_v1.5.0.exe"], digest)

        body = f"### Assets\n- `CMFOC_Studio_v1.5.0.exe` SHA256: `{digest}`\n"
        self.assertEqual(extract_sha256_from_body(body, "CMFOC_Studio_v1.5.0.exe"), digest)

    def test_download_with_local_http_and_sha256_verification(self) -> None:
        payload = b"MZ-FAKE-STUDIO-EXE-BINARY-CONTENT" * 1024
        good_sha = hashlib.sha256(payload).hexdigest()
        bad_sha = "0" * 64

        with tempfile.TemporaryDirectory() as td:
            td_path = Path(td)
            (td_path / "CMFOC_Studio_v1.5.0.exe").write_bytes(payload)
            (td_path / "SHA256SUMS.txt").write_text(f"{good_sha}  CMFOC_Studio_v1.5.0.exe\n", encoding="ascii")
            (td_path / "BAD_SHA256SUMS.txt").write_text(f"{bad_sha}  CMFOC_Studio_v1.5.0.exe\n", encoding="ascii")

            class QuietHandler(http.server.SimpleHTTPRequestHandler):
                def __init__(self, *args, **kwargs):
                    super().__init__(*args, directory=str(td_path), **kwargs)

                def log_message(self, format, *args):
                    pass

            with socketserver.TCPServer(("127.0.0.1", 0), QuietHandler) as httpd:
                port = httpd.server_address[1]
                t = threading.Thread(target=httpd.serve_forever, daemon=True)
                t.start()
                try:
                    updater = GitHubStudioUpdater(current_version="1.4.0")
                    rel_ok = ReleaseInfo(
                        repo="a233a2/CMFOC_Prog",
                        tag_name="v1.5.0",
                        version="1.5.0",
                        name="v1.5.0",
                        body="",
                        published_at="",
                        html_url="",
                        asset=ReleaseAsset(
                            name="CMFOC_Studio_v1.5.0.exe",
                            size=len(payload),
                            browser_download_url=f"http://127.0.0.1:{port}/CMFOC_Studio_v1.5.0.exe",
                        ),
                        sha256_asset=ReleaseAsset(
                            name="SHA256SUMS.txt",
                            size=100,
                            browser_download_url=f"http://127.0.0.1:{port}/SHA256SUMS.txt",
                        ),
                    )
                    prog_calls = []
                    dest, actual_sha, verified = updater.download_studio_update(
                        rel_ok, progress_cb=lambda d, tot: prog_calls.append((d, tot))
                    )
                    self.assertTrue(dest.is_file())
                    self.assertEqual(actual_sha, good_sha)
                    self.assertTrue(verified)
                    self.assertGreaterEqual(len(prog_calls), 1)
                    dest.unlink(missing_ok=True)

                    rel_bad = ReleaseInfo(
                        repo="a233a2/CMFOC_Prog",
                        tag_name="v1.5.0",
                        version="1.5.0",
                        name="v1.5.0",
                        body="",
                        published_at="",
                        html_url="",
                        asset=rel_ok.asset,
                        sha256_asset=ReleaseAsset(
                            name="BAD_SHA256SUMS.txt",
                            size=100,
                            browser_download_url=f"http://127.0.0.1:{port}/BAD_SHA256SUMS.txt",
                        ),
                    )
                    with self.assertRaises(RuntimeError) as ctx:
                        updater.download_studio_update(rel_bad)
                    self.assertIn("SHA256", str(ctx.exception))
                finally:
                    httpd.shutdown()

    def test_windows_updater_script_generation_and_source_guard(self) -> None:
        target = Path(r"D:\桌面\O'Brien 工具\CMFOC_Studio.exe")
        staged = Path(r"C:\Temp\CMFOC_Studio_v1.5.0.exe")
        script = build_windows_updater_ps1(old_pid=4242, target_exe=target, staged_exe=staged)

        self.assertIn("$OldPid    = 4242", script)
        self.assertIn("O''Brien 工具", script)
        self.assertIn("_MEIPASS2", script)
        self.assertIn("Move-Item -LiteralPath $TargetExe -Destination $BackupExe -Force", script)
        self.assertIn("Start-Process -FilePath $TargetExe -WorkingDirectory $WorkDir", script)

        # In source mode (non-frozen), self-update must refuse to overwrite python.exe
        with mock.patch("cmfoc_studio.updater.is_frozen_exe", return_value=False):
            with self.assertRaises(RuntimeError):
                launch_windows_self_update(staged)


class TestFlasherSelfUpdater(unittest.TestCase):
    def test_parse_flasher_releases_ignores_studio_and_picks_flasher(self) -> None:
        flasher_dir = Path(__file__).resolve().parents[1] / "flasher"
        if str(flasher_dir) not in sys.path:
            sys.path.insert(0, str(flasher_dir))
        from cmfoc_flasher.core.self_updater import (
            build_windows_updater_ps1 as build_flasher_ps1,
            parse_flasher_releases_payload,
        )

        raw = [
            {
                "tag_name": "v1.4.0",
                "name": "CMFOC_Prog v1.4.0",
                "draft": False,
                "prerelease": False,
                "published_at": "2026-12-18T10:00:00Z",
                "html_url": "https://github.com/a233a2/CMFOC_Prog/releases/tag/v1.4.0",
                "body": "Studio + Firmware",
                "assets": [
                    {
                        "name": "CMFOC_Studio_v1.4.0.exe",
                        "size": 60_000_000,
                        "browser_download_url": "https://example.invalid/studio.exe",
                    }
                ],
            },
            {
                "tag_name": "flasher-v1.1.0",
                "name": "CMFOC Flasher v1.1.0",
                "draft": False,
                "prerelease": False,
                "published_at": "2026-12-18T09:00:00Z",
                "html_url": "https://github.com/a233a2/CMFOC_Prog/releases/tag/flasher-v1.1.0",
                "body": "Flasher update",
                "assets": [
                    {
                        "name": "CMFOC_Flasher_v1.1.0.exe",
                        "size": 30_000_000,
                        "browser_download_url": "https://example.invalid/flasher-110.exe",
                    },
                    {
                        "name": "CMFOC_Flasher_v1.1.0_SHA256SUMS.txt",
                        "size": 100,
                        "browser_download_url": "https://example.invalid/flasher-110-sha.txt",
                    },
                ],
            },
        ]

        res = parse_flasher_releases_payload(raw, current_version="1.0.0")
        self.assertTrue(res.update_available)
        self.assertIsNotNone(res.latest_release)
        assert res.latest_release is not None
        self.assertEqual(res.latest_release.version, "1.1.0")
        self.assertEqual(res.latest_release.asset.name, "CMFOC_Flasher_v1.1.0.exe")
        self.assertIsNotNone(res.latest_release.sha256_asset)
        assert res.latest_release.sha256_asset is not None
        self.assertEqual(res.latest_release.sha256_asset.name, "CMFOC_Flasher_v1.1.0_SHA256SUMS.txt")

        ps1 = build_flasher_ps1(9999, Path(r"D:\工具\CMFOC_Flasher.exe"), Path(r"C:\Temp\new.exe"))
        self.assertIn("$OldPid    = 9999", ps1)
        self.assertIn("_MEIPASS2", ps1)


if __name__ == "__main__":
    unittest.main()
