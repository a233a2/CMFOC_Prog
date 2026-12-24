"""OpenOCD CMSIS-DAP (DAPLink) probing and flashing engine for GD32F527RM."""

from __future__ import annotations

import os
import re
import shutil
import stat
import subprocess
import tempfile
import threading
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, List, Optional

from .config import discover_openocd, resolve_target_cfg


@dataclass
class ProbeResult:
    connected: bool
    adapter_name: str = ""
    target_name: str = "GD32F527RM"
    dpidr: str = ""
    flash_info: str = ""
    summary: str = ""
    raw_log: str = ""


@dataclass
class FlashResult:
    success: bool
    message: str
    elapsed_sec: float = 0.0
    raw_log: str = ""


LogCallback = Callable[[str, str], None]  # (level: "info"|"ok"|"warn"|"err"|"raw", text)
ProgressCallback = Callable[[float, str, str], None]  # (percent 0..100, stage_label, detail_text)


def estimate_firmware_flash_bytes(fw_path: Path) -> int:
    """Estimate actual Flash payload bytes for .hex / .bin / .elf images."""
    ext = fw_path.suffix.lower()
    try:
        if ext == ".bin":
            return fw_path.stat().st_size
        if ext == ".hex":
            total = 0
            with fw_path.open("r", encoding="ascii", errors="ignore") as f:
                for line in f:
                    if len(line) >= 11 and line[0] == ":" and line[7:9] == "00":
                        total += int(line[1:3], 16)
            return total
    except Exception:
        pass
    return 0


class _GD32FlashProgressParser:
    """Parses OpenOCD GD32F527RM erase/block-write/verify lines into smooth real-time progress."""

    _RE_ERASE_RANGE = re.compile(r"sector erase\s*\(\s*(\d+)\s+to\s+(\d+)\s*\)", re.IGNORECASE)
    _RE_ERASE_SEC = re.compile(r"sector erase\s+(\d+)\b", re.IGNORECASE)
    _RE_WORDS_TOTAL = re.compile(r"words to be pro?grammed\s*=\s*0x([0-9a-fA-F]+)", re.IGNORECASE)
    _RE_BLOCK_COUNT = re.compile(r"Flash block write\s*\.\.\.\s*count\s*=\s*0x([0-9a-fA-F]+)", re.IGNORECASE)
    _RE_WROTE_SUMMARY = re.compile(
        r"wrote\s+(\d+)\s+bytes\s+from\s+file\s+.+?\s+in\s+([0-9.]+)s\s*\(([^)]+)\)",
        re.IGNORECASE,
    )

    def __init__(self, image_bytes: int, progress_cb: Optional[ProgressCallback]):
        import time

        self._time = time
        self._cb = progress_cb
        self._image_words = (image_bytes + 3) // 4 if image_bytes > 0 else 0
        self._total_words = self._image_words
        self._section_base_words = 0
        self._erase_first: Optional[int] = None
        self._erase_last: Optional[int] = None
        self._write_t0: Optional[float] = None
        self._last_pct = 0.0
        self._last_count: Optional[int] = None

    def _emit(self, pct: float, stage: str, detail: str = "") -> None:
        if not self._cb:
            return
        pct = max(self._last_pct, min(99.5, float(pct)))
        self._last_pct = pct
        self._cb(pct, stage, detail)

    def feed(self, line: str) -> None:
        if not self._cb:
            return
        low = line.lower()

        if "cmsis-dap: interface ready" in low:
            self._emit(10.0, "DAPLink 已就绪", "正在探测 SWD 目标芯片...")
            return

        if "swd dpidr" in low or "cortex-m" in low:
            self._emit(14.0, "已识别 GD32F527RM", "准备连接并擦写 Flash...")
            return

        if "programming started" in low or "auto erase enabled" in low:
            self._emit(16.0, "开始编程 Flash", "准备擦除目标扇区...")
            return

        m_range = self._RE_ERASE_RANGE.search(line)
        if m_range:
            self._erase_first = int(m_range.group(1))
            self._erase_last = int(m_range.group(2))
            total_sec = max(1, self._erase_last - self._erase_first + 1)
            self._emit(18.0, "正在擦除 Flash", f"扇区 {self._erase_first}→{self._erase_last} (共 {total_sec} 个)")
            return

        if "flash erase" in low:
            if "finished" in low:
                self._emit(28.0, "擦除完成 · 开始写入", "准备块写入 Flash...")
                return
            m_sec = self._RE_ERASE_SEC.search(line)
            if m_sec and self._erase_first is not None and self._erase_last is not None:
                sec = int(m_sec.group(1))
                total_sec = max(1, self._erase_last - self._erase_first + 1)
                done_sec = max(1, min(total_sec, sec - self._erase_first + 1))
                pct = 18.0 + (done_sec / total_sec) * 10.0
                self._emit(pct, "正在擦除 Flash", f"扇区 {done_sec}/{total_sec}")
                return

        m_tot = self._RE_WORDS_TOTAL.search(line)
        if m_tot:
            words = int(m_tot.group(1), 16)
            if words > 0:
                self._total_words = max(self._image_words, words)
                if self._write_t0 is None:
                    self._write_t0 = self._time.monotonic()
                total_kb = (self._total_words * 4) / 1024.0
                self._emit(28.5, "正在写入 Flash", f"0.0 / {total_kb:.1f} KB")
            return

        m_cnt = self._RE_BLOCK_COUNT.search(line)
        if m_cnt:
            rem_words = int(m_cnt.group(1), 16)
            now = self._time.monotonic()
            if self._write_t0 is None:
                self._write_t0 = now
            # Handle rare multi-segment writes if count jumps upward
            if self._last_count is not None and rem_words > self._last_count + 256:
                self._section_base_words = max(self._section_base_words, self._total_words - self._last_count)
                self._total_words = max(self._total_words, self._section_base_words + rem_words)
            if self._total_words < rem_words:
                self._total_words = rem_words
            self._last_count = rem_words

            if self._total_words > 0:
                written_words = max(0, min(self._total_words, self._total_words - rem_words))
                ratio = written_words / self._total_words
                pct = 28.0 + ratio * 60.0  # Smooth 28% -> 88%
                written_kb = (written_words * 4) / 1024.0
                total_kb = (self._total_words * 4) / 1024.0
                dt = max(0.15, now - self._write_t0)
                kbps = written_kb / dt
                if kbps > 0.5 and written_words > 0:
                    rem_sec = max(0.0, (total_kb - written_kb) / kbps)
                    eta = f" · 约 {rem_sec:.0f}s" if rem_sec >= 1.0 else ""
                    detail = f"{written_kb:.1f}/{total_kb:.1f} KB · {kbps:.1f} KB/s{eta}"
                else:
                    detail = f"{written_kb:.1f}/{total_kb:.1f} KB"
                self._emit(pct, "正在写入 Flash", detail)
            return

        if "flash block write ... completed" in low or "flash write finished" in low:
            total_kb = (self._total_words * 4) / 1024.0 if self._total_words > 0 else 0.0
            detail = f"{total_kb:.1f}/{total_kb:.1f} KB" if total_kb > 0 else "写入完成"
            self._emit(88.5, "写入完成 · 准备校验", detail)
            return

        m_wrote = self._RE_WROTE_SUMMARY.search(line)
        if m_wrote:
            wrote_kb = int(m_wrote.group(1)) / 1024.0
            speed_txt = m_wrote.group(3).strip()
            self._emit(89.5, "写入完成 · 准备校验", f"{wrote_kb:.1f} KB · {speed_txt}")
            return

        if "verify started" in low:
            self._emit(91.5, "正在校验 Flash", "比对 Flash 数据完整性...")
            return

        if "verified ok" in low:
            self._emit(96.0, "校验通过 · 复位启动", "正在复位并启动 MCU...")
            return

        if "programming finished" in low:
            self._emit(98.5, "确认 MCU 运行状态", "检查内核是否恢复运行...")
            return


class OpenOCDFlasher:
    """Wraps OpenOCD for CMSIS-DAP (DAPLink) probing, flashing, and resetting."""

    def __init__(
        self,
        openocd_custom_path: str = "",
        target_cfg_custom_path: str = "",
        swd_speed_khz: int = 500,
        reset_mode: str = "srst_under_reset",
    ):
        self.openocd_exe, self.scripts_dir = discover_openocd(openocd_custom_path)
        self.target_cfg = resolve_target_cfg(target_cfg_custom_path)
        self.swd_speed_khz = max(100, min(8000, int(swd_speed_khz or 500)))
        self.reset_mode = reset_mode
        self._proc_lock = threading.Lock()
        self._active_proc: Optional[subprocess.Popen] = None
        self._cancelled = False

    def is_ready(self) -> bool:
        return bool(self.openocd_exe and self.openocd_exe.is_file() and self.target_cfg and self.target_cfg.is_file())

    def cancel(self) -> None:
        self._cancelled = True
        with self._proc_lock:
            if self._active_proc and self._active_proc.poll() is None:
                try:
                    self._active_proc.terminate()
                except Exception:
                    pass

    def _base_cmd(self) -> List[str]:
        if not self.openocd_exe or not self.openocd_exe.is_file():
            raise RuntimeError("未找到 OpenOCD 可执行文件，请在右上角「设置」中指定 openocd.exe 路径。")
        if not self.target_cfg or not self.target_cfg.is_file():
            raise RuntimeError("未找到 GD32F527RM 目标配置文件 (gd32f527rm.cfg)。")

        cmd = [str(self.openocd_exe)]
        if self.scripts_dir and self.scripts_dir.is_dir():
            cmd.extend(["-s", str(self.scripts_dir)])
        cmd.extend(
            [
                "-f",
                "interface/cmsis-dap.cfg",
                "-f",
                str(self.target_cfg),
                "-c",
                f"adapter speed {self.swd_speed_khz}",
                "-c",
                "gdb port disabled",
                "-c",
                "telnet port disabled",
                "-c",
                "tcl port disabled",
            ]
        )
        if self.reset_mode == "sysresetreq":
            cmd.extend(["-c", "reset_config none", "-c", "cortex_m reset_config sysresetreq"])
        return cmd

    def _run_openocd(
        self,
        extra_args: List[str],
        log_cb: Optional[LogCallback] = None,
        line_handler: Optional[Callable[[str], None]] = None,
        timeout_sec: int = 90,
    ) -> tuple[int, str]:
        self._cancelled = False
        cmd = self._base_cmd() + extra_args
        creationflags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
        lines: List[str] = []

        if log_cb:
            log_cb("info", f"OpenOCD: {self.openocd_exe.name} | SWD {self.swd_speed_khz} kHz | CMSIS-DAP")

        proc = subprocess.Popen(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            encoding="utf-8",
            errors="replace",
            creationflags=creationflags,
        )
        with self._proc_lock:
            self._active_proc = proc

        try:
            assert proc.stdout is not None
            for raw_line in proc.stdout:
                line = raw_line.rstrip("\r\n")
                if not line:
                    continue
                lines.append(line)
                if line_handler:
                    line_handler(line)
                if log_cb:
                    lvl = _classify_openocd_line(line)
                    log_cb(lvl, line)
            rc = proc.wait(timeout=timeout_sec)
        except subprocess.TimeoutExpired:
            proc.kill()
            raise RuntimeError(f"OpenOCD 执行超时（>{timeout_sec}s），请检查 DAPLink 连接或板卡供电。")
        finally:
            with self._proc_lock:
                self._active_proc = None

        if self._cancelled:
            raise RuntimeError("用户已取消烧录操作。")
        return rc, "\n".join(lines)

    def probe(self, log_cb: Optional[LogCallback] = None) -> ProbeResult:
        """Probe DAPLink (CMSIS-DAP) and GD32F527RM target."""
        extra = [
            "-c",
            "reset_config srst_only srst_nogate connect_deassert_srst"
            if self.reset_mode != "sysresetreq"
            else "reset_config none",
            "-c",
            "init",
            "-c",
            "targets",
            "-c",
            "shutdown",
        ]
        try:
            rc, raw = self._run_openocd(extra, log_cb=log_cb, timeout_sec=15)
        except Exception as e:
            return ProbeResult(connected=False, summary=str(e), raw_log=str(e))

        adapter_name = _extract_first(r"CMSIS-DAP:\s*Interface Initialised.*|using\s+CMSIS-DAP[^\r\n]*|CMSIS-DAP\s+SWD[^\r\n]*", raw)
        if not adapter_name and "cmsis-dap" in raw.lower():
            adapter_name = "CMSIS-DAP (DAPLink)"
        dpidr = _extract_first(r"SWD DPIDR\s+(0x[0-9a-fA-F]+)", raw, group=1)
        flash_info = _extract_first(r"device id\s*=\s*[^\r\n]+|flash size\s*=\s*[^\r\n]+", raw)

        if rc == 0:
            summary = f"DAPLink 已就绪 · GD32F527RM (DPIDR {dpidr or 'OK'})"
            return ProbeResult(
                connected=True,
                adapter_name=adapter_name or "CMSIS-DAP (DAPLink)",
                target_name="GD32F527RM",
                dpidr=dpidr,
                flash_info=flash_info,
                summary=summary,
                raw_log=raw,
            )

        summary = _diagnose_openocd_error(raw)
        return ProbeResult(
            connected=False,
            adapter_name=adapter_name,
            dpidr=dpidr,
            summary=summary,
            raw_log=raw,
        )

    def flash(
        self,
        firmware_path: Path,
        bin_base_addr: str = "0x08000000",
        log_cb: Optional[LogCallback] = None,
        progress_cb: Optional[ProgressCallback] = None,
    ) -> FlashResult:
        """Flash .hex / .elf / .bin image to GD32F527RM, verify, and resume."""
        import time

        t0 = time.monotonic()
        fw = Path(firmware_path)
        if not fw.is_file():
            return FlashResult(False, f"固件文件不存在：{fw}")

        ext = fw.suffix.lower()
        if ext not in (".hex", ".bin", ".elf"):
            return FlashResult(False, f"不支持的固件格式：{ext}（仅支持 .hex / .bin / .elf）")

        if ext == ".bin":
            addr = bin_base_addr.strip() or "0x08000000"
            if not re.fullmatch(r"0x[0-9a-fA-F]+", addr):
                return FlashResult(False, f"无效的 .bin 烧录基址：{addr}")

        if progress_cb:
            progress_cb(5.0, "准备烧录镜像", fw.name)

        image_bytes = estimate_firmware_flash_bytes(fw)

        # Stage to a fresh ASCII temp file without preserving source attributes (e.g. ReadOnly)
        stage_dir = Path(tempfile.gettempdir()) / "cmfoc_flasher_stage"
        stage_dir.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(
            dir=stage_dir, prefix="cmfoc_stage_", suffix=ext, delete=False
        ) as tf:
            stage_file = Path(tf.name)
        try:
            shutil.copyfile(fw, stage_file)
        except Exception as e:
            _safe_unlink(stage_file)
            return FlashResult(False, f"准备临时烧录文件失败：{e}")
        tcl_path = str(stage_file.resolve()).replace("\\", "/")

        if ext == ".bin":
            program_cmd = f"program {{{tcl_path}}} verify {addr}"
        else:
            program_cmd = f"program {{{tcl_path}}} verify"

        extra = [
            "-c",
            program_cmd,
            "-c",
            "reset halt",
            "-c",
            "cortex_m vector_catch none",
            "-c",
            "resume",
            "-c",
            "sleep 220",
            "-c",
            "poll",
            "-c",
            "if {![string equal [gd32f527rm.cpu curstate] running]} { error {GD32 did not resume after programming} }",
            "-c",
            "shutdown",
        ]

        if progress_cb:
            size_hint = f"{image_bytes / 1024:.1f} KB" if image_bytes > 0 else fw.name
            progress_cb(8.0, "连接 DAPLink 中", f"镜像体积 {size_hint}")

        parser = _GD32FlashProgressParser(image_bytes=image_bytes, progress_cb=progress_cb)

        try:
            rc, raw = self._run_openocd(extra, log_cb=log_cb, line_handler=parser.feed, timeout_sec=120)
        except Exception as e:
            return FlashResult(False, str(e), time.monotonic() - t0)
        finally:
            _safe_unlink(stage_file)

        elapsed = time.monotonic() - t0
        if rc == 0:
            if progress_cb:
                progress_cb(100.0, "烧录并校验成功", f"耗时 {elapsed:.1f}s · 固件已运行")
            return FlashResult(True, f"烧录并校验成功（耗时 {elapsed:.1f}s）", elapsed, raw)

        diag = _diagnose_openocd_error(raw)
        return FlashResult(False, diag, elapsed, raw)

    def reset_target(self, log_cb: Optional[LogCallback] = None) -> FlashResult:
        """Reset and resume the MCU via DAPLink."""
        import time

        t0 = time.monotonic()
        extra = [
            "-c",
            "init",
            "-c",
            "reset halt",
            "-c",
            "cortex_m vector_catch none",
            "-c",
            "resume",
            "-c",
            "sleep 150",
            "-c",
            "poll",
            "-c",
            "shutdown",
        ]
        try:
            rc, raw = self._run_openocd(extra, log_cb=log_cb, timeout_sec=15)
        except Exception as e:
            return FlashResult(False, str(e), time.monotonic() - t0)

        elapsed = time.monotonic() - t0
        if rc == 0:
            return FlashResult(True, f"目标芯片已成功复位并恢复运行（{elapsed:.1f}s）", elapsed, raw)
        return FlashResult(False, _diagnose_openocd_error(raw), elapsed, raw)


def _safe_unlink(path: Path) -> None:
    """Remove a file even if Windows ReadOnly attribute is set."""
    try:
        if path.exists():
            os.chmod(path, stat.S_IWRITE | stat.S_IREAD)
            path.unlink(missing_ok=True)
    except OSError:
        pass


def _classify_openocd_line(line: str) -> str:
    low = line.lower()
    if "verified ok" in low or "programming finished" in low:
        return "ok"
    if "error:" in low or "failed" in low or "unable to find" in low:
        return "err"
    if "warn" in low:
        return "warn"
    return "raw"


def _extract_first(pattern: str, text: str, group: int = 0) -> str:
    m = re.search(pattern, text, re.IGNORECASE)
    return m.group(group).strip() if m else ""


def _diagnose_openocd_error(raw: str) -> str:
    low = raw.lower()
    if "unable to find a matching cmsis-dap" in low or "no cmsis-dap device found" in low:
        return "未检测到 DAPLink (CMSIS-DAP) 调试器，请检查 USB 线连接与驱动。"
    if "error connecting dp" in low or "swd ack" in low or "dp initialization failed" in low or "examine-fail" in low:
        return "已检测到 DAPLink，但无法连接 GD32F527RM：请检查 SWDIO/SWCLK/GND 接线及主板供电。"
    if "did not resume" in low:
        return "固件已写入，但 MCU 复位后未能进入运行态，请检查 NRST 引脚或断电重上电。"
    if "libusb_error_access" in low or "hid_open" in low:
        return "DAPLink 设备被其他程序占用（例如 Keil / EIDE / 另一个 OpenOCD），请先关闭占用程序。"
    return "OpenOCD 操作失败，请查看下方实时终端日志了解详细原因。"
