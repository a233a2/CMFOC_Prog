"""OpenOCD CMSIS-DAP (DAPLink) probing and flashing engine for GD32F527RM."""

from __future__ import annotations

import re
import shutil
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
ProgressCallback = Callable[[int, str], None]  # (percent 0..100, stage_label)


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

        if progress_cb:
            progress_cb(12, "准备烧录镜像...")

        # Stage to ASCII temp path to avoid Chinese characters or Tcl brace issues
        stage_dir = Path(tempfile.gettempdir()) / "cmfoc_flasher_stage"
        stage_dir.mkdir(parents=True, exist_ok=True)
        stage_file = stage_dir / f"cmfoc_stage{ext}"
        shutil.copy2(fw, stage_file)
        tcl_path = str(stage_file.resolve()).replace("\\", "/")

        if ext == ".bin":
            addr = bin_base_addr.strip() or "0x08000000"
            if not re.fullmatch(r"0x[0-9a-fA-F]+", addr):
                return FlashResult(False, f"无效的 .bin 烧录基址：{addr}")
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
            progress_cb(22, "正在通过 DAPLink 连接目标芯片...")

        def _on_line(line: str) -> None:
            if not progress_cb:
                return
            low = line.lower()
            if "swd dpidr" in low or "cortex-m" in low:
                progress_cb(35, "已识别 GD32F527RM · 准备擦写 Flash...")
            elif "programming started" in low or "auto erase enabled" in low:
                progress_cb(52, "正在擦除并写入 Flash...")
            elif "wrote " in low and "bytes" in low:
                progress_cb(72, "写入完成 · 正在校验 Flash...")
            elif "verify started" in low:
                progress_cb(82, "正在校验 Flash 数据完整性...")
            elif "verified ok" in low:
                progress_cb(92, "校验通过 · 正在复位并启动固件...")
            elif "programming finished" in low:
                progress_cb(96, "正在确认 MCU 正常运行...")

        try:
            rc, raw = self._run_openocd(extra, log_cb=log_cb, line_handler=_on_line, timeout_sec=120)
        except Exception as e:
            return FlashResult(False, str(e), time.monotonic() - t0)
        finally:
            try:
                stage_file.unlink(missing_ok=True)
            except OSError:
                pass

        elapsed = time.monotonic() - t0
        if rc == 0:
            if progress_cb:
                progress_cb(100, "烧录并校验成功！固件已运行")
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
