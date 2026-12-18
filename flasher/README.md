# CMFOC Firmware Flasher

专为 **CMFOC 3.0 / 3.1 (GD32F527RM)** 打造的联网/离线一体化 DAPLink (CMSIS-DAP) 固件烧录器。

## 核心功能

- **双核心云端固件源自动同步**：
  - **CMFOC_Prog 原始固件**（`a233a2/CMFOC_Prog`）：自动按硬件板型筛选 `CMFOC 3.1` / `CMFOC 3.0`，支持一键烧录最新版本或任意历史版本。
  - **CMFOC_XCP 科研固件**（`a233a2/CMFOC_XCP_Simulink`）：支持 Stable 正式版与 Beta 预览版切换，查看完整 Release Notes，自动校验 `SHA256SUMS.txt`。
- **DAPLink 一键全自动烧录**：
  - 自动发现工作区内置 OpenOCD 与 `gd32f527rm.cfg`，支持探测 DAPLink / 目标芯片、擦写校验、复位启动与中止。
  - 自动将固件暂存至 ASCII 临时路径，彻底避免中文路径导致 OpenOCD 失败。
- **离线可用 & 本地缓存**：
  - 支持拖放或浏览本地 `.hex` / `.bin` / `.elf` 文件烧录（`.bin` 支持自定义基址，默认 `0x08000000`）。
  - 联网拉取过的版本元数据与固件自动保存在 `cache/` 目录，断网时可直接重刷历史已下载固件。

## 启动方式

- **双击启动**：直接双击 `启动烧录器.bat`
- **命令行启动**：
  ```powershell
  .\run_flasher.ps1
  ```
