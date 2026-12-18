# CMFOC 3 ESP32 / ESP32-C3 无线调试器 & 手机离线网页上位机

独立子工程目录（与 GD32 主固件 `firmware/` 完全分离），同时支持以下两个目标板（一套源码，通过 `platformio.ini` 与 `sdkconfig.defaults.<target>` 自动切换）：

- **`esp32c3_r02`（默认）**：自制 **`CMFOC 3.1 | Wi-Fi UART R02`** 扩展板（`ESP32-C3-MINI-1-H4X`，由 CMFOC 共享 3.3 V LDO 供电，`UART1 RX=GPIO5 / TX=GPIO4 @ 1.5 Mbps`，低功耗射频配置：`CPU 80 MHz` + 开机 PHY 限幅 `10 dBm` + 运行默认 `8.5 dBm` + `HT20` 窄带）。
- **`esp32dev`**：`ESP32-WROOM-32` 原型开发板（USB 供电，`UART2 RX=GPIO16 / TX=GPIO17 @ 1.5 Mbps`，`CPU 240 MHz`）。

上电后自动建立本地 Wi-Fi 热点并提供完整离线 WebUI：手机连接热点打开浏览器即可完成 **实时双轴监控、示波器波形观察、低速安全试车（支持按住点动）、全量参数整定、有感/无感切换、编码器/抗齿槽/摩擦/死区校准与 Flash 保存、ASCII 协议终端**，现场使用无需 PC、路由器、互联网或额外 App。

---

## 1. 硬件接线与供电

### A. CMFOC 3.1 | Wi-Fi UART R02（`esp32c3_r02`，默认）

| 接口 / 引脚 | 功能 | 连接目标 | 说明 |
| --- | --- | --- | --- |
| **`J2` Pin1 (`3V3`)** | 3.3 V 供电 | CMFOC `J9` `3V3` | 与 CMFOC 共用 3.3 V LDO（固件已降频降功率防掉电/温升） |
| **`J2` Pin2 (`GND`)** | 公共参考地 | CMFOC `J9` `GND` | 直连 4P 线束 |
| **`J2` Pin3 (`CM_TX` → `R8 33Ω` → `GPIO5`)** | `UART1 RX` (`1.5 Mbps`) | CMFOC `USART2 TX` | 已内置 ESD (`TPD2E2U06DCKR`) 与 33 Ω 串阻 |
| **`J2` Pin4 (`CM_RX` → `R7 33Ω` → `GPIO4`)** | `UART1 TX` (`1.5 Mbps`) | CMFOC `USART2 RX` | 已内置 ESD (`TPD2E2U06DCKR`) 与 33 Ω 串阻 |
| **`J3` (`1 GND / 2 TX0 / 3 RX0`)** | 烧录与日志串口 | PC USB-TTL（如 CH343 `COM10`） | 3 针接口，无自动复位线 |
| **`SW1 (RESET)` / `SW2 (BOOT)`** | 复位 / 下载模式按键 | 板载微动开关 | **下载步骤**：按住 `SW2` → 短按 `SW1` → 松开 `SW2`；烧录完毕后短按 `SW1` 启动 |

> **低功耗与电流预算说明（R02 共享 3.3 V LDO）**：
> - `sdkconfig.defaults.esp32c3` 已配置 `CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ_80=y`（保持完整 `80 MHz` APB 以保证 `1.5 Mbps UART1` 精准分频 `1,500,586 bps`）、`CONFIG_ESP_PHY_MAX_WIFI_TX_POWER=10`（开机 RF 校准峰幅封顶 `10 dBm`）、`CONFIG_ESP_PHY_CALIBRATION_AND_DATA_STORAGE=y`（NVS 缓存校准跳过二次全校）。
> - 运行态默认 `WIFI_BW20`（20 MHz 窄带）且 `esp_wifi_set_max_tx_power(34)`（**`8.5 dBm` / ~7 mW**），将射频发射峰值从 ~335 mA 压低至 ~150 mA 级别；SoftAP 常开待机监听时模块整机电流约 `65–70 mA @ 3.3 V`（24 V 输入侧整机增量约 `+0.4 W`，AMS1117 额外发热仅 ~`0.12 W`）。

### B. ESP32-WROOM-32 原型开发板（`esp32dev`）

| ESP32-WROOM-32 引脚 | 功能 | 连接目标 | 说明 |
| --- | --- | --- | --- |
| **USB (CP2102)** | 供电 + `UART0` 烧录/日志 | 开发 PC（例如 `COM8`） | 独立 USB 供电 |
| **`GPIO16` (RX2)** | `UART2 RX` (`1.5 Mbps`) | **CMFOC 3.0 `USART2 TX` (`PC10`)** | 交叉连接 |
| **`GPIO17` (TX2)** | `UART2 TX` (`1.5 Mbps`) | **CMFOC 3.0 `USART2 RX` (`PC11`)** | 交叉连接 |
| **`GND`** | 公共参考地 | **CMFOC 3.0 `GND`** | 必须共地，`3V3` 悬空 |

---

## 2. 手机现场使用步骤

1. 给 **CMFOC**（及 Wi-Fi 模块）上电。
2. 手机打开 Wi-Fi，搜索并连接热点：
   - **SSID**：`CMFOC3-XXXX`（`XXXX` 为 SoftAP MAC 末四位，例如当前 R02 样板为 **`CMFOC3-F911`**）
   - **密码**：`12345678`
3. 多数 iOS / Android 手机会自动弹出 Captive Portal 调试页面；若未自动弹出，打开浏览器访问：
   - **`http://192.168.4.1`**
   - 若系统提示“当前 WLAN 无互联网连接”，请选择**保持连接**。
4. 页面加载完成后（100% 本地 Flash 静态资源，约 `118 KB`，零外网依赖）：
   - **顶部状态栏**：实时显示 **`⚡ 标准 / 🔥 高功率` 切换徽标**、`WS` 与 UART 状态、母线电压 `Vbus`、**实时净电功率 `P1+P2`**、双路温度与遥测帧/CRC 计数，以及高功率温控软降额告警条（`≥80°C`）。
   - **悬浮底部急停栏**：任意页面底部固定红色 **`■ 急停 STOP ALL`** 与 **`断连自停 ON/OFF`**（默认开启：所有手机断连超 2 s 且电机处于运行/校准/辨识态时自动下发 `STOP ALL`）。
   - **监控试车**：支持 **幅度可调的按住点动（`−/+` 微调、直接输入、按模式快捷档位并持久化，POS 模式支持相对角度点动，松手自动 STOP）**、低速/扩展/高功率自适应限幅试车与 15 Hz 双轴实时示波器；控制指令走串行化 `POST /api/cmd`，`/ws` 专注下行遥测推送。
   - **电机参数全自动辨识 (`MOTORID`)**：在「校准补偿」页顶部（或「调参配置」页一键直达）内置完整三步向导——支持 `FULL` 全自动 / `STATIC` 静止路径、`0.40A / 0.80A / 1.20A` 安全测试电流预设、5 步实时进度 + 15 Hz `Id/Iq/Vd/RPM` 监视、置信度与 6 项诊断告警解码、新旧参数对比表、按掩码选择性应用到 RAM 或保存 Flash，以及 `MOTORID SHOW` 暂存结果读取。
   - **调参配置**：支持 `SENSOR`（AS5600 / SENSORLESS / SPI / ABZ）、全量环路/SMO/ABZ 参数、**最大转速限幅 `MAXRPM`（`0`=不限速 / `60..60000 RPM` + 快捷档位）**、**运行时 `10–30 kHz` PWM 载频与 `100–1500 ns` 硬件死区 (`PWMCFG`)**，以及带三项安全确认弹窗的 **高功率模式 (`HPMODE 1`)** 解锁与动态安全包络显示。
   - **校准补偿 / 终端诊断**：内置 **三项补偿总控开关（自动按有感/无感屏蔽不适用项 + 一键全关）**、`CAL / COGCAL / FRICCAL / DTCAL`、带回执校验的 `SAVE` 及完整 ASCII CLI，并在诊断页显示当前串口通道与射频发射功率（dBm）。

---

## 3. 目录结构

```text
esp32_wireless/
├── CMakeLists.txt              # 标准 ESP-IDF 顶层工程配置（兼容 idf.py 与 PlatformIO）
├── platformio.ini              # 多环境配置：esp32c3_r02（默认）与 esp32dev
├── partitions.csv              # 4 MB Flash 分区表（nvs 24K + phy_init 4K + factory 2.5MB）
├── sdkconfig.defaults          # 公共 ESP-IDF 配置（4MB / 1kHz tick / WS / SoftAP / NVS PHY cache）
├── sdkconfig.defaults.esp32c3  # R02 专用低功耗配置（esp32c3 / DIO / 80MHz / PHY max 10 dBm）
├── sdkconfig.defaults.esp32    # WROOM-32 专用配置（esp32 / 240MHz / PHY max 20 dBm）
├── main/
│   ├── CMakeLists.txt          # 组件源码与 web/* 本地静态资源打包（EMBED_FILES）
│   ├── app_main.c              # 启动流程、UART0 周期健康摘要与 PC 调试指令（含 TXPWR）
│   ├── cmfoc_proto.h/.c        # UART1/2 1.5Mbps 驱动、0xAA 0xBB CRC16+ASCII 混合解析、掉线自停
│   ├── wifi_ap_dns.h/.c        # SoftAP (192.168.4.1, HT20, 低功率 TX) + UDP 53 强制门户 DNS
│   └── web_server.h/.c         # 本地静态资源托管、Captive Portal 跳转、REST + /ws 推送
├── web/
│   ├── index.html              # 移动端离线 SPA 页面（零外部 CDN/字体）
│   ├── app.css                 # Obsidian Lab 工业暗黑移动样式（M1 青 / M2 琥珀）
│   └── app.js                  # 串行 POST /api/cmd 控制 + 15Hz WS 示波器、点动、调参/校准/终端
└── tools/
    ├── build.ps1               # 一键校验前端并编译（-Env esp32c3_r02 | esp32dev）
    ├── flash.ps1               # 一键烧录（-Env esp32c3_r02 -Port COM10 [-Monitor]）
    └── check_web_ui.py         # 离线纯净度、DOM ID 绑定与 JS 语法静态检查
```

---

## 4. 编译、烧录与 PC 日志调试

### 方式 A：PlatformIO 脚本（推荐当前开发机）

```powershell
# 校验前端 + 编译 R02 (ESP32-C3) 低功耗固件（默认）
.\esp32_wireless\tools\build.ps1 -Env esp32c3_r02

# R02 烧录前先手动进入下载模式：按住 SW2(BOOT) -> 短按 SW1(RESET) -> 松开 SW2(BOOT)
.\esp32_wireless\tools\flash.ps1 -Env esp32c3_r02 -Port COM10 -Monitor
# 烧录完成后短按 SW1(RESET) 启动

# 如需编译/烧录原 ESP32-WROOM-32 原型板：
.\esp32_wireless\tools\build.ps1 -Env esp32dev
.\esp32_wireless\tools\flash.ps1 -Env esp32dev -Port COM8 -Monitor
```

### 方式 B：原生 ESP-IDF (`idf.py`)

```bash
cd esp32_wireless
idf.py set-target esp32c3   # 或 esp32
idf.py build
idf.py -p COM10 flash monitor
```

### PC 侧 `UART0`（`115200 bps`）开发调试指令

- `INFO`：打印板型、CPU 频率、热点 SSID/密码、IP、当前射频发射功率（dBm）及双轴遥测摘要
- `TXPWR <8..80>`：实时调节 Wi-Fi 最大发射功率（单位 `0.25 dBm`，如 `20`=5 dBm、`28`=7 dBm、`34`=8.5 dBm；R02 受 PHY 封顶 `10 dBm / 40`）
- `SYNC`：强制重新向 CMFOC 拉取 `VERSION / BOARD / STATUS / PARAMS ALL / COMP ALL / TELEM BIN 20`
- `STOP`：立即向 CMFOC 触发 `STOP ALL`
- `SWAP`：软件临时交换 CMFOC UART 收发引脚方向（快速排查 TX/RX 接反）
- `SCAN`：扫描安全空闲 GPIO 上下拉电平（C3 版严格避开内部 Flash GPIO11..17）
- `CM <cmd>`：直接透传一条 ASCII 指令给 CMFOC（例如 `CM PING`、`CM STATUS`、`CM VERSION`）
