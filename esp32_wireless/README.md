# CMFOC 3 ESP32 无线调试器 & 手机离线网页上位机

独立子工程目录（与 GD32 主固件 `firmware/` 完全分离），运行于 **ESP32-WROOM-32（ESP-IDF，目标 `esp32`）**，通过 `UART2`（`1.5 Mbps`）原生对接已发布的 **`CMFOC_Prog1.0`** 固件（**无需修改 GD32 固件**）。

上电后 ESP32 自动建立本地 Wi-Fi 热点并提供完整离线 WebUI：手机连接热点打开浏览器即可完成 **实时双轴监控、示波器波形观察、低速安全试车（支持按住点动）、全量参数整定、有感/无感切换、编码器/抗齿槽/摩擦/死区校准与 Flash 保存、ASCII 协议终端**，现场使用无需 PC、路由器、互联网或额外 App。

---

## 1. 原型硬件接线

| ESP32-WROOM-32 引脚 | 功能 | 连接目标 | 说明 |
| --- | --- | --- | --- |
| **USB (CP2102)** | 供电 + `UART0` 烧录/日志 | 开发 PC（例如 `COM8`） | 仅开发/烧录/看日志使用；现场可接 5 V USB 供电 |
| **`GPIO16` (RX2)** | `UART2 RX` (`1.5 Mbps`) | **CMFOC 3.0 `USART2 TX` (`PC10`)** | 交叉连接：ESP32 RX 接 CMFOC TX |
| **`GPIO17` (TX2)** | `UART2 TX` (`1.5 Mbps`) | **CMFOC 3.0 `USART2 RX` (`PC11`)** | 交叉连接：ESP32 TX 接 CMFOC RX |
| **`GND`** | 公共参考地 | **CMFOC 3.0 `GND`** | 必须共地 |
| `3V3` | 未连接 | 悬空 | 原型阶段由 USB 独立供电，勿与 CMFOC 3.3 V 短接 |

> **接线核对提示**：ESP32 上电时会自动在 `UART0` 日志打印 `PIN PROBE: GPIO16(pd=...,pu=...) GPIO17(pd=...,pu=...)`。当 CMFOC 3.0 已上电且 `USART2 TX` 正确接到 `GPIO16` 时，`GPIO16` 的弱下拉读数 `pd=1`（表示正被 CMFOC TX 推挽驱动为高电平）；若两端均为 `pd=0`，请检查 CMFOC 24 V 供电与杜邦线接触。

---

## 2. 手机现场使用步骤

1. 给 **CMFOC 3.0** 与 **ESP32** 上电。
2. 手机打开 Wi-Fi，搜索并连接 ESP32 热点：
   - **SSID**：`CMFOC3-XXXX`（`XXXX` 为 ESP32 SoftAP MAC 末四位，例如当前样机为 `CMFOC3-9175`）
   - **密码**：`12345678`
3. 多数 iOS / Android 手机会自动弹出 Captive Portal 调试页面；若未自动弹出，打开手机浏览器访问：
   - **`http://192.168.4.1`**
   - 若系统提示“当前 WLAN 无互联网连接”，请选择**保持连接**。
4. 页面加载完成后（100% ESP32 本地 Flash 资源，约 `58 KB`，零外网依赖）：
   - **顶部状态栏**：实时显示 `WS` 状态、`UART2` 链路状态、母线电压 `Vbus`、双路温度与遥测帧/CRC 计数。
   - **悬浮底部急停栏**：任意页面底部始终固定红色 **`■ 急停 STOP ALL`** 按钮，以及 **`断连自停 ON/OFF`** 开关（默认开启：所有手机断开 WebSocket 超过 2 秒且电机处于运行态时，ESP32 自动向 CMFOC 连续下发 `STOP ALL`）。
   - **监控试车**：支持 **按住点动（松手自动 STOP）** 与低速滑条试车（默认低速保护限幅：`SPEED ±150 RPM`、`TORQUE ±0.25 A`、`POS ±180°`、`OPEN ±60 RPM`），内置 15 Hz 双轴实时示波器。
   - **调参配置**：按轴（M1 / M2 / ALL）读取/修改 `SENSOR`（AS5600 / SENSORLESS / SPI / ABZ）、电机模型、20 kHz 电流环、速度环、位置环、观测器、安全限幅、无感 SMO 与 3.1 ABZ 参数，并支持 `SAVE` 存入片上 Flash。
   - **校准补偿**：一键 `CAL`、`COGCAL`、`FRICCAL`、`DTCAL`、摩擦/死区开关及 Flash 保存/读取。
   - **终端诊断**：直发任意 `CMFOC_Prog1.0` ASCII 指令并查看实时回显。

---

## 3. 目录结构

```text
esp32_wireless/
├── CMakeLists.txt           # 标准 ESP-IDF 顶层工程配置（兼容 idf.py 与 PlatformIO）
├── platformio.ini           # PlatformIO ESP-IDF 配置（board=esp32dev, src_dir=main）
├── partitions.csv           # 4 MB Flash 分区表（nvs 24K + phy_init 4K + factory 2.5MB）
├── sdkconfig.defaults       # ESP-IDF 默认配置（esp32 / 240MHz / HTTPD WS / SoftAP）
├── main/
│   ├── CMakeLists.txt       # 组件源码与 web/* 本地静态资源打包（EMBED_FILES）
│   ├── app_main.c           # 启动流程、UART0 周期健康摘要与 PC 调试指令
│   ├── cmfoc_proto.h/.c     # UART2 1.5Mbps 驱动、0xAA 0xBB CRC16+ASCII 混合解析、掉线自停
│   ├── wifi_ap_dns.h/.c     # SoftAP (192.168.4.1) + UDP 53 强制门户 DNS
│   └── web_server.h/.c      # 本地静态资源托管、Captive Portal 跳转、REST + /ws 推送
├── web/
│   ├── index.html           # 移动端离线 SPA 页面（零外部 CDN/字体）
│   ├── app.css              # Obsidian Lab 工业暗黑移动样式（M1 青 / M2 琥珀）
│   └── app.js               # WebSocket 客户端、15Hz 示波器、按住点动、调参/校准/终端逻辑
└── tools/
    ├── build.ps1            # 一键校验前端并编译固件（支持 PlatformIO / 原生 idf.py）
    ├── flash.ps1            # 一键烧录 COM8（可选 -Monitor 打开日志）
    └── check_web_ui.py      # 离线纯净度、DOM ID 绑定与 JS 语法静态检查
```

---

## 4. 编译、烧录与 PC 日志调试

### 方式 A：使用脚本（PlatformIO ESP-IDF，推荐当前开发机）

```powershell
# 校验前端 + 编译固件
.\esp32_wireless\tools\build.ps1

# 烧录到 COM8 并打开 115200 串口日志
.\esp32_wireless\tools\flash.ps1 -Port COM8 -Monitor
```

### 方式 B：原生 ESP-IDF (`idf.py`)

```bash
cd esp32_wireless
idf.py set-target esp32
idf.py build
idf.py -p COM8 flash monitor
```

### PC 侧 `UART0`（`115200 bps`）开发调试指令

在串口监视器中可直接向 ESP32 发送：
- `INFO`：打印热点 SSID/密码、IP、UART2 链路/帧数/双轴状态摘要
- `SYNC`：强制重新向 CMFOC 拉取 `VERSION / BOARD / STATUS / PARAMS ALL / COMP ALL / TELEM BIN 20`
- `STOP`：立即向 CMFOC 触发 `STOP ALL`
- `SWAP`：软件临时交换 `GPIO16 / GPIO17` 收发方向（用于快速排查 TX/RX 接反）
- `CM <cmd>`：直接透传一条 ASCII 指令给 CMFOC（例如 `CM PING`、`CM STATUS`、`CM VERSION`）
