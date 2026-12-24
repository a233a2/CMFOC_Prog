# CMFOC_Prog — Developer & Agent Handoff Manual

> **Living Architecture, Hardware Reference, Protocol Contract & Progress Ledger**
>
> This file is the single source of truth for human developers and future AI agents working on the **CMFOC3 official firmware & Python Studio ecosystem**. Update the **Development Progress Log** at the end of every milestone.

---

## 1. Project Identity & Unified Versioning

| Field | Value |
| --- | --- |
| **Product / Firmware Name** | `CMFOC_Prog1.0` (semver `1.7.0`) |
| **Unified Protocol Version** | `PROTO_VER = 1.0` (`0x0100`, shared across Firmware UART/CAN + Python Studio GUI) |
| **Primary Hardware Target (Now)** | `CMFOC 3.0` (`CM_FOC3_DUAL Rev A.5`, `GD32F527RMT7` LQFP64 @ 120 MHz IRC16M PLL) |
| **Next Hardware Target (Planned)** | `CMFOC 3.1` (`GD32F527RMT7`, adds dual 32-bit hardware ABZ encoders + PA4 VBUS + PA3/PA2 NTC) |
| **IDE / Build Environment** | VS Code + **EIDE 4.1** (`CMFOC_Prog.code-workspace`, `.eide/eide.yml`) + ARM GNU Toolchain 15.2 (`%USERPROFILE%\.eide\tools\gcc_arm`) |
| **Debugger / Flasher** | **OpenOCD (GD32F527 build)** + **DAPLink (CMSIS-DAP)** |
| **Host Application** | **CMFOC Studio** (`host/cmfoc_studio`, Python 3.12 + PySide6 + PyQtGraph + PySerial) |
| **Wireless Mobile Companion** | **CMFOC 3 Wireless** (`esp32_wireless/`, isolated ESP-IDF v6.0.1 multi-target: `esp32c3_r02` low-power R02 board & `esp32dev`, SoftAP + Captive DNS + Offline WebUI) |

---

## 2. Connected Bench Setup (Verified)

- **Power Supply**: `24.0 V` DC, **current-limited to `1.0 A`** (SAFETY CRITICAL: keep test currents conservative, default `iq_limit = 0.50 A`, `cal_current = 0.35 A`, hard OCP `1500 mA` default / `2500 mA` max on 2208 bench!).
- **Motors**: 2× **DengFOC-2208** (KV130, `PP = 7`, `Rs = 7.8 Ω`, `Ls = 4.25 mH`, `Flux = 0.0055 Wb`, `Kt = 0.0578 N·m/A`).
- **Encoders**: 2× **AS5600** 12-bit magnetic encoders over I2C (`I2C0` for M1, `I2C1` for M2).
- **PC Interfaces (Observed on Developer Machine)**:
  - **DAPLink (CMSIS-DAP)**: `VID:PID = C251:F001` (SWD + `COM4`).
  - **UART (CH343 High-Speed USB-TTL)**: `VID:PID = 1A86:55D3` (`COM10`, connected to `USART2` PC10/PC11, running at **1,500,000 bps / 1.5 Mbps**).
  - **CAN Adapter (CANable 2.0 SLCAN)**: `VID:PID = 16D0:117E` (`COM13`, connected to `J4` CAN_H / CAN_L / GND @ 1 Mbps).

---

## 3. Hardware Pinout & Board Profile Matrix

Board differences are isolated in `firmware/bsp/bsp_board.h` via `CMFOC_HW_REV_30` vs `CMFOC_HW_REV_31`:

| Subsystem | CMFOC 3.0 (`CMFOC_HW_REV_30`) | CMFOC 3.1 (`CMFOC_HW_REV_31`) |
| --- | --- | --- |
| **Core Clock** | 120 MHz (`IRC16M` PLL), APB2=60 MHz, APB1=30 MHz, ADC=30 MHz | 120 MHz or 200 MHz (`8 MHz HSE` PLL) |
| **M1 6-PWM (`TIMER0`, AF1)** | High: `PA8/PA9/PA10`, Low: `PB13/PB14/PB15`, BKIN: `PB12` | Same |
| **M2 6-PWM (`TIMER7`, AF3)** | High: `PC6/PC7/PC8`, Low: `PA7/PB0/PB1`, BKIN: `PA6` | Same |
| **Fault Monitor GPIO** | `PD2` (active LOW hardware fault readback), `OAEN=0` latched | Same |
| **Phase Current ADC** | M1: `PC0` (`ADC1_IN10`), `PC1` (`ADC2_IN11`); M2: `PC2/PC3` (`ADC0_IN12/13`) | Same (`10 mΩ + INA181A1 20 V/V = 0.20 V/A`, inverted polarity `-3.3/(4095*0.20)`) |
| **VBUS & NTC ADC** | `PA0` (`VBUS ÷13.4`), `PA1` (`T1`), `PA2` (`T2`) | `PA4` (`VBUS ÷13.4`), `PA3` (`T1`), `PA2` (`T2`) |
| **I2C Encoders (AF4)** | M1: `I2C0` (`PB6` SCL / `PB7` SDA), M2: `I2C1` (`PB10` SCL / `PB11` SDA) | Same (`200 kHz`, explicit `Write 0x0C + ReSTART + 2B Read` + 9-clk recovery) |
| **SPI Encoders (Future)** | `SPI0` (`PA5/PB4/PB5`, CS `PC4/PC5`) | Same |
| **ABZ Encoders (3.1 Only)** | N/A | M1: `TIMER1` (`PA15/PB3` + Z `PC9`), M2: `TIMER4` (`PA0/PA1` + Z `PC14`) |
| **CAN0 (`SIT1042AT/3`)** | `PB8` RX / `PB9` TX (`AF9`), `PC12` `CAN_STB` (LOW=normal), 120 Ω onboard | Same |
| **USART2 Debug/Host** | `PC10` TX / `PC11` RX (`AF7`), **1,500,000 bps** 8N1 (exact div=20 @ 30 MHz) | Same |
| **Status LED2** | `PC13` open-drain, **LOW = ON** | Same |
| **NVM Flash Storage** | Bank 1 Page 0 (`0x08200000`, cfg+ALIGN+fric+DT) + Page 1 (`0x08201000`, 2×256-bin Anti-Cogging LUTs), 64-bit ECC + CRC32 | Same (Bank 1 isolated from Bank 0 firmware!) |

### Critical Timing & Safety Invariants (DO NOT BREAK!)
1. **180° Interleaved PWM**: `TIMER0` and `TIMER7` run 20 kHz center-aligned PWM (`TOP = 3000`, deadtime `60 ticks = 500 ns`), started 180° (`25 µs`) out of phase so M1 and M2 ADC ISRs never collide.
2. **Low-Side Sampling & Quiet-Window Invariant**: Duty spread is clamped to `0.75` (`[0.125, 0.875]`), keeping a `±3.125 µs` zero-switching quiet window around the PWM peak. All three ADCs **must** finish sampling inside this quiet window (`ADC1`: `28+56` cyc = `3.63 µs`, ends `+2.63 µs`; `ADC0`: `28+28+56` cyc = `4.98 µs` from `-2.10 µs`, ends `+2.88 µs`), **and** `ADC2` (`28+15+15` cyc = `3.18 µs`) **must** always finish strictly before `ADC1` (`3.63 µs`) fires `EOIC` (otherwise `FAULT_ADC_TIMEOUT` triggers). Do **not** increase `ADC1` VBUS sample time back to `144` cycles (`+5.57 µs` overlaps M1's MOSFET switching edge at `Duty ≥ 64%` and injects `+9 V` switching spikes into `PA0`).
3. **NVIC Priority Hierarchy**:
   - `0`: `TIMER7_Channel_IRQn` (M2 ADC0 SWICST trigger — strictly highest!)
   - `1`: `ADC_IRQn` (20 kHz dual-axis current loop + SVPWM)
   - `2`: `CAN0_RX0_IRQn` (non-blocking ring push)
   - `3`: `USART2_IRQn` (1.5 Mbps RX/TX ring ISR — never preempts FOC!)
   - `15`: `SysTick_IRQn` (1 ms system tick)
4. **Hardware Break (`OAEN=0`)**: Never enable automatic output recovery (`OAEN`). Hardware BKIN faults must latch OFF until explicit user `CLEAR`.
5. **Safe Boot**: Both power bridges initialize LOW as GPIO before timers start and remain OFF (`AXIS_READY`) on boot. Motors NEVER auto-spin on power-up.
6. **GD32F527 Bank 1 Flash Read/Write Stall Rule**: Reading or erasing Bank 1 (`0x08200000+`) stalls Bank 0 instruction fetch on GD32F527 (~100 µs for 2.1 KB CRC read, ~15–20 ms per 4 KB page erase). Therefore: (a) NEVER read Bank 1 Flash while `ADC_IRQn` is active — cache `flash_store_info_t` in SRAM; (b) ALWAYS bracket `SAVE`, `LOAD`, and `ERASE` with `bsp_pwm_adc_suspend_for_nvm()` / `resume_after_nvm()`; (c) keep `FWDGT` timeout ≥ `80 ms` (with pre-feed before each page erase) and freeze `FWDGT` + `TIMER0/1/7` in `DBG` during SWD halt.
7. **20 kHz ISR Single-Precision FPU & Stack Rule**: Cortex-M33 has a single-precision FPU (`fpv5-sp-d16`). Never use `double` arithmetic inside the 20 kHz ADC ISR (`__aeabi_dadd` adds >10 µs and trips `FAULT_TIMING`). Linker `__stack_size` is set to `16 KB` (`gd32f527xM_flash.ld`).
8. **Zero Debugger/DWT Dependency Rule (Cold-Boot Invariant)**: On GD32F527 (Cortex-M33), `CoreDebug->DEMCR` / `DWT->CYCCNT` sits in the debug power domain and stays frozen at `0` on cold 24 V power-up without an active SWD debugger. NEVER use `DWT->CYCCNT` for delays, I2C timeouts, or timebases; always use `bsp_dwt_cycles()` / `bsp_timer1_ticks()`, backed by pure APB `TIMER1` (`60 MHz << 1`) on `CMFOC 3.0` and lock-free `120 MHz SysTick` on `CMFOC 3.1`. Also never leave an unpowered DAPLink ribbon attached to `J10`, as its unpowered ESD diode clamps `NRST` (`R101 = 10 kΩ`) to ~`1.09 V` and holds GD32 in reset.

---

## 4. Software Architecture

```text
CMFOC3_Progrem/
├── AGENT.md                        # This living handoff document
├── CMFOC_Prog.code-workspace       # VS Code + EIDE workspace
├── .eide/                          # EIDE 4.1 config & gd32f527rm.cfg
├── .vscode/                        # Build/Flash/GUI tasks & Cortex-Debug launch
├── firmware/
│   ├── Drivers/                    # Self-contained CMSIS + GD32F527 StdPeriph (DFP 1.5.0)
│   ├── Startup/                    # startup_gd32f527.S, system_gd32f527.c, runtime.c
│   ├── Linker/                     # gd32f527xM_flash.ld (4 MB Flash, 1 MB RAM)
│   ├── bsp/
│   │   ├── cmfoc_version.h         # Unified CMFOC_Prog1.0 & protocol v1.0 definitions
│   │   ├── gd32f527_libopt.h       # StdPeriph include selection
│   │   ├── bsp_board.h/.c          # Clock, GPIO, LED, DWT, TIMER1 timebase, FWDGT, board profile
│   │   ├── bsp_pwm_adc.h/.c        # TIMER0/TIMER7, ADC0/1/2, BKIN, bridge control, NTC conversion
│   │   ├── bsp_uart.h/.c           # USART2 1.5 Mbps IRQ-driven ring RX (1 KB) + TX (8 KB)
│   │   └── bsp_can.h/.c            # CAN0 (125k..1M), RX ring, TX queue, Bus-Off auto-recovery
│   ├── devices/
│   │   ├── sensor_iface.h          # Unified sensor/estimator enum & interface (AS5600/SPI/ABZ/SMO)
│   │   ├── enc_as5600.h/.c         # Concurrent dual I2C0/I2C1 AS5600 + 9-clk bus clear + diag
│   │   ├── enc_abz.h/.c            # CMFOC 3.1 dual 32-bit hardware ABZ (TIMER1/TIMER4 + Z EXTI)
│   │   ├── enc_spi.h/.c            # Shared SPI0 14-bit magnetic encoder (MT6701/AS5048A)
│   │   └── flash_store.h/.c        # Bank 1 (0x08200000+0x08201000) ECC NVM + CMF2->CMF3 migration
│   ├── foc/
│   │   ├── foc_math.h              # Fast FPU sin/cos, Clarke/Park, SVPWM, wrap/clip
│   │   ├── foc_types.h             # States, modes, fault bitmasks, motor/loop params, telemetry
│   │   ├── foc_observer.h/.c       # Critically-damped Luenberger observer + low-lag 140Hz omega_fast
│   │   ├── foc_smo.h/.c            # Bidirectional Sensorless SMO + quadrature PLL & auto-reversal
│   │   ├── foc_flux_obs.h/.c       # Bidirectional Sensorless VESC Ortega Nonlinear Flux Observer + PLL
│   │   ├── foc_feedback.h/.c       # Unified O(1) Feedback Source Plugin Registry (built-in 0..4 + user 5..15)
│   │   ├── foc_axis.h/.c           # 20 kHz current loop + 2 kHz outer loop (Sensored + Sensorless + Plugins)
│   │   ├── foc_comp.h/.c           # 256-bin ILC anti-cogging, 10-pt OLS friction ID, 6-pt deadtime+Rs ID
│   │   ├── foc_motor_id.h/.c       # Automated Motor Parameter ID (Rs+dt, Ls, PP/align, Flux/KV, IMC/SMO rec)
│   │   └── foc_stepcap.h/.c        # Onboard 512-sample 20 kHz current / 1 kHz speed step capture engine
│   ├── user_algos/                 # Auto-discovered user feedback source plugins (see README_FEEDBACK_PLUGIN.md)
│   │   ├── user_fb_register.h/.c   # Single registration entry point (user_fb_register_all)
│   │   ├── fb_template_sensorless.h/.c # Unconditionally type-checked 20 kHz sensorless observer template
│   │   └── fb_template_encoder.h/.c    # Unconditionally type-checked 2 kHz physical encoder template
│   ├── protocol/
│   │   ├── proto_uart.h/.c         # Hybrid 1.5 Mbps UART: ASCII CLI + 0xAA 0xBB CRC16 binary frames
│   │   └── proto_can.h/.c          # Unified CMFOC CAN v1.0 (MIT native + mode/upload/query/safety)
│   └── app/
│       ├── main.c                  # Clean boot sequence & deterministic superloop orchestrator
│       ├── app_runtime.h/.c        # Shared board/axis runtime state, safety interlocks, snapshots, fault vectors
│       ├── app_drive.h/.c          # 20 kHz ADC ISR current/PWM orchestrator + 2 kHz encoder/outer loop
│       ├── app_can_bridge.h/.c     # CAN v1.0 protocol callback adapter (MIT/target/status/safety)
│       ├── app_telem.h/.c          # High-rate BIN/CSV telemetry stream, async EVENT reporter & non-blocking dumps
│       ├── app_supervisor.h/.c     # 10 Hz NTC thermal foldback/trip & 500 Hz ISR/power/WDT/LED supervisor
│       ├── app_cli.h/.c            # UART ASCII CLI dispatcher, core motion commands & host keepalive guard
│       ├── app_cli_reply.h/.c      # Structured UART status/board/params/comp/CAN/encdiag/help formatters
│       ├── app_cli_cfg.h/.c        # Motor, sensor, SMO/FLUX, tuning, limits, HPMODE, PWMCFG, Flash & CAN CLI
│       └── app_cli_cal.h/.c        # Anti-cogging, friction, deadtime, step capture & automated MOTORID CLI
├── host/
│   ├── pyproject.toml              # uv / pip dependencies (PySide6, pyqtgraph, pyserial, numpy)
│   ├── studio_entry.py             # PyInstaller standalone launcher entry point
│   ├── run_studio.ps1              # One-click CMFOC Studio launcher
│   └── cmfoc_studio/               # Modular PySide6 + PyQtGraph desktop application
├── docs/                           # User Manual v1.0 + UART/CAN v1.0 protocol specifications
├── tests/                          # Host unit tests (9 tests: framing, CRC16, CAN, step, SMO/Phase4)
└── tools/
    ├── build.ps1                   # CLI ARM GCC build (CMFOC30/31 Release/Debug, mirrors EIDE)
    ├── export.ps1                  # Post-build HEX/BIN/size helper
    ├── flash.ps1                   # OpenOCD + DAPLink flash & probe script
    ├── package_studio.ps1          # PyInstaller one-file Windows EXE builder (CMFOC_Studio_v1.0.0.exe)
    ├── bench_verify.py             # Automated Phase 1/2 hardware bench verification script
    └── verify_phase3.py            # Automated Phase 3 full calibration, step & CAN bench verifier
```

---

## 5. Unified Protocol Summary (`CMFOC_Prog1.0`, `PROTO_VER = 1.0`)

### 5.1 Hybrid High-Speed UART (`USART2`, `1,500,000 bps`, 8N1)
- **Commands (Host → MCU)**: Clean newline-terminated ASCII (`\n` / `\r\n`), replies with `OK ...` or `ERR ...`, plus async `EVENT ...` lines.
  - Core: `PING`, `VERSION`, `BOARD`, `STATUS`, `PARAMS [1|2|ALL]`, `ENCDIAG`, `HELP`
  - Control: `MODE <m> <OFF|OPEN|TORQUE|SPEED|POS|MIT>`, `START <m>`, `STOP [m]`, `CLEAR [m]`, `ZERO <m>`
  - Targets: `OPEN <m> <vq_V> <rpm> [vd_V]`, `IQ <m> <A>`, `RPM <m> <rpm>`, `POS <m> <deg>`, `MIT <m> <p> <v> <kp> <kd> <tff>`
  - Motor & Sensor Config: `MOTOR <m> <pp> <Rs> <Ls_mH> <flux_mWb>`, `SENSOR <m> <AS5600|SPI|ABZ|SENSORLESS>`
  - Tuning: `TUNE <m> CUR <bw_hz>` or `TUNE <m> CURPI <kp> <ki>`, `TUNE <m> SPD <kp> <ki> [accel]`, `TUNE <m> POS <kp> <kd> [max_rpm]`, `TUNE <m> OBS <pll_bw> <spd_lpf> <lag_us>`, `LIMIT <m> <iq_A> <vlim_V> <ocp_mA>`, `DEFAULTS <m>`
  - Calibration & Flash: `CAL <m>`, `SAVE`, `LOAD`, `ERASE`
  - Telemetry Stream: `TELEM <OFF|BIN|CSV> [hz]` (default BIN 200 Hz, supports 10–1000 Hz!)
  - CAN Config: `CAN SHOW`, `CAN ID <1|2> <rx_id> <master_id>`, `CAN BAUD <125..1000>`, `CAN MODE <ENABLE|DISABLE>`, `CAN UPLOAD <0|ms>`, `CAN POS <SINGLE|MULTI>`, `CAN PRESET <2208|STD>`, `CAN TIMEOUT <ms>`, `CAN LOOPBACK`
- **Binary Telemetry Stream (MCU → Host)**:
  - Unambiguous sync header `0xAA 0xBB` (non-ASCII bytes, cleanly interleaved with printable ASCII lines!).
  - Frame layout: `[0xAA][0xBB][ver=0x10][type][len][payload[len]][crc16_lo][crc16_hi]` (CRC-16/CCITT-FALSE `0x1021`, init `0xFFFF`).
  - `TYPE = 0x01` (**Dual-Axis Telemetry**, 96 bytes payload, little-endian packed):
    - Header (16 B): `seq(u32)`, `uptime_ms(u32)`, `vbus_mv(u16)`, `t1_c10(i16)`, `t2_c10(i16)`, `flags(u16)`
    - Per-axis ×2 (40 B each = 80 B): `state(u8)`, `fault(u8)`, `mode(u8)`, `flags(u8)` (bridge/enc_ok/enc_cal/sensor_type), `enc_raw(u16)`, `duty_pm(u16)`, `id_ma(i16)`, `iq_ma(i16)`, `iq_ref_ma(i16)`, `vd_mv(i16)`, `vq_mv(i16)`, `rpm_c10(i32)`, `rpm_ref_c10(i32)`, `pos_cdeg(i32)`, `pos_ref_cdeg(i32)`, `isr_us_c10(u16)`, `peak_ma(u16)`
    - Total wire size: **103 bytes/frame** → at 1.5 Mbps (`150 KB/s`), **200 Hz = 20.6 KB/s (13.7% bus)**, **500 Hz = 51.5 KB/s (34.3% bus)**, **1000 Hz = 103 KB/s (68.7% bus)**!

### 5.2 Unified CAN Protocol (`CMFOC_Prog1.0`, Classic CAN 2.0 @ 1 Mbps default)
- **Standard 11-bit MIT Control (`node_id`, default M1=`0x01`, M2=`0x02`)**:
  - Special frames (`FF FF FF FF FF FF FF <cmd>`): `FC` Enable, `FD` Disable, `FE` Zero Pos, `FB` Clear Fault, `F9` Torque mode, `FA` Speed mode, `F8` Pos mode, `F7` MIT mode.
  - 8-byte packed MIT frame (`p:16 | v:12 | kp:12 | kd:12 | t_ff:12`) with immediate 8-byte feedback on `master_id` (default `0x00`).
- **Structured Query/Command (`0x100 + node_id` → reply `0x200 + node_id`)**:
  - `0x01`: Query firmware/protocol version (`CMFOC_Prog1.0`, HW rev, axis count)
  - `0x02`: Query status (state, fault, mode, VBUS, temp, enc_cal)
  - `0x03`: Set target (float32 torque/speed/pos depending on active mode)
  - `0x04`: Set periodic upload rate & single/multi-turn position mode
- Safety: Bus-Off auto-recovery, configurable heartbeat watchdog timeout, authority separation (`can enable/disable`) without blocking read-only CAN queries.

---

## 6. Phased Development Roadmap & Progress Ledger

### Phase 1 — Foundation, BSP, EIDE & High-Speed Hybrid Protocol (`v1.0.0-alpha.1`)
- [x] Directory tree, self-contained GD32F527 DFP 1.5.0 drivers, EIDE 4.1 project & VS Code workspace
- [x] `bsp_board`, `bsp_pwm_adc` (with NVM suspend/resume guard), `bsp_uart` (1.5 Mbps Circular RX DMA0 CH1 + IRQ TX), `bsp_can`
- [x] `enc_as5600` (dual concurrent I2C0/I2C1 + 9-clock bus clear) & `flash_store` (Bank 1 ECC NVM `0x08200000`)
- [x] `proto_uart` (1.5 Mbps ASCII + `0xAA 0xBB` CRC16 binary telemetry) & `proto_can` (v1.0 MIT + structured query/cmd)

### Phase 2 — Dual-Axis Sensored FOC Core & CMFOC Studio GUI (`v1.0.0-beta.1`)
- [x] Portable FOC core (`foc_math`, `foc_observer`, `foc_axis`) with Open/Torque/Speed/Pos/MIT modes + Auto ALIGN + Flash persistence
- [x] Build (`-Wall -Wextra -Werror`, 0 warnings), flash via DAPLink + OpenOCD, and full bench verification on live CMFOC 3.0 + 2× DengFOC-2208 + 2× AS5600
- [x] **CMFOC Studio** Python GUI (PySide6 6.12 + PyQtGraph 0.14): Obsidian Lab dark UI, 60 fps multi-channel scope, vector rotor dials, dual-axis dashboard, live tuning, calibration, CAN/SLCAN panel, diagnostics console
- [x] Automated unit tests (`tests/test_protocol.py`: 4/4 PASS) + live hardware & GUI verification + GitHub repo creation & push

### Phase 3 — Advanced Compensation, Step Capture & Full CAN Suite (`v1.0.0-rc.1`) *(Complete)*
- [x] High-rate 20 kHz current step & 1 kHz speed step onboard capture (`foc_stepcap.c`, 512 samples) + GUI bandwidth (`0.35/tr`, overshoot, settling) analyzer
- [x] Anti-Cogging 256-bin bidirectional ILC calibration (`foc_comp.c`) + GUI 360° waveform & 1×..48× harmonic order FFT + Bank 1 Page 1 (`0x08201000`) Flash persistence
- [x] 10-point bidirectional OLS friction identification & smooth Coulomb/viscous feedforward + 6-point locked-rotor deadtime (+ Rs) ID & 20 kHz alpha-beta voltage compensation
- [x] Full CANable/SLCAN live CAN tester (`0x03` structured mode/target, M1/M2 live feedback cards) & 250 Hz Colgate Virtual-Shaft bilateral MIT haptic teleop demo integrated in CMFOC Studio + bench verification on `COM13`

### Phase 4 — Sensorless SMO/PLL, CMFOC 3.1 ABZ/SPI0, Manuals & Release `v1.0.0` *(Complete)*
- [x] Per-axis bidirectional Sensorless SMO + Normalized Quadrature PLL (`foc_smo.h/.c`) with d-axis I/f + virtual damper cage startup, automatic zero-crossing reversal, mixed sensored+sensorless concurrency, and Bank 1 `CMF2 → CMF3` seamless auto-migration
- [x] `CMFOC_HW_REV_31` build targets (`CMFOC31_Release`/`CMFOC31_Debug` in EIDE + `build.ps1`/`flash.ps1`): dual 32-bit hardware ABZ (`TIMER1`/`TIMER4` + Z EXTI), `DWT->CYCCNT` 120 MHz timebase freeing `TIMER1`, `PA4` VBUS + `PA3/PA2` NTC, and shared `SPI0` 14-bit magnetic encoder (`enc_spi.c`)
- [x] CMFOC Studio upgraded with Sensorless SMO / ABZ / SPI selection, SMO & ABZ tuning card, live sensor badges, 9/9 unit tests PASS, `docs/USER_MANUAL_v1.0.md`, PyInstaller standalone `CMFOC_Studio_v1.0.0.exe` (61.4 MB, smoke-tested), and GitHub Release `v1.0.0`

---

## 7. Quick Commands (Build / Flash / Studio)

```powershell
# Build firmware (matches EIDE CMFOC30_Release target)
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\build.ps1 -Target CMFOC30_Release

# Flash via OpenOCD + DAPLink
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\flash.ps1 -Target CMFOC30_Release

# Launch CMFOC Studio Python GUI
powershell -NoProfile -ExecutionPolicy Bypass -File .\host\run_studio.ps1

# Run unit tests
.\host\.venv\Scripts\python.exe -m unittest discover -s tests -v
```

---

## 8. Development Progress Log

| Date | Milestone / Commit | Summary & Verification Evidence |
| --- | --- | --- |
| 2026-12-08 | Project Bootstrap | Created `CMFOC_Prog1.0` repository structure, EIDE 4.1 config, GD32F527 DFP 1.5.0 self-contained drivers, build/flash scripts, and `AGENT.md`. Bench verified: CMFOC 3.0 on COM10 (CH343), DAPLink (COM4), CANable 2.0 (COM13), 23.93V PSU, 2× DengFOC-2208 + 2× AS5600 healthy. |
| 2026-12-08 | `v1.0.0-beta.1` (Phase 1 & 2 Complete) | Full modular firmware (`-Wall -Wextra -Werror`, Flash ~76.9 KB / RAM ~15.3 KB) with 1.5 Mbps Circular RX DMA (`DMA0 CH1 SUBPERI4`), 20 kHz dual interleaved FOC (~1.6–1.7 µs idle / ~12 µs active peak ISR), Bank 1 Flash NVM with NVM ISR suspend/resume guard, and CMFOC CAN v1.0. Bench PASS: 500 Hz binary telemetry (1524 frames/3s, 0 CRC err, 0 gaps, 0 RX err), live CANable 2.0 version/status/MIT queries PASS, dual ALIGN + Flash SAVE (`saves=4`) PASS, dual SPEED (`M1=+60.31 / M2=-60.06 RPM`) PASS, dual POS (`M1=+180.00° / M2=-180.00°`) PASS. Built & live-verified **CMFOC Studio** PySide6 + PyQtGraph GUI + 4/4 host unit tests PASS. |
| 2026-12-08 | GUI Smoothness & M1 Ripple Diagnosis | Diagnosed M1 vs M2 speed ripple via 500 Hz FFT & A/B sweeps (physical M1 cogging/detent ~2.5–3× stronger than M2 + 36 Hz phase-margin peak; raising `pll=200, lpf=350, kp=0.010, ki=0.25` cuts M1 std 39.6→27.1 RPM; Phase 3 Anti-Cogging ILC will cut the rest). Upgraded `RotorDialGauge` to 25 FPS smooth kinematic animation (toggleable), throttled text readouts to 10 Hz, and replaced full-array `np.concatenate` in `OscilloscopeWidget` with O(visible) tail slicing (`0.60 ms/frame` after 35k-sample wraparound). |
| 2026-12-08 | M1 `BUS_RANGE` Fix (`ADC1` Window Alignment) | Root-caused M1-only `FAULT_BUS_RANGE` during `TORQUE` (`Duty ≥ 64%`): `ADC1` Rank 1 (`VBUS`, previously `144` cycles → `+5.57 µs` past peak) overlapped M1's MOSFET switching edge (`+4.50 µs` at 64% duty), coupling a `+9.4 V` transient (`vbus_mm = 22.32–33.36 V, trip = 33.357 V`), while M2 (`ADC0`, early `-2.5 µs` trigger) stayed `23.85–23.98 V`. Aligned `ADC1` VBUS `144→56` cyc (`+2.63 µs`), `ADC2` T1/T2 `56→15` cyc (`3.18 µs < 3.63 µs`), `ADC0` VBUS `84→56` cyc (`+2.88 µs`), added 4-sample (`200 µs`) `bus_fault_streak` deglitch and `vbus_mm` status diagnostics. Live verified: M1/M2 `TORQUE +0.10A/+0.25A`, dual `±0.25A` reversals, `VLIM=11.8V`, dual `±1200 RPM`, and `bench_verify --mode static` all PASS (`M1/M2 vbus_mm = 23.81–24.61 V`, `trip=0`, `T1/T2 = 24.4/25.4 °C`, `rxerr=0`). |
| 2026-12-08 | `v1.0.0-rc.1` (Phase 3 Complete) | Implemented `foc_comp.c` (256-bin bidirectional ILC anti-cogging, 10-pt OLS friction ID/FF, 6-pt locked-rotor closed-loop deadtime+Rs ID & 20 kHz voltage comp), `foc_stepcap.c` (512-sample 20 kHz d/q-axis current & 1 kHz speed step capture + non-blocking UART dump pumps), Bank 1 Page 1 (`0x08201000`) LUT persistence with SRAM-cached `flash_store_info` (eliminating GD32F527 Bank 1 read arbiter stall), 16 KB stack, 80 ms `FWDGT` + `DBG_*_HOLD`. Live CMFOC 3.0 bench PASS: `DTCAL` M1 `187.0 ns / Rs=8.174 Ω`, M2 `269.1 ns / Rs=8.079 Ω`; `COGCAL` M1 ILC×2 `rms=21.47 mA (36× harmonic 22 mA)` / M2 `9.68 mA` → 60 RPM ripple crushed **M1 `40.15 → 22.07 RPM (-45.0%)`**, **M2 `12.7 → 5.69 RPM (-55.2%)`**; `FRICCAL` M1 `14.24 mA + 6.41 µA/RPM (RMS 0.34 mA)` / M2 `14.09 mA + 6.17 µA/RPM (RMS 0.09 mA)`; Bank 1 Page 0+1 survives reflash & `SAVE`/`LOAD` with 0 resets/faults; 20 kHz current step M1 `tr=1.85 ms, BW=189 Hz, OS=4.3%, ss_err=+0.2 mA` / M2 `tr=1.52 ms, BW=231 Hz, ss_err=-0.2 mA`; live CANable (`COM13`) `0x03` 90 RPM speed control & dual MIT FB PASS; peak 20 kHz ISR `11.4 µs`, `rxerr=0, txdrop=0, i2c fail=0`. Upgraded CMFOC Studio 3-subtab Calibration/Step Workbench & Bilateral CAN Teleop UI + 7/7 host unit tests PASS. |
| 2026-12-08 | Bilateral CAN Teleop Stability Fix | Root-caused severe bilateral MIT teleop vibration via live FFT & Kd/Kp stability sweeps on `COM10`+`COM13`: (1) old default `Kd=0.0015` equaled `0.026 A/(rad/s)` (**3.25×** higher than `FOC_DEF_SPD_KP=0.0080`), exceeding local phase margin on low-inertia 2208 rotors even at `Kp=0` (explaining why lowering `Kp` alone failed); (2) `MODE_MIT` damped with 3rd-order `omega_filt` (120 Hz PLL + 200 Hz LPF → `>90°` lag at 50–56 Hz) plus `foc_fric_feedforward_a` bang-bang jumps; (3) 50 Hz direct cross-coupling with remote `v_des` excited a `48–56 Hz` anti-phase (`corr=-0.99`) resonance. Fixed in firmware (`foc_observer.c`, `foc_axis.c`: glitch-safe 1st-order 140 Hz `omega_fast` recovering `+38°` phase margin at 54 Hz + pure passive `MODE_MIT`) and host (`can_link.py`, `can_tab.py`: dedicated **250 Hz** atomic `send_std_pair` thread implementing **Colgate Passive Virtual Coupling Shaft** `theta_c` tracking `0.5*(p1+p2)` at `fc=20 Hz`, canceling anti-phase CAN delay identically, 0.25 s `Kp` soft-ramp, per-motor 20 Hz UI throttle, defaults `Kp=0.040, Kd=0.0007`). Live bench verified (`FRIC=ON`, `COG=1.0`, `250.8 Hz`, `ovf=0/drop=0/err=0`): velocity jitter crushed **`15.43 → 0.078/0.068 rad/s`** (~**200×** reduction), torque jitter **`18.39 → 0.26 mNm`**, `46°`/`86°` offset pull-in settles smoothly to **`0.02°–0.48°`**, rock-solid up to `Kp=0.060` (`kp_cmd=0.120`), 7/7 unit tests PASS. |
| 2026-12-08 | `v1.0.0` Official Release (Phase 4 Complete) | Implemented per-axis bidirectional **Sensorless SMO + Normalized Quadrature PLL** (`foc_smo.h/.c`: 8-cycle FPU ZOH rational exponential model, 200 Hz Tustin EMF LPF + phase-lag comp, pure d-axis I/f + virtual damper cage startup, unidirectional torque clamp matching 22 Hz PLL, automatic zero-crossing reversal, `FAULT_SMO_LOCK`, `CMF2→CMF3` Bank 1 migration), **CMFOC 3.1** dual 32-bit hardware ABZ (`enc_abz.c`, `TIMER1`/`TIMER4` + Z EXTI, `DWT->CYCCNT` 120 MHz timebase freeing `TIMER1`) & shared `SPI0` 14-bit encoder (`enc_spi.c`), and `CMFOC31_Release/Debug` targets in EIDE + `build.ps1`/`flash.ps1`. Both `CMFOC30_Release` (`111.8 KB` Flash / `46.3 KB` RAM) and `CMFOC31_Release` (`114.0 KB` Flash / `46.4 KB` RAM) built with 0 warnings under `-Wall -Wextra -Werror`. Live CMFOC 3.0 10/10 full regression PASS: 500 Hz binary telem (`998/998` frames, 0 CRC/gaps), sensored dual SPEED & POS (`+180.22°/-179.98°`), 20 kHz current step (`128/128`), **Sensorless SMO** forward (`+500/+800 RPM`, `±0.4°` shadow error vs AS5600), automatic reversal (`+300→-400 RPM`, `+0.7°` err), mixed `M1-SMO + M2-AS5600`, dual concurrent SMO (`M1=+507/-504 RPM`, `+1.0°/+8.5°` err, `15.5 µs` peak ISR), CAN 250 Hz bilateral teleop (`0.12–0.17 rad/s`, `1.25°`), and Bank 1 `CMF3` SAVE/LOAD (`saves=9, cog=1, rxerr=0, txdrop=0`). Upgraded CMFOC Studio UI (9/9 unit tests PASS), wrote `docs/USER_MANUAL_v1.0.md`, packaged & smoke-tested standalone `CMFOC_Studio_v1.0.0.exe` (`61.41 MB`, exit `0`), and published GitHub Release `v1.0.0`. |
| 2026-12-08 | ESP32 Wireless Debug Bridge & Offline Mobile WebUI (`esp32_wireless/`) | Built cleanly isolated ESP-IDF v6.0.1 (`esp32`, dual-compatible with PlatformIO & native `idf.py`) companion under `esp32_wireless/` without touching `firmware/`: `cmfoc_proto.c` (UART2 `RX=GPIO16, TX=GPIO17` @ `1,500,586 bps` + `0xAA 0xBB` CRC-16 96 B dual-axis binary/ASCII hybrid parser, auto-handshake `TELEM BIN 20`, 2 s WebSocket-disconnect `STOP ALL` failsafe, boot pin-level probe), `wifi_ap_dns.c` (SoftAP `CMFOC3-XXXX` / `12345678` / `192.168.4.1` + UDP:53 Captive Portal DNS), `web_server.c` (locally Flash-embedded `57.8 KB` offline mobile WebUI, `/ws` 15 Hz telemetry + CLI push, `/api/{status,cmd,stop}` REST, Captive Portal redirects), and `web/{index.html,app.css,app.js}` (Obsidian Lab mobile UI: always-visible `STOP ALL` dock, Hold-to-Jog & low-speed safety test drive, 15 Hz dual-axis canvas scope, full param/sensor/SMO/ABZ tuning, ALIGN/Anti-Cogging/Friction/Deadtime/Flash control, ASCII CLI). Validated offline purity (`check_web_ui.py` PASS: 0 external URLs, 85 DOM IDs, `node --check` PASS), built with 0 warnings (`RAM 12.3% / Flash 32.2%`), and flashed & boot-verified live on `COM8` (ESP32-WROOM-32, `CMFOC3-9175`). |
| 2026-12-08 | Standalone Cold-Boot Hardening (Remove `DWT->CYCCNT`) | Eliminated all `CoreDebug->DEMCR` / `DWT->CYCCNT` references across `firmware/` (`bsp_board.h/.c`, `bsp_pwm_adc.c`, `enc_as5600.c`, `main.c`) so both `CMFOC 3.0` (`TIMER1 << 1` pure hardware timer) and `CMFOC 3.1` (lock-free 120 MHz `SysTick`) cold-boot reliably with zero SWD/DAPLink dependency; moved `bsp_uart_init()` ahead of `enc_as5600_init()`, added `SCAN` GPIO diagnostic to `esp32_wireless/main/app_main.c`, rebuilt both `CMFOC30_Release` & `CMFOC31_Release` (0 warnings), flashed & verified standalone 24 V cold boot on `CMFOC 3.0` (`J10` bare → `NRST=3.3 V`, `LED2` blinking). |
| 2026-12-12 | **CMFOC 3.1 Live Hardware Bring-Up, `FAULT_TIMING` Fix & Studio HW Badge** | First live bring-up of **CMFOC 3.1** (`GD32F527RMT7`, `CMFOC31_Release` on `COM10` + DAPLink): resolved `U6` (`INA181A1IDBVR`) cold-joint (`M1_IA z=99 → 2047/2046`, verified removed IC healthy after reflow on CMFOC 3.0 `U7` `z=2049/2048`), and root-caused intermittent `FAULT_TIMING` (`6628–6790` ticks, `+5.2–6.6 µs`) during `ZERO ALL`/`MODE ALL POS`: soft-float `double` calls (`foc_observer_zero_position` / `foc_observer_pos_deg_rel`) were running inside `__disable_irq()` in `main.c` (`can_cb_enable`, `can_cb_zero_pos`, `MODE`, `ZERO`). Moved precomputation outside `__disable_irq()`, rebuilt & flashed both `CMFOC31_Release` (`114.1 KB` / `46.4 KB`) and `CMFOC30_Release` (`111.8 KB` / `46.3 KB`, 0 warnings), 50× `ZERO ALL + MODE ALL POS` stress test 0 faults on both 3.1 & 3.0, and full CMFOC 3.1 `bench_verify.py --mode all` **100% PASS**: `vbus=14.96V (PA4)`, `T1/T2=26.2/26.2°C (PA3/PA2)`, `z=2047/2046` both axes, 500 Hz binary telem `1529/1529` (0 CRC/gaps), `CAN LOOPBACK PASS`, dual ALIGN + Bank 1 `SAVE (saves=4)`, dual `SPEED (+60.38 / -60.32 RPM)`, dual `POS (+179.97° / -180.00°)`, `i2c fail=0`, peak ISR `12.8/13.1 µs`. Added live hardware version auto-detection pill (`CMFOC3.0` cyan / `CMFOC3.1` emerald + window title + tooltip) in **CMFOC Studio** (`constants.py`, `theme.py`, `main_window.py`), 10/10 unit tests PASS, live-verified on `COM10`, and repackaged & smoke-tested `dist/CMFOC_Studio_v1.0.0.exe` (`61.41 MB`, exit `0`). |
| 2026-12-13 | **Phase A Automated Motor Parameter Identification (`MOTORID`) & Interactive Studio Wizard** | Implemented firmware `foc_motor_id.h/.c` (`AXIS_MOTOR_ID=10`, zero-trig Flash DFT tables, incremental `PP_CALC`, hybrid d-stiff/q-soft passive-damping I/f flux spin, passive low-R deadtime subtraction, staged `MOTORID <1|2> [I_test] [FULL|STATIC]` / `SHOW` / `APPLY` CLI + async `ID_STEP`/`ID_DONE`/`ID_FAIL` events), plus `foc_smo.c` 3-phase smooth zero-crossing reversal (450 ms decel → 220 ms hold → 700 ms launch) and raised speed/SMO ceilings (`3000 RPM` / `1500 RPM` handoff) for high-KV drone motors. Both `CMFOC31_Release` (`129.4 KB` / `47.4 KB`) & `CMFOC30_Release` built with 0 warnings under `-Wall -Wextra -Werror`. Live **CMFOC 3.1** bench PASS (24 V / 1 A PSU): **M1 SunnySky X2212-13 980KV (Sensorless, from scrambled 2208 model)** `FULL` in 5.83 s (`rs=0.1400 Ω`, `ls=17.3 µH`, `flux=0.9090 mWb` vs `0.93 mWb` ref = 2.2%, `kv=866.5`, `rec_bw=400 Hz`, `rec_smo_rpm=1100`, `qual=100`, `dt_en=0`), immediately running Sensorless SMO closed-loop `+1200/+1600/-1200 RPM` (`+1197.1 / +1600.5 / -1200.2 RPM`, auto-reversal `pk=620 mA`, `flt=NONE`), plus `STATIC` locked-rotor in 1.39 s; **M2 DengFOC-2208 (AS5600, from scrambled pp=4)** `FULL` in 8.25 s (`pp=7`, `rs=8.047 Ω`, `ls=1.162 mH`, `flux=6.349 mWb`, `kv=124.1`, `dt=246.4 ns`, `dt_en=1`), closed-loop `±80 RPM` (`pk=68-76 mA`), plus `STATIC` in 1.80 s. Built 3-page Obsidian Lab `MotorIdDialog` wizard in CMFOC Studio (`Setup` FULL/STATIC + safety check → `Live Progress` + E-STOP → `Review & Apply` before/after table + selective masks + RAM/Flash confirm), 11/11 unit tests PASS, and repackaged & smoke-tested `dist/CMFOC_Studio_v1.0.0.exe`. |
| 2026-12-14 | **CMFOC 3.1 \| Wi-Fi UART R02 (`esp32c3_r02`) Low-Power Bring-Up & Mobile `MOTORID` Wizard (`v2.3`)** | Adapted `esp32_wireless/` to multi-target ESP-IDF v6.0.1 supporting the custom **`CMFOC 3.1 \| Wi-Fi UART R02`** board (`ESP32-C3-MINI-1-H4X`, `UART1 RX=GPIO5 / TX=GPIO4 @ 1.5 Mbps`, 3-pin `J3` UART0 + manual `SW2 BOOT / SW1 RESET`) alongside `esp32dev`. Tuned low-power profile for CMFOC's shared 3.3 V AMS1117 LDO: `CPU=80 MHz`, `CONFIG_ESP_PHY_MAX_WIFI_TX_POWER=10` (10 dBm boot cap), NVS PHY cal cache, `WIFI_BW20`, runtime `8.5 dBm` (`TXPWR <8..80>` live console cmd), unicore-safe tasks & C3-safe GPIO scan. Ported the full 3-stage **Motor Parameter Auto-ID Wizard (`MOTORID`)** from CMFOC Studio to the offline mobile WebUI (`v2.3`, `91.9 KB`, `128` DOM bindings verified, 0 external URLs): `FULL`/`STATIC` setup with OCP-clamped `I_test` presets + `MOTORID SHOW`, 5-step live progress with 15 Hz `Id/Iq/Vd/RPM` telemetry + `AXIS_MOTOR_ID=10` failsafe & 512 B WS ASCII buffer, and Before/After review table + 6-flag warning decoder + selective `0x01..0x08` + `NO_ENC→SENSORLESS` RAM/Flash apply. Both `esp32c3_r02` (`RAM 11.0% / Flash 35.0%`) and `esp32dev` (`RAM 12.3% / Flash 33.7%`) built with 0 warnings; flashed & live-verified on `COM10` (`CMFOC3-F911`, `LINK=OK`, `err=0`, 24 V standby `0.4 W → 0.8 W`). |
| 2026-12-14 | **`v1.1.0` Milestone Release — 360° Eccentricity-Immune `PP` ID, Observer Re-Seed Fix & Incremental ABZ Guard** | Root-caused `PP=7→8` bias on eccentric AS5600 magnetic encoders (`4/7 = 0.57` mech turns ≈ half-turn peak-to-trough 1× eccentricity error) and upgraded `foc_motor_id.c` Stage 3 to an adaptive **1-full-mechanical-revolution (`360° / 2π`)** bidirectional sweep (`2.2 Hz` electrical, uniform 16-pt circular `elec_zero` capture, `0.80 A` low-R cogging-holding floor under OCP cap, early stall guard). Fixed latent idle glitch re-seed clobber in `foc_observer.c`, reset `obs.seeded` on `ABZ` CPR changes (`main.c`), and prevented `flash_store.c` from restoring stale `elec_zero` across reboot on incremental `SENSOR_ABZ_ENC`. Rebuilt both `CMFOC31_Release` (`131.5 KB` / `47.4 KB`) & `CMFOC30_Release` (`129.2 KB` / `47.4 KB`, 0 warnings). Live CMFOC 3.1 bench PASS: **M1 SunnySky X2212-II 980KV (AS5600)** 3 starting angles (`342°/38°/94°`) × 3 currents (`0.5/0.6/0.8 A`) → 100% **`PP=7`** (`pp_err=0.022–0.029`, `cal_err 65.7°→21–26°`, `qual=100`, `±300 RPM` closed-loop PASS); **M2 ZD2808 (pure Sensorless)** `Rs=0.168 Ω, Ls=30.5 µH, Flux=1.264 mWb, qual=100`, `±1500 RPM` SMO auto-reversal PASS; **Kinco 200W (`ABZ 10000 CPR`)** `PP=3 (err=0.029), Rs=0.55 Ω, Ls=0.77 mH, Flux=21.2 mWb, qual=100`, `POS +360° → 359.91°` PASS. Packaged `CMFOC_Studio_v1.1.0.exe` and published GitHub Release `v1.1.0`. |
| 2026-12-14 | **`v1.2.0` Milestone Release — 200 MHz HXTAL Upgrade, Runtime-Adjustable PWM (10–30 kHz) & Hardware Deadtime (100–1500 ns) + SysTick Race Fix** | Upgraded both **CMFOC 3.1** & **CMFOC 3.0** targets to **200 MHz** (`8 MHz HXTAL` PLL with automatic `IRC16M` 200 MHz fallback, PMU High-Drive, `APB2=100 MHz`, `APB1=50 MHz`, dynamic CAN0 `psc=5/10/20/40`, `SPI_PSC_32`, ABZ `icfilter=7`, zero-overhead SRAM-cached runtime `PWM_HZ/PWM_DT_S/PWM_TOP`, fixed `2 kHz` outer loop). Implemented runtime-adjustable **PWM frequency (`10–30 kHz`)** with automatic ADC clock scaling (`HCLK/6 = 33.3 MHz` for `≤25 kHz`, `HCLK/5 = 40.0 MHz` + shifted trigger lead for `26–30 kHz` preserving low-side quiet window), **hardware deadtime (`100–1500 ns`)** via full 4-segment ceil-safe `TIMER_CCHP.DTCFG` encoder, stopped-bridge interlock (`PWMCFG` / `DEADTIME` CLI), and 100%-compatible Bank 1 `"CMF3"` persistence reusing the 32-bit `pad` slot. Root-caused & eliminated Cortex-M33 `SysTick_IRQn (15)` preemption race against `ADC_IRQn (1)` (`bsp_board.c`: raised `SysTick_IRQn` to priority `1` + atomic dual `PENDSTSET` check), fixed `stable_ticks` down-frequency `!=` lockup (`main.c`), and added NVIC pending clear + requested/realized Hz split (`bsp_pwm_adc.c`). Added live **PWM 载波频率 & 硬件死区配置** card in **CMFOC Studio** (`tuning_tab.py`, `main_window.py`). Both `CMFOC31_Release` (`135.5 KB` / `47.5 KB`) & `CMFOC30_Release` (`133.0 KB` / `47.4 KB`) built with 0 warnings under `-Wall -Wextra -Werror`. Live CMFOC 3.1 bench **100% PASS**: `core_hz=200000000 clk=HXTAL`, peak ISR slashed **`15.9 µs → 8.9 µs`** (20 kHz SMO, `-44%`) and **`9.3 µs`** at 25/30 kHz, 1000 Hz telemetry **`19,546` frames (`crc_err=0, seq_gaps=0, rxerr=0, txdrop=0`)**, `CAN LOOPBACK PASS (rx=2/2)`, `AS5600 I2C 479k reads fail=0`, live M2 SMO `+1798.1 RPM @ 25 kHz / 350 ns` & `+1798.0 RPM @ 30 kHz / 300 ns (ADC 40.0 MHz)` with `VBUS 23.70–23.83 V` & running interlock PASS, Bank 1 `SAVE 25k/400 → LOAD` roundtrip PASS, `unittest` 11/11 PASS, and live CMFOC Studio GUI E2E PASS. |
| 2026-12-15 | **`v1.3.0` Milestone Release — CMFOC Studio Scope Fix, GPU 60 FPS Dials, Verified Flash Popup & Sensor-Aware Tuning/Calibration Overhaul** | Fixed two oscilloscope bugs in `osc_scope.py`: (1) raised ring buffer `30,000 → 65,536` samples (`65.5 s @ 1000 Hz`) and fixed the lookback slice multiplier (`600 → 1150` + left-edge anchor point + disabled `ks` SI prefix), eliminating the permanent 40% empty left gap at `1000 Hz`; (2) replaced PyQtGraph's sticky cumulative Y-autorange with live visible-window NumPy Y-range fitting (checkable `自动缩放: 开/关`, auto-yields on manual pan/zoom), fixing flat-looking ABZ position traces crushed by historical multi-turn angles (`+101 kdeg`). Upgraded `RotorDialGauge` (`dial_gauge.py`, `main.py`, `dashboard_tab.py`) to **60 FPS GPU `QOpenGLWidget`** (4× MSAA + VSync + `perf_counter` dt + float-angle `QPainterPath` luminous comet tail + radial tip glow) and removed the sim-dial checkbox. Added centralized, MCU-verified **Save-to-Flash confirmation & error/timeout popups** in `main_window.py`. Reorganized `TuningTab` (`tuning_tab.py`) into **7 single-purpose cards** (moved `ABZ CPR` into Motor/Feedback card with ABZ-aware highlight, decoupled `无感 SMO`, separated `安全保护与运行限幅` from `有感编码器观测器`). Redesigned `CalibrationTab` (`calibration_tab.py`) with a top **dual-axis 3-compensation master switchboard** (Anti-Cogging / Friction / Deadtime toggles + one-click All-Off) and automatic **sensored vs. sensorless gating** (disabling encoder-only `ALIGN`/`COGCAL`/`FRICCAL` on SMO axes while keeping universal `DTCAL`/Deadtime active). Verified with `unittest` 11/11 PASS, 1000 Hz scope fill & Y-recovery assertions PASS, passive read-only live `COM10` CMFOC 3.1 ABZ dyne check (`2,954` frames, `crc=0, gaps=0`), cleaned `dist/` to single `CMFOC_Studio_v1.3.0.exe` (smoke-tested PASS), and published GitHub Release `v1.3.0`. |
| 2026-12-16 | **`v1.4.0` Milestone Release — Dual-Profile High-Power Mode (`HPMODE`), Smooth Thermal Foldback, Overpower Guard & Studio Safety Confirmation Dialog** | Added runtime-switchable **High-Power Mode (`HPMODE [0\|1\|SHOW]`, cold-boots OFF for bench safety, stopped-bridge interlock)** tailored to CMFOC 3.1's physical boundaries (`INA181A1` ±8.25 A ADC rail, `28.5 V` brake / `30.0 V` HW OV, `F1` 10 A fuse, `DOD2606` Tj): expands SRAM-cached limits from Standard (`Iq≤2.0A, OCP≤3500mA, Vdq≤12.0V, duty=0.75, Vbus≤28.0V, P≤45W/75W, T_trip=85°C`) to High-Power (`Iq≤7.0A, OCP≤7800mA, Vdq≤13.2V, cal/SMO≤2.5A, PWM-aware duty=0.85/0.80/0.75 preserving quiet ADC window, Vbus≤29.5V above 28.5V brake chopper, P_axis≤135W / net P_total≤225W with back-to-back regen cancellation, smooth linear thermal foldback 80→93°C down to 40%, T_trip=95°C, and dual-axis fault interlock`). Added `FAULT_OVERPOWER = 13`, `board_flags` bits `0x20 (hp_mode)` & `0x40 (thermal_derate)`, Flash `smo_i_start_a` validation up to `2.5A`, and bumped firmware & Studio to `v1.4.0`. Upgraded **CMFOC Studio** with top-HUD & Tuning-card High-Power Mode switches, mandatory 3-checklist **Safety Confirmation Dialog (`HighPowerSafetyDialog`)** with full limit table & optional one-click starter limits (`6.0A / 12.5V / 7500mA`), live per-axis & net electrical power readout (`W`), thermal-derate badge, and dynamic `±7.0 A` Dashboard TORQUE range/presets (`±5/±2/0 A`). Verified: both `CMFOC31_Release` & `CMFOC30_Release` built with 0 warnings under `-Wall -Wextra -Werror`, `unittest` 12/12 PASS, headless Qt E2E verification PASS, and packaged standalone `CMFOC_Studio_v1.4.0.exe`. |
| 2026-12-18 | **ESP32 Wireless Companion `v2.4` — Full Studio `v1.4.0` Feature Parity & Adjustable Hold-to-Jog** | Synchronized `esp32_wireless/` C bridge (`app_main.c`, `cmfoc_proto.c`, `web_server.c`) and offline mobile WebUI (`v2.4`, `119.3 KB`, `163` DOM bindings verified, 0 external URLs) with all CMFOC `v1.1–v1.4` features: expanded bridge buffers (`ASCII_LINE_MAX=448`, `board[320]`, `params[420]`, `hello=4096`, cached `PWMCFG`/`HPMODE` in handshake & `/api/status`), added `FAULT_OVERPOWER=13`, live HUD net & per-axis electrical power (`W`) + thermal-derate banner (`board_flags & 0x40`), **High-Power Mode (`HPMODE`)** HUD/Tuning toggle + mandatory 3-checkbox Safety Confirmation Modal with starter limits, **Max Speed Limit (`MAXRPM`, `0`=unlimited / `60..60000`)** + 6-arg `LIMIT`, runtime **PWM Frequency (`10–30 kHz`) & Hardware Deadtime (`100–1500 ns`) (`PWMCFG`)** card, sensor-aware **3-Compensation Master Switchboard** (Anti-Cogging / Friction / Deadtime + All-Off), verified Flash `SAVE` feedback, and **per-mode adjustable Hold-to-Jog magnitude** (`−/+` stepper, direct input, mode-tailored quick chips, `localStorage` persistence, and real relative-angle jog in `POS` mode). Built cleanly for `esp32c3_r02` (`RAM 11.3% / Flash 36.1%`, 0 warnings). |
| 2026-12-19 | **`v1.5.0` Milestone Release — VESC Ortega Nonlinear Flux Observer (`FLUX`) & Studio Self-Updater** | Implemented per-axis bidirectional **Nonlinear Flux Observer (`foc_flux_obs.h/.c`, `SENSOR_SENSORLESS_FLUX = 4`)** referencing VESC's `FOC_OBSERVER_ORTEGA_ORIGINAL` architecture: $\lambda^2$-normalized dimensionless radial correction (`gamma = 2000*g / lambda^2`) avoiding float32 scaling overflow across `0.1–500 mWb`, Bernard & Praly (2019) `err_norm <= 0` global-convergence clamp + `0.45/dt` unconditional discrete Euler cap, VESC voltage/duty adaptive gain scaling (`gain_slow` floor `0.05..1.0`), zero-lag `atan2f(eta_b, eta_a)` commutation angle + bidirectional 2nd-order VESC angle-tracking PLL, bumpless `ALIGN → I/f RAMP → ACQ → BLEND → CLOSED` startup with automatic zero-crossing reversal, `FAULT_FLUX_LOCK = 14`, Bank 1 `CMF2/CMF3 → CMF4` seamless auto-migration, `MOTORID` auto-recommendations (`rec_flux_g/rpm/pll`), and 100%-backward-compatible 96 B binary telemetry encoding (`flags[5:4]=3` + `board_flags` bits `8..9`). Upgraded **CMFOC Studio `v1.5.0`** with `FLUX` feedback source, dedicated Card 7 (VESC Ortega tuning + live equivalent $\gamma$ readout), Dashboard `无感 磁链 (VESC)` badge, sensor-aware Calibration gating, Motor ID dialog integration, and GitHub Releases self-updater. Verified offline (hardware bench test deferred by user): both `CMFOC30_Release` (`143.3 KB` Flash / `47.9 KB` RAM) & `CMFOC31_Release` (`145.6 KB` Flash / `47.9 KB` RAM) built with 0 warnings under `-Wall -Wextra -Werror`, 7-case VESC Ortega PMSM numerical simulation PASS (`0.06°–3.67°` error across 2208/X2212/Kinco from `150°` initial phase error), `unittest` 20/20 PASS, headless Qt E2E PASS, and packaged standalone `CMFOC_Studio_v1.5.0.exe` (smoke-tested PASS). |
| 2026-12-19 | **Firmware `app/` Modular Refactoring (`main.c` 2,584 → 75 lines)** | Split monolithic `firmware/app/main.c` into dedicated single-responsibility `.h`/`.c` modules while preserving all real-time 20 kHz ISR hot-path invariants and UART/CAN protocol behavior verbatim: `app_runtime.h/.c` (shared state, HP interlocks, snapshots, fault vectors), `app_drive.h/.c` (20 kHz ADC ISR + 2 kHz outer loop), `app_can_bridge.h/.c` (CAN v1.0 callbacks), `app_telem.h/.c` (BIN/CSV telemetry stream, async EVENT reporter & non-blocking `COGDUMP`/`STEP DUMP` pumps), `app_supervisor.h/.c` (10 Hz thermal foldback/trip + 500 Hz ISR/power/WDT/LED supervisor), and modular UART CLI (`app_cli.h/.c`, `app_cli_reply.h/.c`, `app_cli_cfg.h/.c`, `app_cli_cal.h/.c`). Verified clean build (`-Wall -Wextra -Werror`, 0 warnings) across all 4 targets: `CMFOC30_Release` (`143.6 KB` Flash / `47.9 KB` RAM), `CMFOC30_Debug`, `CMFOC31_Release` (`145.9 KB` Flash / `47.9 KB` RAM), `CMFOC31_Debug`, plus `unittest` 20/20 PASS. |
| 2026-12-21 | **`v1.6.0` — Pluggable User Feedback Source Registry (`foc_feedback`) & Agent Plugin Guide** | Added zero-heap, O(1) ISR-dispatch Feedback Source Plugin Registry (`firmware/foc/foc_feedback.h/.c`, `foc_fb_ops_t`, slots `0..4` built-in + `5..15` user-registered) and auto-discovered `firmware/user_algos/` workspace (`user_fb_register.c`, `fb_template_sensorless.c`, `fb_template_encoder.c`) in both `tools/build.ps1` and `.eide/eide.yml`. Refactored `foc_axis.c`, `app_drive.c`, `app_cli*.c`, `app_can_bridge.c`, `app_telem.c`, and `foc_motor_id.c` to dispatch uniformly through `foc_fb_ops_t` with `vd_inj`/`vq_inj` HFI carrier hook, `FOC_FB_CAP_POS_MIT` zero-speed POS/MIT support, `FAULT_FB_LOCK=15`, `FBSOURCES` / `SENSOR LIST` / `FBPARAM` CLI, 8× float32 `cfg.fb_param[]` persisted in Bank 1 `CMF5` (with seamless `CMF2/3/4→CMF5` auto-migration), and backward-compatible binary telemetry (`board_flags` bits `10..11`). Upgraded CMFOC Studio (`v1.6.0`) to auto-discover user feedback sources via `FBSOURCES` and decode `USER_SL`/`USER_ENC`. Authored comprehensive AI-agent guide [`README_FEEDBACK_PLUGIN.md`](README_FEEDBACK_PLUGIN.md). Verified all 4 firmware targets (including template-enabled smoke build) 0 warnings under `-Wall -Wextra -Werror` and `unittest` 21/21 PASS. |
| 2026-12-22 | **Native-Resolution ABZ Path & 20 kHz Direct ISR Angle Read** | Eliminated 12-bit (`0..4095`) angle quantization bottleneck on CMFOC 3.1 hardware ABZ encoders (`enc_abz.h/.c`, `foc_feedback.h/.c`, `foc_observer.h/.c`, `foc_axis.h/.c`, `app_drive.c`): added 32-bit rollover-safe atomic incremental modulo state (`abz_sample_mod_atomic`) + native `[0, 2π)` float32 `enc_abz_read_rad()` / ISR-safe `enc_abz_read_rad_isr()`, extended `foc_fb_ops_t` with optional `read_enc_rad_2k` & `read_enc_rad_20k` (100% backward-compatible with legacy 12-bit encoder plugins and 12-bit telemetry), added `foc_observer_update_rad_2k()` feeding full CPR precision into the Alpha-Beta Luenberger observer & `omega_fast`, and enabled zero-lag 20 kHz direct hardware ABZ angle reads in `AXIS_RUN`/`AXIS_ENC_CAL` (eliminating 0.5 ms polling lag and bogus 250 µs I2C lag compensation on ABZ). Verified `CMFOC31_Release` (`152.1 KB` Flash / `48.2 KB` RAM), `CMFOC30_Release` (`149.2 KB` Flash / `48.2 KB` RAM), and `CMFOC31_Debug` all build with 0 warnings under `-Wall -Wextra -Werror`, confirmed single-precision-only FPU disassembly for `enc_abz_read_rad_isr`, and `unittest` 21/21 PASS. |
| 2026-12-24 | **`v1.7.0` Milestone Release — Built-In High-Speed Sensorless Six-Step (`SIXSTEP`) & Live CMFOC 3.1 Verification (X2212 + VELOX X2206)** | Promoted `SIXSTEP` (`BLDC6`/`HS6`) from `user_algos/` plugin to a first-class built-in firmware & Studio algorithm (`foc_sixstep.h/.c`, `SENSOR_SENSORLESS_SIXSTEP = 5`, `SENSOR_USER_BASE = 6`, native `SIXSTEP` CLI, `CMF6` Bank 1 Flash persistence with seamless `CMF2..5→CMF6` migration, `board_flags` bits `0x1000`/`0x2000`, and Studio Card 8). Added fast FPU `foc_atan2f()` (`foc_math.h`), chord-interpolated sub-tick commutation, trig reuse in `foc_axis.c` (`2432~2445 cyc` = `12.2 µs` ISR — clean 30 kHz PWM!), discrete-stability-capped `kp_v <= 0.22*Ls/dt` & `fold_gain <= 0.35*Ls/dt` + active d-axis damping/decoupling (`mod=1` default, `mod=0` pure 180° square wave), bumpless deadtime-aware `BLEND→CLOSED` handoff, and fixed inverted anti-windup signs in `foc_sixstep.c` & `foc_axis.c`. Live **CMFOC 3.1** bench PASS (`23.8 V`): **M1 SUNNYSKY X2212-13 980KV** hit **16,966.9 RPM** (`mod=1`, `20 kHz`, `pk=3.42 A`), executed instant saturated-speed reversal `+16,967 → -4,000.0 RPM` (`trim=+0.6°`, `flt=NONE`), and ran pure 180° 6-step (`mod=0`) cleanly at `3k/6k/10,005 RPM`; **M2 VELOX X2206 KV2400 (8 µH)** ran rock-solid up to **15,046.3 RPM** (`1,755 Hz` elec, `30 kHz/150 ns`, `cyc=2437`, `flt=NONE`); **Dual-axis concurrent `START ALL`** held M1 `7,999.5 RPM` + M2 `9,999.0 RPM` simultaneously (`trim=-0.3°/-0.2°`, `T1/T2=25.3/25.7°C`, `flt=NONE`). Verified all 4 targets 0 warnings, `unittest` 21/21 PASS, packaged `CMFOC_Studio_v1.7.0.exe`, and published GitHub Release `v1.7.0`. |
