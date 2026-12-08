# CMFOC_Prog — Developer & Agent Handoff Manual

> **Living Architecture, Hardware Reference, Protocol Contract & Progress Ledger**
>
> This file is the single source of truth for human developers and future AI agents working on the **CMFOC3 official firmware & Python Studio ecosystem**. Update the **Development Progress Log** at the end of every milestone.

---

## 1. Project Identity & Unified Versioning

| Field | Value |
| --- | --- |
| **Product / Firmware Name** | `CMFOC_Prog1.0` (semver `1.0.0`) |
| **Unified Protocol Version** | `PROTO_VER = 1.0` (`0x0100`, shared across Firmware UART/CAN + Python Studio GUI) |
| **Primary Hardware Target (Now)** | `CMFOC 3.0` (`CM_FOC3_DUAL Rev A.5`, `GD32F527RMT7` LQFP64 @ 120 MHz IRC16M PLL) |
| **Next Hardware Target (Planned)** | `CMFOC 3.1` (`GD32F527RMT7`, adds dual 32-bit hardware ABZ encoders + PA4 VBUS + PA3/PA2 NTC) |
| **IDE / Build Environment** | VS Code + **EIDE 4.1** (`CMFOC_Prog.code-workspace`, `.eide/eide.yml`) + ARM GNU Toolchain 15.2 (`%USERPROFILE%\.eide\tools\gcc_arm`) |
| **Debugger / Flasher** | **OpenOCD (GD32F527 build)** + **DAPLink (CMSIS-DAP)** |
| **Host Application** | **CMFOC Studio** (`host/cmfoc_studio`, Python 3.12 + PySide6 + PyQtGraph + PySerial) |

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
│   │   └── flash_store.h/.c        # Bank 1 (0x08200000) versioned config + cal + cogging NVM
│   ├── foc/
│   │   ├── foc_math.h              # Fast FPU sin/cos, Clarke/Park, SVPWM, wrap/clip
│   │   ├── foc_types.h             # States, modes, fault bitmasks, motor/loop params, telemetry
│   │   ├── foc_observer.h/.c       # Critically-damped alpha-beta Luenberger observer (int32 turns + frac)
│   │   ├── foc_axis.h/.c           # 20 kHz current loop + 2 kHz outer loop (Open/Torque/Speed/Pos/MIT)
│   │   ├── foc_comp.h/.c           # 256-bin ILC anti-cogging, 10-pt OLS friction ID, 6-pt deadtime+Rs ID
│   │   └── foc_stepcap.h/.c        # Onboard 512-sample 20 kHz current / 1 kHz speed step capture engine
│   ├── protocol/
│   │   ├── proto_uart.h/.c         # Hybrid 1.5 Mbps UART: ASCII CLI + 0xAA 0xBB CRC16 binary frames
│   │   └── proto_can.h/.c          # Unified CMFOC CAN v1.0 (MIT native + mode/upload/query/safety)
│   └── app/
│       └── main.c                  # Deterministic scheduler (20kHz ISR, 2kHz outer, telemetry, supervisor)
├── host/
│   ├── pyproject.toml              # uv / pip dependencies (PySide6, pyqtgraph, pyserial, numpy)
│   ├── run_studio.ps1              # One-click CMFOC Studio launcher
│   └── cmfoc_studio/               # Modular PySide6 + PyQtGraph desktop application
├── docs/                           # Protocol specifications (UART v1.0, CAN v1.0)
├── tests/                          # Host unit tests (protocol framing, CRC16, CAN codecs)
└── tools/
    ├── build.ps1                   # CLI ARM GCC build (mirrors EIDE config)
    ├── export.ps1                  # Post-build HEX/BIN/size helper
    ├── flash.ps1                   # OpenOCD + DAPLink flash & probe script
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

### Phase 4 — Release Packaging, Sensorless & CMFOC 3.1 (`v1.0.0` / `v1.1.0`) *(Future)*
- [ ] PyInstaller Windows EXE packaging + full user/protocol manuals + GitHub Release `v1.0.0`
- [ ] Per-axis Sensorless SMO/PLL estimator selectable from CMFOC Studio
- [ ] `CMFOC_HW_REV_31` target: dual 32-bit ABZ quadrature encoders (`TIMER1`/`TIMER4` + Z EXTI), `PA4` VBUS, `PA3/PA2` NTC, SPI0 encoders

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
