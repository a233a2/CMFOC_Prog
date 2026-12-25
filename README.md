# CMFOC_Prog1.0 — CMFOC3 Official Dual-Axis FOC Firmware & Python Studio

[![Official Product Page](https://img.shields.io/badge/Official%20Page-a233a2.github.io%2FCMFOC-38BDF8?style=for-the-badge&logo=githubpages&logoColor=white)](https://a233a2.github.io/CMFOC/)
[![Release v1.8.1](https://img.shields.io/badge/Release-CMFOC__Prog%20v1.8.1-10B981?style=for-the-badge&logo=github&logoColor=white)](https://github.com/a233a2/CMFOC_Prog/releases/tag/v1.8.1)

> **Official Showcase Page:** [**https://a233a2.github.io/CMFOC/**](https://a233a2.github.io/CMFOC/) (Source repo: [`a233a2/CMFOC`](https://github.com/a233a2/CMFOC))  
> **Latest Release:** `CMFOC_Prog v1.8.1` (Unified Protocol `v1.0`)  
> **Hardware Targets:** `CMFOC 3.0` (`CM_FOC3_DUAL Rev A.5`, live verified) & `CMFOC 3.1` (`GD32F527RMT7`, dual 32-bit hardware ABZ + SPI0 + I2C + CAN)  
> **Feedback Modes:** Per-Axis Configurable **Sensored (`AS5600` / `SPI0` / `ABZ`)**, **Built-in Sensorless (`SMO + PLL` / `VESC Ortega Flux Observer + PLL` / `High-Speed Six-Step Commutation`)**, and **User-Registered Custom Algorithms** (HFI, EKF, MRAS, Hall, BiSS-C, etc. via `firmware/user_algos/`) — see [**`README_FEEDBACK_PLUGIN.md`**](README_FEEDBACK_PLUGIN.md)!

---

## Flagship Features (`v1.0.0` Complete)

- **Clean Modular Bare-Metal FOC Firmware (C11, `-Wall -Wextra -Werror`, 0 Warnings)**
  - Layered architecture (`bsp/` → `devices/` → `foc/` → `protocol/` → `app/`) with compile-time `CMFOC_HW_REV_30` / `CMFOC_HW_REV_31` board isolation.
  - **20 kHz 180° interleaved dual-axis current loops** (`TIMER0` M1 + `TIMER7` M2, `11.4~15.5 µs` peak ISR) with **IMC bandwidth** or **explicit Kp/Ki** tuning + decoupling/BEMF feedforward + low-side quiet-window ADC alignment.
  - **Per-Axis Sensored & Sensorless Feedback** (configurable live from CMFOC Studio):
    - **AS5600 I2C** (`I2C0`/`I2C1` concurrent 2 kHz + 9-clock bus recovery + critically-damped α-β Luenberger observer + low-lag 140 Hz `omega_fast` for MIT damping).
    - **Bidirectional Sensorless SMO + Normalized Quadrature PLL** (`foc_smo.c`): exact-exponential current observer (unconditionally stable for any `Rs`/`Ls`), d-axis I/f + virtual damper cage startup, bumpless blend, automatic zero-crossing reversal, and live-verified **`0.0° ~ 3.8°`** electrical tracking error vs physical encoder!
    - **Bidirectional Sensorless Nonlinear Flux Observer (VESC Ortega + PLL)** (`foc_flux_obs.c`, `v1.5.0`): $\lambda^2$-normalized VESC Ortega magnetic flux observer with Bernard-Praly global-convergence clamp, adaptive low-duty gain floor (`gain_slow`), zero-lag instantaneous flux angle extraction, bidirectional 2nd-order angle-tracking PLL, and lower handoff speed!
    - **CMFOC 3.1 Dual 32-bit Hardware ABZ (`TIMER1`/`TIMER4` + Z EXTI)** & **Shared SPI0 14-bit (`MT6701`/`AS5048A`)**.
    - **Built-in High-Speed Sensorless Six-Step Commutation (`SIXSTEP` / `BLDC6` / `HS6`, ID `5`, `foc_sixstep.c`)**: First-class built-in firmware algorithm (with dedicated `SIXSTEP` CLI, `CMF6` Flash persistence, and Studio Card 8) tailored for high-KV, low-R/low-L brushless motors (live-verified on `CMFOC 3.1` with `SUNNYSKY X2212-13 980KV` up to **16,967 RPM** + full-speed reversal & `VELOX X2206 KV2400` 8 µH up to **15,046 RPM** @ 30 kHz PWM, plus concurrent dual-axis operation) — combines an exact-radial ZOH virtual-flux observer (26 krad/s PLL ceiling), auto-timing $I_d=0$ phase servo, discrete-stability-capped ($L_s/T_s$) torque-current & active d-axis damping, volt-second-exact sub-tick 180° six-step hexagonal commutation (`mod=0` forced 6-step / `mod=1` smooth-to-hex overmodulation default), and per-tick peak-current foldback protection.
    - **Pluggable Custom Feedback Source Registry (`foc_feedback.h` + `firmware/user_algos/`)**: O(1) ISR-dispatch plugin API (`foc_fb_ops_t`, user IDs `6..15`) allowing users & AI agents to register custom sensorless estimators (HFI with `vd_inj`/`vq_inj`, direct-voltage / hexagonal overmodulation via `FOC_FB_OUT_DIRECT_DQ_VOLT | FOC_FB_OUT_HEX_OVERMOD`, EKF, MRAS, ESO, Active Flux) or custom physical sensors (Hall, BiSS-C, Tamagawa) without editing core FOC/CLI/Flash code, complete with `FBSOURCES`/`FBPARAM` CLI, 8× float32 Bank 1 `CMF6` persistence, shadow-encoder ground-truth error, and Studio auto-discovery!
  - **5 Control Modes per axis**: `OPEN`, `TORQUE`, `SPEED`, `POS` (cascaded PD), `MIT` impedance.
  - **Phase 3 Advanced Compensation & Diagnostics**:
    - 256-bin Bidirectional ILC **Anti-Cogging** (`-45% ~ -55%` low-speed ripple reduction) persisted in Bank 1 Page 1 (`0x08201000`).
    - 10-point Bidirectional OLS **Friction ID & Smooth Feedforward**.
    - 6-point Locked-Rotor **Deadtime + Rs ID** & 20 kHz αβ voltage compensation.
    - Onboard 512-sample **20 kHz Current & 1 kHz Speed Step Capture** with bandwidth (`0.35/tr`) analysis.
  - **Bank 1 Flash NVM** (`0x08200000` + `0x08201000`, 64-bit ECC + CRC32, auto-migration `CMF2 → CMF3`) isolated from Bank 0 firmware so reflashing never erases calibrations.
- **1.5 Mbps Hybrid UART Protocol (`v1.0`)**
  - `USART2` (`PC10`/`PC11`) at **`1,500,000 bps`** (0.00% baud error) with interleaved ASCII CLI + `0xAA 0xBB` CRC-16/CCITT binary dual-axis telemetry up to **1000 Hz** (`rxerr=0, txdrop=0`).
- **Unified CAN 2.0 Protocol (`v1.0` @ 1 Mbps) & 250 Hz Bilateral Teleop**
  - Native 11-bit **MIT Impedance** frames (`0x01`/`0x02` → `0x00`) + structured query/command frames (`0x100+id` → `0x200+id`).
  - Built-in **250 Hz Colgate Passive Virtual-Coupling-Shaft** bilateral force-feedback teleop over CANable 2.0 SLCAN (`0.07 rad/s` stillness, `0.02°–0.48°` pull-in accuracy).
- **CMFOC Studio Desktop GUI (`PySide6 + PyQtGraph` + Standalone Windows `.exe`)**
  - "Obsidian Lab" dark precision UI with M1 Cyan / M2 Amber identity, 60 FPS oscilloscope + CSV recorder, interactive FOC block diagram, sensored/sensorless/ABZ/SMO/FLUX/SIXSTEP tuning workbench, 3-subtab calibration/FFT/step-bandwidth analyzer, live SLCAN console, **Motor Audio / Singing Workbench (`🎵 电机发声`: MIDI/RTTTL dual-motor polyphonic duet, zero-ffmpeg MP3/WAV/FLAC/M4A direct Motor-Speaker streaming & melody extraction, 2-octave mouse/keyboard virtual piano, and 120–3200 Hz acoustic resonance sweep)**, and interactive CLI terminal.
- **Turnkey EIDE 4.1 + VS Code Environment**
  - Open `CMFOC_Prog.code-workspace` in VS Code with **EIDE 4.1** — includes all 4 targets (`CMFOC30_Release`, `CMFOC30_Debug`, `CMFOC31_Release`, `CMFOC31_Debug`) with OpenOCD + DAPLink flashing.

---

## Quick Start

### 1. Build & Flash Firmware (CLI or EIDE)

```powershell
# Build CMFOC 3.0 Release (or CMFOC31_Release for CMFOC 3.1 hardware)
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\build.ps1 -Target CMFOC30_Release
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\build.ps1 -Target CMFOC31_Release

# Flash via OpenOCD + DAPLink (CMSIS-DAP)
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\flash.ps1 -Target CMFOC30_Release
```

### 2. Launch or Package CMFOC Studio GUI

```powershell
# Run from source (Python 3.12 + PySide6 + pyqtgraph + pyserial + numpy)
powershell -NoProfile -ExecutionPolicy Bypass -File .\host\run_studio.ps1

# Build standalone Windows executable (dist/CMFOC_Studio_v1.0.0.exe)
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\package_studio.ps1
```

### 3. CMFOC Firmware Flasher (DAPLink Online/Offline GUI)

Standalone PySide6 flasher in [`flasher/`](flasher/) supporting **GitHub auto-sync** for both **CMFOC_Prog (Official Servo)** and **CMFOC_XCP_Simulink (Research XCP)** releases, one-click latest firmware flashing, version picker, SHA256 verification, and offline drag-and-drop `.hex/.bin/.elf` flashing with bundled OpenOCD:

```powershell
# Run from source
powershell -NoProfile -ExecutionPolicy Bypass -File .\flasher\run_flasher.ps1

# Build standalone Windows executable with bundled OpenOCD (dist/CMFOC_Flasher_v1.0.0.exe)
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\package_flasher.ps1 -Version 1.0.0
```

### 4. Automated Tests & Bench Verification

```powershell
# Offline unit tests (protocol framing, CRC16, CAN codecs, step analyzer, Phase 4 SMO/sensor bitfields)
.\host\.venv\Scripts\python.exe -m unittest discover -s tests -v

# Live CMFOC 3.0 bench verification
.\host\.venv\Scripts\python.exe .\tools\bench_verify.py --port COM10 --baud 1500000 --can-port COM13 --mode all
.\host\.venv\Scripts\python.exe .\tools\verify_phase3.py --port COM10 --can-port COM13
```

---

## Documentation

- **Custom Feedback Source Plugin Guide (AI Agent & Algorithm Developer README)**: [`README_FEEDBACK_PLUGIN.md`](README_FEEDBACK_PLUGIN.md)
- **User & Quick-Start Manual (中文官方手册)**: [`docs/USER_MANUAL_v1.0.md`](docs/USER_MANUAL_v1.0.md)
- **UART 1.5 Mbps Protocol Specification**: [`docs/PROTOCOL_UART_v1.0.md`](docs/PROTOCOL_UART_v1.0.md)
- **CAN 2.0 Unified Protocol Specification**: [`docs/PROTOCOL_CAN_v1.0.md`](docs/PROTOCOL_CAN_v1.0.md)
- **Developer & Agent Handoff Architecture**: [`AGENT.md`](AGENT.md)
