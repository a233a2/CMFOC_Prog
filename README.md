# CMFOC_Prog1.0 — CMFOC3 Official Dual-Axis FOC Firmware & Python Studio

> **Unified Release:** `CMFOC_Prog1.0` (`v1.0.0`, Protocol `v1.0`)  
> **Hardware:** `CMFOC 3.0` (`GD32F527RMT7` @ 120 MHz, Dual DRV8300 + INA181A1) · Architected for `CMFOC 3.1` (32-bit ABZ) & Sensorless Expansion

---

## Key Features (`CMFOC_Prog1.0` — Phase 1 & Phase 2 Verified)

- **Clean Modular Bare-Metal FOC Firmware (C11, `-Wall -Wextra -Werror`)**
  - Strict layered design (`bsp/` → `devices/` → `foc/` → `protocol/` → `app/`), cleanly separating `CMFOC 3.0` and `CMFOC 3.1` hardware profiles.
  - **20 kHz 180° interleaved dual-axis current loops** (M1 `TIMER0` + M2 `TIMER7`, ~1.7 µs peak ISR) with both **IMC bandwidth tuning** and **explicit Kp/Ki** tuning + decoupling/BEMF feedforward.
  - **2 kHz dual concurrent AS5600 I2C** (`I2C0` + `I2C1` with explicit `0x0C` pointer + 9-clock bus recovery) + **critically-damped α-β Luenberger observer** with exact `int32 turns + float frac_rad` multi-turn tracking (zero long-term drift).
  - **5 Control Modes per axis**: `OPEN`, `TORQUE`, `SPEED`, `POS` (cascaded PD), `MIT` impedance.
  - **Auto Bidirectional ALIGN** + **Bank 1 Flash NVM** (`0x08200000`, 64-bit ECC doubleword + CRC32) isolated from Bank 0 firmware so reflashing preserves calibration & config.
  - **Hardware Safety**: Latched hardware `BKIN` (`OAEN=0`), `FWDGT` watchdog, bus/temp/OCP/overspeed/encoder-loss guards, safe idle boot (never auto-spins).
- **High-Speed 1.5 Mbps Hybrid UART Protocol (`v1.0`)**
  - `USART2` (`PC10`/`PC11`) running at **`1,500,000 bps`** (exact divider 20 @ 30 MHz APB1, 0.00% baud error, verified lossless on CH343).
  - Interleaved human-readable **ASCII CLI** + **`0xAA 0xBB` CRC-16/CCITT binary telemetry** streaming both axes at **100–1000 Hz**.
- **Unified CAN Protocol (`v1.0`, Classic CAN 2.0 @ 1 Mbps)**
  - Native 11-bit **MIT Impedance** frames (`M1=0x01`, `M2=0x02`, `Master=0x00`) + structured query/command frames (`0x100+id` → `0x200+id`) for version, status, targets, periodic upload, and single/multi-turn position feedback.
- **CMFOC Studio Desktop GUI (`PySide6 + PyQtGraph`)**
  - Bespoke dark precision-instrument UI ("Obsidian Lab") with distinct **M1 Cyan / M2 Amber** color coding.
  - Custom antialiased vector rotor angle dials, **60 FPS multi-channel oscilloscope** with fixed-memory NumPy ring buffers (safe for 24h+ continuous runs) & streaming-to-disk CSV recorder.
  - Motor & feedback source configuration (ready for Sensored / Sensorless / ABZ), live PID tuning, guided ALIGN calibration, **built-in CANable SLCAN live CAN console**, and interactive CLI terminal.
- **Turnkey EIDE 4.1 + VS Code Environment**
  - Open `CMFOC_Prog.code-workspace` in VS Code with **EIDE** installed — build, flash via **OpenOCD + DAPLink**, and debug out of the box.

---

## Quick Start

### 1. Build & Flash Firmware (CLI or EIDE)

```powershell
# Build firmware (matches EIDE CMFOC30_Release target)
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\build.ps1 -Target CMFOC30_Release

# Flash via OpenOCD + DAPLink (CMSIS-DAP)
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\flash.ps1 -Target CMFOC30_Release
```

### 2. Launch CMFOC Studio GUI

```powershell
# First-time setup (creates host/.venv with Python 3.12 + PySide6 + pyqtgraph + pyserial + numpy)
cd host
uv venv --python 3.12 .venv
uv pip install --python .venv\Scripts\python.exe PySide6 pyqtgraph pyserial numpy
cd ..

# Launch GUI
powershell -NoProfile -ExecutionPolicy Bypass -File .\host\run_studio.ps1
```

### 3. Automated Tests & Bench Verification

```powershell
# Offline protocol & CAN codec unit tests
.\host\.venv\Scripts\python.exe -m unittest discover -s tests -v

# Live CMFOC 3.0 hardware verification (1.5 Mbps UART + 500 Hz binary + CANable + dual-axis motion)
.\host\.venv\Scripts\python.exe .\tools\bench_verify.py --port COM10 --baud 1500000 --can-port COM13 --mode all
```

---

## Documentation & Handoff

- See [`AGENT.md`](AGENT.md) for full architecture, hardware pinout matrix (`CMFOC 3.0` vs `CMFOC 3.1`), protocol contracts, safety invariants, and phased roadmap (`Phase 1–4`).
