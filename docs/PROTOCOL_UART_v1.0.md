# CMFOC_Prog1.0 UART Hybrid Protocol Specification (v1.0)

- **Release:** `CMFOC_Prog1.0` (`PROTO_VER = 0x10`, string `"1.0"`)
- **Physical Layer:** `USART2` (`PC10` TX / `PC11` RX, 3.3 V TTL), **1,500,000 bps** (8N1, no flow control; crystal-locked on 8 MHz HXTAL @ 200 MHz core / 50 MHz APB1, +1.01% exact).
- **Framing:** Printable ASCII commands/replies (`0x09, 0x0A, 0x0D, 0x20..0x7E`) cleanly interleaved with `0xAA 0xBB` non-ASCII binary telemetry frames.

---

## 1. Binary Telemetry Frame (`TYPE = 0x01`, Dual-Axis)

| Offset | Size | Field | Description |
| --- | --- | --- | --- |
| 0 | 2 B | `SYNC` | `0xAA 0xBB` (non-ASCII sync header) |
| 2 | 1 B | `VER` | `0x10` (Protocol `v1.0`) |
| 3 | 1 B | `TYPE` | `0x01` (Dual-axis telemetry) |
| 4 | 1 B | `LEN` | `96` (`0x60`) |
| 5 | 96 B | `PAYLOAD` | Little-endian packed struct (`16 B header + 2 × 40 B axis`) |
| 101 | 2 B | `CRC16` | Little-endian CRC-16/CCITT-FALSE (`poly=0x1021`, `init=0xFFFF`) over bytes `[2..100]` |

Total wire size: **103 bytes/frame** (500 Hz = 51.5 KB/s = 34.3% of 1.5 Mbps link).

### Header (16 B, `<IIHhhH`)
- `seq (u32)`: Monotonic packet sequence number
- `uptime_ms (u32)`: MCU millisecond uptime
- `vbus_mv (u16)`: DC bus voltage in mV
- `t1_c10 (i16)`, `t2_c10 (i16)`: M1/M2 NTC temperatures in `0.1 °C`
- `board_flags (u16)`: `bit0=flt_ok`, `bit1=flash_valid`, `bit2=can_ready`, `bit3=can_auth`, `bit4=can_bus_off`, `bit5=hp_mode`, `bit6=thermal_derate`, `bit8=m1_flux_obs`, `bit9=m2_flux_obs`, `bit10=m1_user_fb`, `bit11=m2_user_fb`

### Per-Axis Block ×2 (40 B each, `<BBBBHHhhhhhHiiiiHh`)
- `state (u8)`: `0=CAL_ADC, 1=READY, 2=BOOT, 3=ENC_CAL, 4=RUN, 5=FAULT, 6=COG_CAL, 7=FRIC_CAL, 8=DT_CAL, 9=STEP_CAP, 10=MOTOR_ID`
- `fault (u8)`: `0=NONE, 1=CLOCK, 2=ADC_OFFSET, 3=ADC_TIMEOUT, 4=TIMING, 5=BUS_RANGE, 6=DRIVER_BKIN, 7=OVERCURRENT, 8=OVERTEMP, 9=ENC_LOSS, 10=ENC_CAL, 11=OVERSPEED, 12=SMO_LOCK, 13=OVERPOWER, 14=FLUX_LOCK, 15=FB_LOCK`
- `mode (u8)`: `0=OFF, 1=OPEN, 2=TORQUE, 3=SPEED, 4=POS, 5=MIT`
- `flags (u8)`: `bit0=bridge_on`, `bit1=enc_ok`, `bit2=enc_cal`, `bit3=cur_explicit`, `bits[5:4]=sensor_type` (`0=AS5600, 1=SPI, 2=ABZ, 3=SENSORLESS`; when `board_flags & (0x0400<<ax)`, decodes as `5=USER_SL` if `bits[5:4]==3` else `6=USER_ENC`; otherwise when `bits[5:4]==3` and `board_flags & (0x0100<<ax)`, decodes as `4=FLUX` VESC Nonlinear Flux Observer — 100% backward-compatible!), `bit6=ff_enable`, `bit7=comp_active`
- `enc_raw (u16)`: 12-bit encoder raw count `[0..4095]`
- `duty_pm (u16)`: PWM duty spread in permille `[0..1000]`
- `id_ma, iq_ma, iq_ref_ma (i16)`: dq currents in mA
- `vd_mv, vq_mv (i16)`: dq voltages in mV
- `peak_ma (u16)`: Peak phase current in mA
- `rpm_c10, rpm_ref_c10 (i32)`: Mechanical velocity & ref in `0.1 RPM`
- `pos_cdeg, pos_ref_cdeg (i32)`: Multi-turn relative position & ref in `0.01 deg`
- `isr_us_c10 (u16)`: Peak 20 kHz ISR time in `0.1 µs`
- `theta_e_mrad (i16)`: Electrical angle in mrad

---

## 2. ASCII CLI Command Reference

All commands end with `\r\n` or `\n` and are case-insensitive. Axis selector `<m>` accepts `1`, `2`, or `ALL`.

| Category | Commands |
| --- | --- |
| **System** | `PING`, `VERSION`, `BOARD`, `STATUS`, `PARAMS [m]`, `COMP [m]`, `ENCDIAG`, `FBSOURCES`, `HELP` |
| **Telemetry** | `TELEM OFF`, `TELEM BIN <5..1000>`, `TELEM CSV <5..250>`, `KEEP [ms\|OFF]` |
| **Control** | `MODE <m> <OFF\|OPEN\|TORQUE\|SPEED\|POS\|MIT>`, `START <m>`, `STOP [m]`, `CLEAR [m]`, `ZERO [m]` |
| **Targets** | `OPEN <m> <vq_V> <rpm> [vd_V]`, `IQ <m> <A>`, `RPM <m> <rpm>`, `POS <m> <deg>`, `MIT <m> <p> <v> <kp> <kd> <t>` |
| **Motor/Sensor** | `MOTOR <m> <pp> <Rs> <Ls_mH> <flux_mWb>`, `SENSOR <m> <NAME\|ALIAS\|ID>`, `SENSOR LIST`, `FBSOURCES`, `FBPARAM <m> <SHOW\|RESET\|SET v0..v7\|<idx\|name> <val>>` |
| **Tuning** | `TUNE <m> CUR <bw_hz>`, `TUNE <m> CURPI <kp> <ki>`, `TUNE <m> SPD <kp> <ki> [accel]`, `TUNE <m> POS <kp> <kd> [vmax]`, `TUNE <m> OBS <pll> <lpf> [lag_us]`, `TUNE <m> FF <0\|1>` |
| **Limits/NVM** | `LIMIT <m> <iq_A> [vlim_V] [ocp_mA] [cal_A] [max_rpm]`, `MAXRPM <m> <0\|60..60000>` (`0` = unlimited), `HPMODE [0\|1\|OFF\|ON\|SHOW]` (High-Power Mode unlock; cold-boots OFF; requires stopped bridges), `DEFAULTS [m]`, `CAL <m>`, `SAVE`, `LOAD`, `ERASE` |
| **PWM/Deadtime** | `PWMCFG [SHOW]`, `PWMCFG <10000..30000> [100..1500]` (runtime 10–30 kHz carrier & 100–1500 ns 4-segment hardware deadtime; requires stopped bridges, persists via `SAVE`), `DEADTIME <100..1500>` |
| **Anti-Cogging** | `COGCAL <1\|2>` (256-bin bidirectional ILC; repeat for iterative refinement), `COGCLEAR [m]`, `COGGAIN <m> <0..1.5>`, `COGDUMP <1\|2>` |
| **Friction/Deadtime** | `FRICCAL <1\|2>`, `FRIC <m> <ON\|OFF>`, `FRICSET <m> <ic_mA> <bv_uA_rpm> [vtrans]`, `FRICDATA <1\|2>`, `DTCAL <1\|2>`, `DT <m> <ON\|OFF>`, `DTSET <m> <ns> [blend_mA]` |
| **Auto Motor ID** | `MOTORID <1\|2> [I_test_A] [FULL\|STATIC]` (stages Rs+dt, Ls, PP+dir+zero, Flux+KV+Kt & recommended IMC/SMO without overwriting active config), `MOTORID SHOW <1\|2>`, `MOTORID APPLY <1\|2> [mask]` (`bit0=MODEL, bit1=DT, bit2=ALIGN, bit3=TUNING`) |
| **Step Capture** | `STEP <1\|2> CUR <amp_A> [len]`, `STEP <1\|2> CURQ <amp_A> [len]`, `STEP <1\|2> SPD <base_rpm> <target_rpm> [len]`, `STEP DUMP` |
| **Sensorless & ABZ** | `SENSOR <m> <AS5600\|SPI\|ABZ\|SENSORLESS\|FLUX>`, `SMO <m> <gain_V> <i_start_A> <handoff_rpm> [pll_hz]`, `FLUX <m> <gain> <i_start_A> <handoff_rpm> [pll_hz] [gain_slow]`, `ABZ <m> <cpr>` |
| **CAN0** | `CAN SHOW`, `CAN MODE <ENABLE\|DISABLE>`, `CAN BAUD <125..1000>`, `CAN ID <1\|2> <rx> <master>`, `CAN UPLOAD <0\|ms>`, `CAN POS <SINGLE\|MULTI>`, `CAN PRESET <2208\|STD>`, `CAN TIMEOUT <ms>`, `CAN FEEDBACK`, `CAN LOOPBACK` |

### Fault Code Table (`fault` field in binary telemetry & `STATUS`)
`0=NONE, 1=CLOCK, 2=ADC_OFFSET, 3=ADC_TIMEOUT, 4=TIMING, 5=BUS_RANGE, 6=DRIVER_BKIN, 7=OVERCURRENT, 8=OVERTEMP, 9=ENC_LOSS, 10=ENC_CAL, 11=OVERSPEED, 12=SMO_LOCK, 13=OVERPOWER, 14=FLUX_LOCK, 15=FB_LOCK`

### Async Auto Motor ID Events (`MOTORID`)
- `EVENT ID_STEP M<1|2> step=<1..5> name=<RS|LS|PP|FLUX|DONE> rs=<ohm> ls_mh=<mH> pp=<n>`
- `EVENT ID_DONE M<1|2> mode=<FULL|STATIC> pp=<n> pp_auto=<0|1> pp_err=<f> rs=<ohm> ls_mh=<mH> flux_mwb=<mWb> dt_ns=<ns> kv=<rpm/v> kt=<mNm/A> dir=<±1> zero=<rad> cal_err=<deg> rec_bw=<Hz> rec_smo_g=<V> rec_smo_i=<A> rec_smo_rpm=<rpm> rec_smo_pll=<Hz> rec_flux_g=<g> rec_flux_rpm=<rpm> rec_flux_pll=<Hz> qual=<0..100> warn=<0xXX>`
- `EVENT ID_FAIL M<1|2> step=<1..4> code=<1..6> msg=<OPEN_PHASE|RS_RANGE|LS_RANGE|ENC_LOSS|PP_FAIL|FLUX_FAIL>`
- `warn` bitmask: `0x01=CURRENT_CLAMPED, 0x02=RS_RESIDUAL, 0x04=LOW_SNR_LS, 0x08=PP_NOISY, 0x10=FLUX_LOW_EMF, 0x20=FLUX_SLIP`.
