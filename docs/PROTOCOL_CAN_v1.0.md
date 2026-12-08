# CMFOC_Prog1.0 Unified CAN Protocol Specification (v1.0)

- **Release:** `CMFOC_Prog1.0` (`PROTO_VER = 0x10`)
- **Physical Layer:** `CAN0` (`PB8` RX, `PB9` TX, `AF9`, `PC12` `CAN_STB=0`), Classic CAN 2.0, **1000 kbps** default (`125 / 250 / 500 / 1000 kbps` supported), onboard 120 Ω termination.
- **Default IDs:** `M1 rx_id = 0x001`, `M2 rx_id = 0x002`, `master_id = 0x000` (configurable & Flash-saved).

---

## 1. Standard 11-bit MIT Control & Special Commands (`ID = rx_id`)

### Special Frames (`FF FF FF FF FF FF FF <cmd>`)
| Byte 7 | Action |
| --- | --- |
| `0xFC` | Enable motor output (requires CAN motion authority, valid ALIGN, no fault) |
| `0xFD` | Disable motor output (safe stop) |
| `0xFE` | Zero relative mechanical position (stopped) |
| `0xFB` | Clear recoverable fault |
| `0xF9` / `0xFA` / `0xF8` / `0xF7` | Select `TORQUE` / `SPEED` / `POS` / `MIT` mode (stopped) |

### MIT Impedance Control Frame (8 bytes, Big-Endian Bit-Packed)
- `p_des (16b) | v_des (12b) | kp (12b) | kd (12b) | t_ff (12b)`
- Control law: $\tau = K_p (p_{\text{des}} - p) + K_d (v_{\text{des}} - v) + t_{\text{ff}}$, $I_q = \text{clip}(\tau / K_t, \pm I_{\text{lim}})$
- Default `2208` range preset: `P=±12.5 rad, V=±45 rad/s, Kp=0..1.0, Kd=0..0.02, T=±0.10 N·m`.
- Standard `STD` Mini Cheetah/Damiao preset: `P=±12.5, V=±45, Kp=0..500, Kd=0..5, T=±18 N·m`.

### Immediate Feedback Frame (`ID = master_id`, 8 bytes)
- `byte0`: `(fault << 4) | (rx_id & 0x0F)`
- `byte1..2`: Position `16b` (`MULTI` relative rad or `SINGLE` physical rad)
- `byte3..4[7:4]`: Velocity `12b`
- `byte4[3:0]..5`: Torque `12b`
- `byte6`: `int8_t` MOSFET/board NTC temperature (`°C`)
- `byte7`: `((mode & 0x07) << 5) | ((state & 0x07) << 2) | (flags & 0x03)`

---

## 2. Structured CMFOC v1.0 Command/Query Frames

- **Request ID:** `0x100 + rx_id` (`0x101` for M1, `0x102` for M2)
- **Response ID:** `0x200 + rx_id` (`0x201` for M1, `0x202` for M2)

| `byte0` Cmd | Request Payload | Response Payload |
| --- | --- | --- |
| `0x01` Query Version | `[0x01, 0..]` | `[0x01, fw_maj, fw_min, fw_patch, proto_ver(0x10), hw_rev(30/31), axis_cnt(2), axis_idx(1/2)]` |
| `0x02` Query Status | `[0x02, 0..]` | `[0x02, state, fault, mode, flags, vbus_dV, t_mos_c, can_auth]` |
| `0x03` Set Target | `[0x03, mode(2/3/4), float32_le(4B)]` | `[0x03, err(0=OK), echoed_float32_le(4B)]` |
| `0x04` Set Upload | `[0x04, period_lo, period_hi, pos_multi]` | `[0x04, period_lo, period_hi, pos_multi]` |
