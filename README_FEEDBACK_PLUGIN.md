# CMFOC Feedback Source Plugin Guide (For AI Agents & Algorithm Developers)

> **Target Audience:** AI coding agents and motor-control engineers integrating custom position/velocity estimation algorithms or custom physical sensors into **CMFOC_Prog (`v1.6.0+`)** on `CMFOC 3.0` / `CMFOC 3.1` (`GD32F527RMT7`, Cortex-M33 @ 200 MHz).
>
> **Core Promise:** You do **NOT** need to modify `foc_axis.c`, `app_drive.c`, `app_cli_cfg.c`, `app_cli_reply.c`, `app_telem.c`, `flash_store.c`, or `sensor_iface.h` to add a new feedback source. CMFOC provides a **zero-heap, O(1)-dispatch Feedback Source Plugin Registry** (`firmware/foc/foc_feedback.h`), automatic build discovery (`firmware/user_algos/`), generic Flash-persisted parameters (`fb_param[8]`), dynamic UART CLI (`FBSOURCES` / `SENSOR` / `FBPARAM`), automatic shadow-encoder ground-truth error measurement, and runtime auto-discovery in **CMFOC Studio**.

---

## 1. Agent 5-Step Quick Start (TL;DR)

When asked to register a new algorithm (e.g., **HFI**, **EKF**, **Active Flux**, **MRAS**, **ESO/LADRC**, **Super-Twisting SMO**, **Hall**, **BiSS-C**, **Tamagawa**, **MA730**, etc.) as a CMFOC feedback source, execute these exact 5 steps:

1. **Choose the feedback kind & capabilities (`foc_feedback.h`):**
   - **Sensorless estimator / observer (20 kHz ISR domain):** `kind = FOC_FB_KIND_SENSORLESS`
   - **Physical encoder / sensor (2 kHz polling domain):** `kind = FOC_FB_KIND_ENCODER`
2. **Create your module under `firmware/user_algos/`** (auto-compiled & auto-included by both `tools/build.ps1` and VS Code EIDE 4.1):
   - Copy `firmware/user_algos/fb_template_sensorless.{h,c}` **or** `firmware/user_algos/fb_template_encoder.{h,c}`.
   - Rename files, struct/state prefixes, and the exported `const foc_fb_ops_t g_fb_<name>_ops`.
   - Implement your algorithm strictly following the **Hard Real-Time & Safety Invariants** in Section 4.
3. **Register 1 line in `firmware/user_algos/user_fb_register.c`:**
   ```c
   #include "fb_my_algo.h"

   void user_fb_register_all(void)
   {
       (void)foc_fb_register(&g_fb_my_algo_ops);
   }
   ```
4. **Build all firmware targets with 0 warnings (`-Wall -Wextra -Werror`) and run unit tests:**
   ```powershell
   powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\build.ps1 -Target CMFOC31_Release
   powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\build.ps1 -Target CMFOC30_Release
   .\host\.venv\Scripts\python.exe -m unittest discover -s tests -v
   ```
5. **Flash & verify via UART CLI (1.5 Mbps) or CMFOC Studio:**
   ```text
   FBSOURCES                     # Confirm your algorithm appears with id >= 6 & hw_ok=1
   SENSOR 1 MY_ALGO              # Switch M1 to your algorithm (motor must be stopped)
   FBPARAM 1 SHOW                # Inspect default fb_param[0..7] values & names
   FBPARAM 1 GAIN 1.5            # Tune parameters live by name or index (0..7)
   MODE 1 SPEED
   RPM 1 300
   START 1
   STATUS                        # Inspect stage, ISR cycles (cyc), and err=...mrad vs physical encoder
   STOP 1
   SAVE                          # Persist sensor_type & fb_param[0..7] to Bank 1 Flash (CMF6)
   ```

---

## 2. Architecture & File Ownership Map

### Files You CREATE / EDIT (User Space)
| Path | Action | Purpose |
| --- | --- | --- |
| `firmware/user_algos/fb_<name>.h` | **Create** | Declares `extern const foc_fb_ops_t g_fb_<name>_ops;` |
| `firmware/user_algos/fb_<name>.c` | **Create** | Implements static per-axis state `[CMFOC_AXIS_COUNT]` and `foc_fb_ops_t` callbacks |
| `firmware/user_algos/user_fb_register.c` | **Edit (2 lines)** | `#include` your header and call `(void)foc_fb_register(&g_fb_<name>_ops);` |

### Core Files You DO NOT NEED TO TOUCH (Read-Only References)
| Path | Role |
| --- | --- |
| `firmware/foc/foc_feedback.h` / `.c` | Registry API, `foc_fb_ops_t` contract, and built-in adapters (`AS5600`/`SPI`/`ABZ`/`SMO`/`FLUX`/`SIXSTEP`) |
| `firmware/foc/foc_smo.c`, `foc_flux_obs.c`, `foc_sixstep.c` | Battle-tested production references for 20–30 kHz sensorless observers & direct-voltage 6-step hex commutation |
| `firmware/devices/enc_spi.c`, `enc_abz.c` | Production references for 2 kHz physical encoders |
| `firmware/foc/foc_axis.c` | Dispatches `step_20k`, `vd_inj`/`vq_inj`, `record_voltage_20k`, `snapshot_2k`, `request_reversal`, and shadow encoder error |
| `firmware/app/app_cli_cfg.c` & `app_cli_reply.c` | Automatically handles `FBSOURCES`, `SENSOR <m> <NAME\|ALIAS\|ID>`, `FBPARAM`, `STATUS`, `PARAMS` |
| `firmware/devices/flash_store.c` | Automatically persists `sensor_type` (ID `6..15`) & `fb_param[0..7]` in Bank 1 Flash (`CMF6`, auto-migrates `CMF2/3/4/5`) |
| `tools/build.ps1` & `.eide/eide.yml` | Automatically compiles all `.c` files placed inside `firmware/user_algos/` |

### Built-in & User Feedback Source ID Table
| ID | Constant / Slot | CLI Name | Aliases | Kind |
| --- | --- | --- | --- | --- |
| `0` | `SENSOR_AS5600_I2C` | `AS5600` | — | `FOC_FB_KIND_ENCODER` |
| `1` | `SENSOR_SPI_MAG` | `SPI` | — | `FOC_FB_KIND_ENCODER` |
| `2` | `SENSOR_ABZ_ENC` | `ABZ` | — | `FOC_FB_KIND_ENCODER` (CMFOC 3.1 only) |
| `3` | `SENSOR_SENSORLESS_SMO` | `SENSORLESS` | `SMO` | `FOC_FB_KIND_SENSORLESS` |
| `4` | `SENSOR_SENSORLESS_FLUX` | `FLUX` | `NFO`, `ORTEGA` | `FOC_FB_KIND_SENSORLESS` |
| `5` | `SENSOR_SENSORLESS_SIXSTEP` | `SIXSTEP` | `BLDC6`, `HS6` | `FOC_FB_KIND_SENSORLESS` (built-in high-speed 6-step hex + auto-timing) |
| `6..15` | `SENSOR_USER_BASE` .. `15` | User-defined (`FOC_FB_ID_AUTO` recommended) | Up to 3 | `ENCODER` or `SENSORLESS` |

> **Tip:** Set `.id = FOC_FB_ID_AUTO` (`0xFFU`) unless your external tooling requires a pinned numeric ID in `6..15`. Names and aliases MUST be **UPPERCASE ASCII** (no spaces), because the UART CLI uppercases incoming commands before lookup.

---

## 3. Complete `foc_fb_ops_t` Plugin Contract

Defined in `firmware/foc/foc_feedback.h`:

### 3.1 Capability Flags (`ops.caps`)
Combine any applicable flags with `|`:

| Flag | Meaning | Recommended For |
| --- | --- | --- |
| `FOC_FB_CAP_POS_MIT` | Unlocks `MODE_POS` and `MODE_MIT` in `START`, CAN enable, and 2 kHz outer loop | All `ENCODER` sources; zero-speed `SENSORLESS` sources (e.g., **HFI**, **HFI+Flux hybrid**) |
| `FOC_FB_CAP_INCREMENTAL` | Mechanical origin is lost on MCU reboot → `flash_store_load()` clears `elec_zero` and requires fresh `CAL` | Incremental encoders (ABZ, relative Hall without absolute index) |
| `FOC_FB_CAP_REGEN_BRAKE` | Allows 4-quadrant / regenerative braking (`-iq_lim..+iq_lim`) in `FOC_FB_STAGE_CLOSED` (above `1.5 * min_rpm`, or down to 0 RPM when `min_rpm == 0`) | Low-lag observers (Flux Observer, EKF, HFI) |
| `FOC_FB_CAP_LOW_R_IF_DAMP` | Enables hybrid passive q-axis damping when `Rs < 1.0 Ω` during `FOC_FB_STAGE_RAMP` / `FOC_FB_STAGE_ACQ` | I/f-started BEMF/Flux observers on low-R drone/BLDC motors |
| `FOC_FB_CAP_CLOSED_FF` | Enables dq cross-coupling & BEMF feedforward (`-we*Ls*iq`, `we*Ls*id + we*lambda`) in `CLOSED` (or always for encoders) | Encoders; high-precision observers with accurate `omega_e` |

### 3.2 Coordinate Frame, Units & Sign Conventions (CRITICAL!)
Match CMFOC's exact conventions so your observer aligns with physical encoders and `MOTORID`:

| Quantity | Convention in CMFOC (`foc_axis.c`, `foc_math.h`) |
| --- | --- |
| **Clarke Transform** | Amplitude-invariant: `ia = iu`, `ib = (iu + 2.0f * iv) * FOC_INV_SQRT3` (`1/sqrt(3)`) |
| **Park Transform** | `id = ia * cos(theta_e) + ib * sin(theta_e)`, `iq = ib * cos(theta_e) - ia * sin(theta_e)` |
| **Inverse Park** | `va = vd * cos(theta_out) - vq * sin(theta_out)`, `vb = vd * sin(theta_out) + vq * cos(theta_out)` |
| **Electrical Angle `theta_e`** | Wrapped to `[-pi, pi]` rad via `foc_wrap_pi()` |
| **Electrical Speed `omega_e`** | `rad/s`, `omega_e = pole_pairs * omega_m` |
| **Motor Model (`cfg`)** | `cfg->pole_pairs` (uint8), `cfg->rs_ohm` (Ω), `cfg->ls_h` (H), `cfg->flux_wb` (Wb, amplitude-invariant PM flux $\lambda$, i.e. $K_t = 1.5 \cdot PP \cdot \lambda$) |
| **Sample Period** | **Dynamic!** Always read `BSP_PWM_DT_S` (seconds) and `BSP_PWM_HZ` (Hz), NEVER hardcode `50e-6f` or `20000.0f`! |
| **Voltage Feedback Timing** | `record_voltage_20k(axis_idx, va, vb)` receives the commanded terminal αβ voltage **before** deadtime feedforward at the end of tick $k$; center-aligned PWM applies it across tick $k+1$ (see `foc_flux_obs.c` / `foc_smo.c` for 2-tick ZOH averaging). |

### 3.3 Callback Execution Context & Requirements

| Callback | Required? | Execution Context | Responsibilities & Constraints |
| --- | --- | --- | --- |
| `is_hw_supported()` | Optional (`NULL` = always true) | Main thread | Return `false` if hardware peripheral is absent on current board (`CMFOC_HW_REV_30` vs `CMFOC_HW_REV_31`). |
| `init(axis_idx)` | Optional | Boot (`main.c`, after BSP init) | One-time hardware peripheral init (GPIO/SPI/Timer) or static state init for axis `0` and `1`. |
| `set_default_params(p[8])` | Optional | Main thread / IRQ-off | Fill `p[0..7]` with safe bench defaults. Called automatically on `SENSOR <m> <NAME>` switch and `FBPARAM <m> RESET`. |
| `validate_params(p[8])` | Optional | Main thread | Check/clamp `p[0..7]`, return `false` to reject invalid CLI `FBPARAM` inputs. Non-finite floats are pre-sanitized to `0.0f`. |
| `sync_model(axis_idx, cfg)` | Optional | Main thread (stopped) | Precompute expensive constants (`expf`, matrix inverses, filter coefficients, PLL gains) whenever `MOTOR`, `PWMCFG`, `FBPARAM`, `MOTORID APPLY`, `DEFAULTS`, or `LOAD` runs. |
| `reset(axis_idx, cfg, target_rpm)` | Recommended | `begin_bootstrap()` (ISR, bridge OFF) | Reset estimator states, multi-turn `elec_turns = 0`, startup FSM (`FOC_FB_STAGE_ALIGN` or `FOC_FB_STAGE_CLOSED` for zero-speed HFI), and call `sync_model`. |
| `read_enc_2k(axis_idx, cfg, *raw_12b)` | **Required for `ENCODER`** | 2 kHz main loop (`app_drive_poll_2k`) | Read physical sensor and output 12-bit mechanical angle `[0..4095]` covering `[0, 360°)`. Return `false` on read failure (triggers `FAULT_ENC_LOSS` after timeout). |
| `step_20k(axis_idx, *in, *out)` | **Required for `SENSORLESS`** | **20 kHz `ADC_IRQn` (Priority 1)** | Update observer/estimator and fill `out->{theta_e, omega_e, id_ref, iq_ref, theta_est, vd_inj, vq_inj, stage}`. Return `FAULT_NONE` or `FAULT_FB_LOCK` on irrecoverable loss of lock. |
| `record_voltage_20k(axis_idx, va, vb)` | Optional (`SENSORLESS`) | **20 kHz `ADC_IRQn` (Priority 1)** | Store applied terminal αβ voltage `[V]` for next-tick observer prediction. |
| `snapshot_2k(axis_idx, cfg, *snap)` | **Required for `SENSORLESS`** | **2 kHz inside `__disable_irq()`** | Copy `omega_m_filt`, `theta_est`, `elec_turns`, `stage`, `dir`, `handoff_rpm`, `i_start_a`, `min_rpm`, `spd_kp_scale`, `spd_ki_scale`, and optional diagnostics into `*snap`. **MUST be O(1) pure field copy (< 0.5 µs)!** |
| `request_reversal(axis_idx, cfg, new_dir)` | Optional (`SENSORLESS`) | **2 kHz inside `__disable_irq()`** | Trigger smooth zero-crossing direction reversal when `min_rpm > 0` and target RPM flips sign. |
| `format_status(axis_idx, *t, buf, sz)` | Optional | Main thread (`STATUS` CLI) | Append concise ` key(a=...,b=...)` diagnostics (lead with a single space, return `snprintf` length). |

### 3.4 Special Hooks Built Directly Into `foc_axis.c`
1. **High-Frequency Injection (HFI) Carrier Voltage (`out->vd_inj` / `out->vq_inj`):**
   - Set `out->vd_inj` (and/or `out->vq_inj`) inside `step_20k()` to superpose a pulsating/rotating high-frequency carrier voltage onto the current PI output.
   - `foc_axis.c` adds `vd_inj`/`vq_inj` **after** the current PI anti-windup step and re-applies circular bus-voltage limiting `v_max`, and records the total `va, vb` into `record_voltage_20k()`.
   - When both are `0.0f` (default), the branch is skipped with zero overhead.
2. **Zero-Speed Sensorless `POS` & `MIT` Mode:**
   - Set `caps |= FOC_FB_CAP_POS_MIT | FOC_FB_CAP_REGEN_BRAKE`, start directly in `stage = FOC_FB_STAGE_CLOSED`, and set `snap->min_rpm = 0.0f`.
   - `foc_axis.c` automatically disables the minimum-RPM floor and forced reversal, and enables full 4-quadrant `SPEED`, `POS`, and `MIT` modes!
3. **Direct-Voltage & Hexagonal Six-Step Overmodulation (`out->flags`):**
   - Set `out->flags = FOC_FB_OUT_DIRECT_DQ_VOLT` to bypass the dq current PI and apply `(out->vd_inj, out->vq_inj)` directly at `out->theta_e` (without the automatic `+0.5*Ts` lead shift).
   - Combine with `FOC_FB_OUT_HEX_OVERMOD` to unlock hexagonal 6-step vertex modulation up to $\frac{2}{3} D_{\max} V_{\text{bus}}$ (+10.3% fundamental vs linear SVPWM while strictly preserving the low-side ADC quiet window). `foc_axis.c` clamps `(va, vb)` to the hexagon boundary before calling `record_voltage_20k()`.
   - See `firmware/user_algos/fb_sixstep.c` (`SIXSTEP` / `BLDC6` / `HS6`) for a complete production example.
4. **Automatic Ground-Truth Shadow Error vs Physical Encoder:**
   - If a physical encoder (e.g., AS5600) is connected and calibrated on the bench while running your sensorless algorithm, `foc_axis.c` **automatically** computes `t->smo_err_mrad = (int32_t)(1000.0f * foc_wrap_pi(out.theta_est - th_enc))` at 20 kHz! Print `t->smo_err_mrad` in `format_status()` to measure exact electrical angle accuracy in real time.

---

## 4. Hard Real-Time & Hardware Safety Invariants (MANDATORY FOR AGENTS!)

Violating ANY of these rules will either fail compilation, trip `FAULT_TIMING`, brick cold-boot, or damage bench hardware:

1. **ZERO `double` arithmetic in `step_20k()` / `record_voltage_20k()` / `snapshot_2k()`:**
   - GD32F527 (Cortex-M33) has a **single-precision FPU (`fpv5-sp-d16`)** only.
   - Any `double` literal (e.g. `0.5` instead of `0.5f`) or double math function (`sin`, `cos`, `sqrt`, `atan2`, `exp`, `fabs`) pulls in software `__aeabi_d*` helpers (+10 µs) and immediately trips **`FAULT_TIMING`**.
   - Always use `float`, `f`-suffixed constants (`1.0f`), and `foc_sinf()`, `foc_cosf()`, `sqrtf()`, `atan2f()`, `fabsf()`, `fminf()`, `fmaxf()`, `foc_wrap_pi()`, `foc_clipf()` from `foc_math.h`.
2. **ISR Execution Budget (`< 4 µs` per axis target at 200 MHz):**
   - `200 MHz` = 200 cycles/µs; 4 µs = 800 cycles.
   - Precompute `expf()`, `logf()`, matrix inversions, and filter gains in `sync_model()`, NEVER inside `step_20k()`.
   - Verify peak ISR duration via `STATUS` (`cyc=...` ÷ 200 = µs) and binary telemetry (`isr_us`). Peak total ISR must stay well under ~15 µs at 20 kHz (or ~11 µs at 30 kHz).
3. **Dynamic PWM Frequency Awareness (`10–30 kHz`):**
   - Users can change PWM frequency at runtime via `PWMCFG <10000..30000>`.
   - ALWAYS use `BSP_PWM_DT_S`, `BSP_PWM_HZ`, and `BSP_MS_TO_PWM_TICKS(ms)` (from `bsp_board.h`), NEVER hardcode `50e-6f` or `20000U`.
4. **IRQ-Disabled Section Discipline:**
   - `snapshot_2k()` and `request_reversal()` are called inside `__disable_irq()`. Keep them strictly O(1) (< 0.5 µs): no loops, no `snprintf`, no `expf`, no `double`.
5. **Dual-Axis Isolation & Zero Heap:**
   - NEVER use `malloc` / `calloc` / `free`.
   - Always store per-axis state in `static my_state_t g_state[CMFOC_AXIS_COUNT];` indexed by `axis_idx` (`0` = M1, `1` = M2) with bounds check `if (axis_idx >= CMFOC_AXIS_COUNT) return;`.
   - M1 and M2 must run concurrently (including mixed-mode: M1 = your algorithm, M2 = AS5600/SMO/FLUX).
6. **Zero Debugger/DWT Dependency:**
   - NEVER access `DWT->CYCCNT` or `CoreDebug->DEMCR` directly (frozen at 0 on standalone 24 V cold boot). Use `bsp_dwt_cycles()` / `bsp_timer1_ticks()` / `bsp_millis()` if timing is needed.
7. **Strict Compiler Compliance:**
   - All firmware files compile under **C11 with `-Wall -Wextra -Werror`**. Zero warnings allowed! Mark intentionally unused parameters with `(void)param;`.
8. **Conservative Bench Safety:**
   - Always clamp commanded currents to `in->iq_lim` (and startup currents to `BSP_HARD_CAL_A` / `in->iq_lim`).
   - On irrecoverable loss of lock or NaN/divergence (`!isfinite(...)`), return **`FAULT_FB_LOCK`** immediately so `app_drive.c` latches the power bridge OFF safely.

---

## 5. Worked Examples

### 5.1 Example A: Registering a Custom 20 kHz Sensorless Algorithm (e.g. `HFI` or `EKF`)

Start by copying `firmware/user_algos/fb_template_sensorless.{h,c}` to `firmware/user_algos/fb_my_hfi.{h,c}`:

```c
/* firmware/user_algos/fb_my_hfi.c (minimal structure) */
#include "fb_my_hfi.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "bsp_board.h"
#include "cmfoc_version.h"
#include "foc_math.h"

enum { HFI_P_VINJ = 0U, HFI_P_PLL_BW = 1U, HFI_P_KP_SCALE = 2U };

typedef struct {
    float v_inj;
    float pll_kp, pll_ki;
    float theta_est, pll_omega, omega_m_filt;
    float prev_theta_est;
    int32_t elec_turns;
    int8_t  pol_sign;   /* +1 / -1 alternating square-wave carrier polarity */
    float   iq_prev;
} my_hfi_t;

static my_hfi_t g_hfi[CMFOC_AXIS_COUNT];

static void hfi_set_defaults(float p[FOC_FB_USER_PARAM_COUNT])
{
    p[HFI_P_VINJ]     = 1.2f;  /* Carrier injection amplitude [V] */
    p[HFI_P_PLL_BW]   = 45.0f; /* Tracking PLL bandwidth [Hz] */
    p[HFI_P_KP_SCALE] = 0.85f; /* Outer speed PI scaling */
}

static bool hfi_validate(float p[FOC_FB_USER_PARAM_COUNT])
{
    return (p[HFI_P_VINJ] >= 0.2f) && (p[HFI_P_VINJ] <= 6.0f) &&
           (p[HFI_P_PLL_BW] >= 5.0f) && (p[HFI_P_PLL_BW] <= 250.0f) &&
           (p[HFI_P_KP_SCALE] >= 0.1f) && (p[HFI_P_KP_SCALE] <= 1.5f);
}

static void hfi_sync(uint8_t ax, const foc_config_t *cfg)
{
    if (ax >= CMFOC_AXIS_COUNT) { return; }
    const float wn = FOC_TWO_PI * cfg->fb_param[HFI_P_PLL_BW];
    g_hfi[ax].v_inj  = cfg->fb_param[HFI_P_VINJ];
    g_hfi[ax].pll_kp = 1.41421356f * wn;
    g_hfi[ax].pll_ki = wn * wn;
}

static void hfi_reset(uint8_t ax, const foc_config_t *cfg, float initial_target_rpm)
{
    (void)initial_target_rpm;
    if (ax >= CMFOC_AXIS_COUNT) { return; }
    memset(&g_hfi[ax], 0, sizeof(g_hfi[ax]));
    g_hfi[ax].pol_sign = 1;
    hfi_sync(ax, cfg);
}

static axis_fault_t hfi_step_20k(uint8_t ax, const foc_fb_step_in_t *in, foc_fb_step_out_t *out)
{
    my_hfi_t *h = &g_hfi[ax];
    const float dt = BSP_PWM_DT_S;
    const float pp = (float)((in->cfg->pole_pairs > 0U) ? in->cfg->pole_pairs : 1U);

    /* Demodulate high-frequency q-axis current response in estimated frame */
    const float s = foc_sinf(h->theta_est);
    const float c = foc_cosf(h->theta_est);
    const float iq_now = in->ib * c - in->ia * s;
    const float diq_hf = (iq_now - h->iq_prev) * (float)h->pol_sign;
    h->iq_prev = iq_now;

    /* Replace with your motor-specific saliency demodulator & polarity ID */
    const float err = foc_clipf(diq_hf * 2.0f, -1.0f, 1.0f);
    h->pll_omega = foc_clipf(h->pll_omega + (h->pll_ki * dt) * err, -15000.0f, 15000.0f);
    h->theta_est = foc_wrap_pi(h->theta_est + (h->pll_omega + h->pll_kp * err) * dt);

    if ((h->prev_theta_est > 1.5f) && (h->theta_est < -1.5f))      { ++h->elec_turns; }
    else if ((h->prev_theta_est < -1.5f) && (h->theta_est > 1.5f)) { --h->elec_turns; }
    h->prev_theta_est = h->theta_est;
    h->omega_m_filt  += (dt * 120.0f) * ((h->pll_omega / pp) - h->omega_m_filt);

    /* Flip square-wave d-axis carrier polarity every PWM period */
    h->pol_sign = (int8_t)(-h->pol_sign);

    out->theta_e   = h->theta_est;
    out->omega_e   = h->pll_omega;
    out->id_ref    = 0.0f;
    out->iq_ref    = foc_clipf(in->iq_outer_cmd, -in->iq_lim, in->iq_lim);
    out->theta_est = h->theta_est;
    out->vd_inj    = (float)h->pol_sign * h->v_inj; /* Pulsating d-axis HF injection */
    out->vq_inj    = 0.0f;
    out->stage     = (uint8_t)FOC_FB_STAGE_CLOSED;
    return isfinite(h->theta_est) ? FAULT_NONE : FAULT_FB_LOCK;
}

static void hfi_snap_2k(uint8_t ax, const foc_config_t *cfg, foc_fb_outer_snap_t *snap)
{
    const my_hfi_t *h  = &g_hfi[ax];
    snap->omega_m_filt = h->omega_m_filt;
    snap->theta_est    = h->theta_est;
    snap->elec_turns   = h->elec_turns;
    snap->stage        = (uint8_t)FOC_FB_STAGE_CLOSED;
    snap->dir          = 1;
    snap->min_rpm      = 0.0f; /* Zero-speed capable! */
    snap->spd_kp_scale = cfg->fb_param[HFI_P_KP_SCALE];
    snap->spd_ki_scale = cfg->fb_param[HFI_P_KP_SCALE];
}

static int hfi_fmt_status(uint8_t ax, const axis_telem_t *t, char *buf, size_t sz)
{
    return snprintf(buf, sz, " hfi(vinj=%.1fV,err=%ldmrad)",
                    (double)g_hfi[ax].v_inj, (long)t->smo_err_mrad);
}

const foc_fb_ops_t g_fb_my_hfi_ops = {
    .id                 = FOC_FB_ID_AUTO,
    .name               = "HFI",
    .aliases            = { "MY_HFI", NULL, NULL },
    .kind               = FOC_FB_KIND_SENSORLESS,
    .caps               = FOC_FB_CAP_POS_MIT | FOC_FB_CAP_REGEN_BRAKE,
    .param_names        = { "VINJ", "PLL_BW", "KP_SCALE", NULL, NULL, NULL, NULL, NULL },
    .set_default_params = hfi_set_defaults,
    .validate_params    = hfi_validate,
    .sync_model         = hfi_sync,
    .reset              = hfi_reset,
    .step_20k           = hfi_step_20k,
    .snapshot_2k        = hfi_snap_2k,
    .format_status      = hfi_fmt_status
};
```

Register in `firmware/user_algos/user_fb_register.c`:
```c
#include "fb_my_hfi.h"

void user_fb_register_all(void)
{
    (void)foc_fb_register(&g_fb_my_hfi_ops);
}
```

### 5.2 Example B: Registering a Custom 2 kHz Physical Sensor (e.g. `HALL` / `BISS` / `MA730`)

Copy `firmware/user_algos/fb_template_encoder.{h,c}`:
1. Set `.kind = FOC_FB_KIND_ENCODER` and `.caps = FOC_FB_CAP_POS_MIT | FOC_FB_CAP_CLOSED_FF` (add `| FOC_FB_CAP_INCREMENTAL` if origin is lost on power cycle).
2. Implement `.init(axis_idx)` for peripheral setup and `.read_enc_2k(axis_idx, cfg, &raw_12b)` returning a 12-bit mechanical angle `[0..4095]`.
3. Register in `user_fb_register.c`.
4. Your sensor immediately gains CMFOC's multi-turn Luenberger observer, 20 kHz angle extrapolation, `CAL` auto-alignment, `COGCAL` anti-cogging, `FRICCAL`, `POS`, `MIT`, CAN bilateral teleop, and Bank 1 Flash persistence!

---

## 6. UART CLI & Verification Playbook (For Agents)

### 6.1 Offline Compilation & Smoke Verification (Mandatory Before Flashing)
```powershell
# 1. Build all 4 firmware targets (0 warnings enforced by -Wall -Wextra -Werror)
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\build.ps1 -Target CMFOC30_Release
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\build.ps1 -Target CMFOC31_Release
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\build.ps1 -Target CMFOC30_Debug
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\build.ps1 -Target CMFOC31_Debug

# 2. Run host protocol & codec unit tests
.\host\.venv\Scripts\python.exe -m unittest discover -s tests -v
```
> **Recommended for sensorless algorithms:** Before spinning real hardware, write a small standalone Python or host-GCC numerical PMSM simulation (`tests/` or scratch) driving your `step_20k` logic across `Rs/Ls/Flux` corners and initial angle errors (`±150°`) to verify convergence and zero NaN/overflow!

### 6.2 Live Bench Verification Sequence (1.5 Mbps UART)
Use conservative limits on initial bring-up (`24 V` current-limited PSU, `LIMIT 1 0.50 10.0 1500`):

```text
# 1. Verify registration & hardware availability
FBSOURCES
# Expected: FBSOURCE id=5 name=<YOUR_NAME> kind=SENSORLESS cap=... hw_ok=1 params=...

# 2. (Optional) Keep physical AS5600 connected & calibrated for ground-truth shadow angle error!
#    Switch M1 to your custom feedback source (must be stopped):
STOP 1
SENSOR 1 <YOUR_NAME>
FBPARAM 1 SHOW

# 3. Tune custom parameters by name or slot index (0..7)
FBPARAM 1 GAIN 1.25
FBPARAM 1 2 150
FBPARAM 1 SET 1.25 0.30 150 40
FBPARAM 1 RESET

# 4. Run closed-loop test & inspect live diagnostics
MODE 1 SPEED
RPM 1 300
START 1
STATUS
# Check:
#   - st=RUN, flt=NONE
#   - cyc < 2600 (i.e. < 13 us @ 200 MHz)
#   - err=...mrad (shadow angle error vs calibrated physical encoder; target < 100 mrad = 5.7 deg)
#   - rpm matches ref smoothly, peak current stays well below OCP

# 5. Test reversal (if supported) & emergency stop
RPM 1 -300
STATUS
STOP 1

# 6. Verify Flash persistence across reboot
SAVE
LOAD
PARAMS 1
```

### 6.3 CMFOC Studio Integration (Zero-Edit Auto-Discovery!)
- When **CMFOC Studio** (`v1.7.0+`) connects to the board (or clicks **读取 RAM 参数**), it automatically queries `FBSOURCES` and appends all registered `id >= 6` custom feedback sources to the **Feedback Source dropdown** in `TuningTab`!
- Binary telemetry (`96 B`, `PROTO_VER = 1.0`) remains 100% wire-compatible via `board_flags` bits `10..13` (`0x0400`/`0x0800` for user plugins, `0x1000`/`0x2000` for built-in `SIXSTEP`):
  - Built-in high-speed six-step decodes as `SIXSTEP (5)` (`is_sensorless = True`, dedicated Studio Card 8).
  - Custom sensorless sources decode as `USER_SL (6)` (`is_sensorless = True`, virtual rotor dial + automatic Calibration tab sensorless gating).
  - Custom encoder sources decode as `USER_ENC (7)` (`is_sensorless = False`, full Calibration/POS/MIT support).
- You can use CMFOC Studio's **60 FPS Oscilloscope**, **CSV Recorder**, **20 kHz Step Response Analyzer**, and **Interactive CLI Console** (`FBPARAM ...`) with your custom algorithm immediately with zero Python changes!

---

## 7. Agent Troubleshooting & Pitfalls Checklist

| Symptom | Root Cause | Fix |
| --- | --- | --- |
| `foc_fb_register()` returns `-2` / `-3` | Missing required callback (`step_20k`+`snapshot_2k` for `SENSORLESS`; `read_enc_2k` for `ENCODER`) | Populate all required function pointers in `foc_fb_ops_t` |
| `foc_fb_register()` returns `-5` | Duplicate `name` or `aliases` colliding with built-in (`AS5600`/`SPI`/`ABZ`/`SENSORLESS`/`SMO`/`FLUX`/`NFO`/`ORTEGA`/`SIXSTEP`/`BLDC6`/`HS6`) or another plugin | Pick a unique uppercase `name` and `aliases` |
| `foc_fb_register()` returns `-6` | Slot ID `< 6`, `>= 16`, already occupied, or table full (max 10 user plugins) | Use `.id = FOC_FB_ID_AUTO` |
| `FAULT_TIMING` right after `START` | `double` arithmetic or slow trig/exp inside `step_20k()`, OR heavy work inside `snapshot_2k()` | Replace all `double` with `float`/`f`-suffix; move `expf`/matrix math to `sync_model()` |
| Constant electrical angle offset scaling with speed | Forgot `record_voltage_20k()` ZOH averaging, or wrong sign in Clarke/Park | Match Section 3.2 conventions; inspect `foc_flux_obs.c` lines 79–130 for 2-tick ZOH voltage averaging |
| Wrong speed / oscillation after `PWMCFG 25000` | Hardcoded `50e-6f` or `20000.0f` instead of `BSP_PWM_DT_S` / `BSP_PWM_HZ` | Always use `BSP_PWM_DT_S` and refresh discrete constants in `sync_model()` |
| `ERR M1 SENSORLESS_NEEDS_SPEED_OR_TORQUE` on `MODE 1 POS` | Missing `FOC_FB_CAP_POS_MIT` in `.caps` | Add `FOC_FB_CAP_POS_MIT` if your observer genuinely works at zero speed (e.g., HFI) |
| Compile error `-Werror=unused-parameter` | Unused callback argument (e.g., `cfg` or `axis_idx`) | Explicitly cast `(void)cfg;` |
| Saved `fb_param` resets to default on `LOAD` | `validate_params()` rejected default or out-of-range values | Ensure `validate_params(default_params)` always returns `true` |
