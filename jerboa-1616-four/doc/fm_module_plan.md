# Third-Generation FM Synthesis Module (`third/fm.hex`)

## Goal Description

Create **`FM`** (`mod-third-fm/fm.c` → `third/fm.hex`, `THIRD_MOD_FM = 8`), an 8th Third-Generation module implementing John Chowning / Yamaha DX7 **through-zero Phase Modulation (PM)** synthesis at `32.0 kHz` on `ATtiny1616 @ 20.000 MHz` following the principles in [what-is-fm.txt](file:///home/strick/github.com/strickyak/jerboa2-attiny1616-mod-synth/jerboa-1616-four/doc/what-is-fm.txt):

$$y(t) = \sin\Big(\phi_c(t) + I(K+B)\,\sin\big(\phi_m(t)\big)\Big)$$

- **Pitch Anchoring & Automatic Through-Zero Reversal**: Modulating instantaneous carrier phase (rather than exponential pitch CV) keeps the perceived center pitch rock-steady across all modulation depths and reverses phase direction seamlessly whenever instantaneous frequency swings below `0 Hz`.
- **Locked Modulator : Carrier Ratios & Self-Feedback (`6` Octal R/Y/G Modes)**:
  - **`1` (`g`) — `FM1:1`**: $1:1$ integer ratio ($\omega_m = \omega_c$) — all harmonics $1, 2, 3, 4, \dots$ (DX7 brass / warm saw / bass; default).
  - **`2` (`y`) — `FM2:1`**: $2:1$ integer ratio ($\omega_m = 2\omega_c$) — odd harmonics $1, 3, 5, 7, \dots$ (clarinet / woodwind / hollow square FM).
  - **`3` (`yg`) — `FM3:1`**: $3:1$ integer ratio ($\omega_m = 3\omega_c$) — glassy harmonics $1, 2, 4, 5, 7, 8, \dots$ (DX7 electric piano / tine).
  - **`5` (`rg`) — `FM3:2`**: $3:2$ ratio ($\omega_m = 1.5\omega_c$) — fifth & sub-octave fundamental ($0.5 f_c$) growl / organ timbre.
  - **`6` (`ry`) — `BELL`**: $\sqrt{2}:1$ inharmonic Chowning ratio ($\omega_m = 1.414215\,\omega_c$) — metallic tubular bell, chime, and gong spectra.
  - **`7` (`ryg`) — `FBK`**: Single-operator DX7 self-feedback PM ($y_n = \sin(\phi_c + \beta\,\frac{y_{n-1}+y_{n-2}}{2})$) with a 2-sample anti-hunting feedback filter (zero at `16 kHz` Nyquist) that sweeps smoothly from pure sine → sawtooth → bowed brass → DX7 feedback roar without period-2 Nyquist oscillation.
- **Patch Interface**:
  - **`A + C`**: `1.00 V/oct` base carrier frequency CV (`55.0 Hz` A1 @ `0.00 V`, `440.0 Hz` A4 @ `+3.00 V`, `1,113.8 Hz` @ `+4.34 V`, up to `10 kHz` summed).
  - **`K + B`**: Modulation Index $I$ (`0.00 .. 6.21` rad in 2-op modes; `0.00 .. 3.11` rad in `FBK`), curved for fine expressive control at low settings (`K=0, B=0` produces a pure sine wave; patching `ENVELOPE` into `B` sweeps FM brightness dynamically on every note).
  - **`F`**: 8-bit through-zero FM analog audio output (`0 .. +4.34 V`).
  - **`L`**: `50:50` fundamental carrier square wave (`0 .. +5 V` + white LED) for pitch reference / scope triggering.

---

## DSP Signal Flow & Cycle Budget (`32.0 kHz`, `625` Clocks/Sample)

```mermaid
flowchart LR
    AC["10-bit ADC: A + C\n(1.00 V/oct Base Pitch)"] --> STEP["FM_STEP_TABLE[769]\n32-bit Carrier Step"]
    STEP --> PC["32-bit Carrier Phase\nphase_c += step_c"]
    STEP --> RATIO["Locked Ratio Multiplier\n1:1 | 2:1 | 3:1 | 3:2 | √2:1"]
    RATIO --> PM["32-bit Modulator Phase\nphase_m += step_m"]
    PM --> MSIN["FM_MOD_SIN1024\n(-127 .. +127)"]
    KB["10-bit ADC: K + B\n(Modulation Index)"] --> CURVE["FM_DEPTH_CURVE[256]\n+ Nyquist Taper"]
    MSIN --> MUL["Hardware mulsu\nI * sin(phase_m)"]
    CURVE --> MUL
    FB["2-Sample Avg Feedback\n(fb1 + fb2) >> 1 (FBK mode)"] --> MUL
    PC --> SUM["16-bit Phase Adder\n(phase_c >> 16) + pm_offset"]
    MUL --> SUM
    SUM --> CSIN["FM_DAC_SIN1024\n-> F (8-bit DAC0)"]
    PC --> LOUT["phase_c MSB\n-> L (50:50 Square)"]
```

- **Cycle Budget**: Two 32-bit phase accumulations, shift-add ratio derivation (`0` divisions, `0` floats), two 1024-point `.rodata` table lookups, and one 2-cycle hardware `mulsu` execute in **~55–75 AVR clock cycles per sample** (`~11%` of the `625`-clock budget at `20.000 MHz`).
- **Flash & SRAM Footprint**: `~5,380 B` `.rodata` + `~1,850 B` `.text` = **`~7.3 KB / 16 KB` Flash (~45%)** and **`4 B / 2,048 B` SRAM** (`.updi_mailbox` @ `0x3800`).

---

## Proposed Changes

### 1. Firmware Table Generator & Third-Gen Header

#### [NEW] [main.go](file:///home/strick/github.com/strickyak/jerboa2-attiny1616-mod-synth/jerboa-1616-four/cmd/make-fm-tables/main.go)
Generates `mod-third-fm/generated_fm_tables.h`:
- `FM_STEP_TABLE[769]`: `1.00 V/oct` 32-bit phase steps @ `32.0 kHz` (`55.0 Hz` at `0.00 V`, `VREF = +4.34 V`, clamped at `10.0 kHz`).
- `FM_MOD_SIN1024[1024]`: `int8_t` full-wave signed modulator sine (`-127 .. +127`).
- `FM_DAC_SIN1024[1024]`: `uint8_t` full-wave carrier DAC sine (`2 .. 254`, centered at `128`).
- `FM_DEPTH_CURVE[256]`: `uint8_t` quadratic-blended modulation curve ($y = \text{round}(255 \cdot (0.35 x + 0.65 x^2))$) giving smooth subtle overtone control in the lower half of `K+B` and full $2\pi$-radian through-zero sideband sweep at full scale.

#### [MODIFY] [jerboa_third.h](file:///home/strick/github.com/strickyak/jerboa2-attiny1616-mod-synth/jerboa-1616-four/firmware/jerboa_third.h)
- Add `THIRD_MOD_FM = 8U` to the `THIRD_MOD_*` enum.

---

### 2. `third/fm.hex` Firmware & Build Rules

#### [NEW] [fm.c](file:///home/strick/github.com/strickyak/jerboa2-attiny1616-mod-synth/jerboa-1616-four/mod-third-fm/fm.c)
- Implements `FM` (`THIRD_MOD_FM = 8U`, default mode `1U` = `FM1:1`) at `32.0 kHz` on `TCB0`:
  - Non-blocking 10-bit ADC0 round-robin (`K -> A -> B -> C -> K` at `8 kHz/ch` against `+4.34 V` internal VREF).
  - Base carrier step `step_c = lookup_phase_step(adc_a + adc_c)`.
  - Ratio derivation for `step_m`:
    - `FM1:1` (`1/g`): `step_c`
    - `FM2:1` (`2/y`): `step_c << 1`
    - `FM3:1` (`3/yg`): `(step_c << 1) + step_c`
    - `FM3:2` (`5/rg`): `step_c + (step_c >> 1)`
    - `BELL` (`6/ry`): `step_c + (step_c >> 2) + (step_c >> 3) + (step_c >> 5) + (step_c >> 7) + (step_c >> 13) + (step_c >> 15)` (`1.414215 × step_c`, within `1.1 ppm` of $\sqrt{2}$)
  - Automatic high-frequency Nyquist guard: tapers `depth` when `step_m` approaches `16 kHz` (`step_c` above Nyquist/ratio threshold) so extreme summed `A+C` voltages never alias harshly.
  - `FBK` (`7/ryg`): computes `int8_t mod_val = (int8_t)(((int16_t)fb1 + (int16_t)fb2) >> 1)` with `max beta = 3.11 rad`, updating `fb2 = fb1; fb1 = FM_MOD_SIN1024[mod_phase16 >> 6]`.
  - Resets feedback history `fb1 = 0, fb2 = 0` cleanly on mode switch (`PUSH` or UPDI `0x3800`).

#### [MODIFY] [Makefile](file:///home/strick/github.com/strickyak/jerboa2-attiny1616-mod-synth/jerboa-1616-four/Makefile)
- Add `third/fm.hex` to `THIRD_HEX`, plus rules for `mod-third-fm/generated_fm_tables.h` and `third/fm.hex`.

---

### 3. Local (`jerboa`) & Public (`pubweb`) Catalogs, Canvas UIs, and Tests

#### [MODIFY] [catalog.go](file:///home/strick/github.com/strickyak/jerboa2-attiny1616-mod-synth/jerboa-1616-four/internal/web/catalog.go) & [catalog.go](file:///home/strick/github.com/strickyak/jerboa2-attiny1616-mod-synth/jerboa-1616-four/internal/pubweb/catalog.go)
- Register `third/fm.hex` (`ShortTitle: "FM"`, `ModuleTag: 8`, `DefaultMode: 1`, modes `FM1:1 [g]`, `FM2:1 [y]`, `FM3:1 [yg]`, `FM3:2 [rg]`, `BELL [ry]`, `FBK [ryg]`) with full mode descriptions and pin docs (`K, A, B, C, F, L`).

#### [MODIFY] [canvas.html](file:///home/strick/github.com/strickyak/jerboa2-attiny1616-mod-synth/jerboa-1616-four/internal/web/canvas.html) & [canvas_app.js](file:///home/strick/github.com/strickyak/jerboa2-attiny1616-mod-synth/jerboa-1616-four/internal/pubweb/static/canvas_app.js)
- Add a `hyperDense = totalRows >= 21` tier in `drawLeftSidebar` (`hdrH = 12, groupGap = 3.5, rowGap = 2.5`) so all 8 Third-Gen modules + `STANDBY` + `DISPLAY (D)` (`10` groups, `23` rows) fit inside the `1500×800` left sidebar (`21 px` tiles, `667 / 672 px` used) with zero bottom clipping.

#### [MODIFY] [avrlink_test.go](file:///home/strick/github.com/strickyak/jerboa2-attiny1616-mod-synth/jerboa-1616-four/internal/avrlink/avrlink_test.go), [catalog_test.go](file:///home/strick/github.com/strickyak/jerboa2-attiny1616-mod-synth/jerboa-1616-four/internal/web/catalog_test.go), & [pubweb_test.go](file:///home/strick/github.com/strickyak/jerboa2-attiny1616-mod-synth/jerboa-1616-four/internal/pubweb/pubweb_test.go)
- Add `.build/third/fm.o` → `third/fm.hex` `.updi_mailbox` verification in `TestFirmwareHexIntegrity`.
- Update expected catalog count from `44` to `45` (`45 × 45 = 2,025` page-overwrite fingerprint pairs in both `internal/web` and `internal/pubweb`) and test fast UPDI mode switching on `third/fm.hex` (`FM1:1 [g]` → `BELL [ry]`).

---

## Verification Plan

### Automated Tests
```bash
make all && GOWORK=off CGO_ENABLED=0 go test -count=1 -v ./...
```
Plus headless Chrome visual verification of the `1500×800` Canvas left-sidebar layout with all 8 Third-Gen modules (`VCO`, `FILTER`, `ENVELOPE`, `QUANTIZER`, `ARPEGGIO`, `TUNE`, `HARMONICS`, `FM`) + `STANDBY` + `DISPLAY (D)`.

### Manual Patch Verification on Hardware
1. Program one voice channel with **`FM`** (`FM1:1`, `BELL`, or `FBK`), one with **`TUNE`** (`FREUDE` or `NACHT`), one with **`ENVELOPE`** (`ADSR`), and one with **`FILTER`** (`VCA2`), plus **`Display (4-Mode)`** on `D`.
2. Patch `TUNE:F -> FM:A`, `TUNE:L -> ENVELOPE:B`, `ENVELOPE:F -> FM:B` (and `FILTER:B`), and `FM:F -> FILTER:A`, `FILTER:F -> AUD & SCOPE IN A`.
3. Sweep `FM` knob `K` and switch across `FM1:1 [g]`, `FM2:1 [y]`, `FM3:1 [yg]`, `FM3:2 [rg]`, `BELL [ry]`, and `FBK [ryg]` while watching the Bessel sidebands bloom and decay live on `D`'s Scope + FFT!
