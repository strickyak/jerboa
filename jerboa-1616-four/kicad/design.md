# `tiny1616four` — Design Specification, Decisions & Snags for the Unwary

## 1. Overview & Architecture

`tiny1616four` is a self-contained, USB-C powered **quad-channel + display ATtiny1616 modular synthesizer / patchable audio-CV board** (`4.0" × 5.0"` / `101.60 × 127.00 mm`). Four identical synth voice/modulation channels (**`X`**, **`Y`**, **`Z`**, **`T`**) sit in a `2×2` grid below a shared `4.0" × 2.0"` **Common Region** that provides:
1. **USB-C `+5V` power**, a **host-controlled 5-target SerialUPDI programmer** (`CH340K` → `74HC595` → `74HC4051` channels `Y0..Y4` = `X, Y, Z, T, D`) capable of flashing all five `ATtiny1616` MCUs over a single USB cable without jumpers, plus an **unpopulated `1×8` (`2.54 mm`) through-hole UPDI header (`J9`)** (`GND, +5V, UDPI_X, UDPI_Y, UDPI_Z, UDPI_T, UDPI_D, GND`) near `U3`.
2. **Display / Oscilloscope MCU `"D"` (`U5`, `ATtiny1616-MNR`)**: Dedicated 5th `ATtiny1616` in the Common Region with its own tactile pushbutton (`SW1` on `PC0`), a **`2×4` male SMD `"SCOPE IN"` header (`J7`: Left 4 = `A` on `PA7`, Right 4 = `B` on `PA4`)**, and hardware `TWI0` I²C (`SCL = PB0`, `SDA = PB1`) feeding an **unpopulated top-edge `1×4` (`2.54 mm`) OLED header (`J8`: `SDA, SCL, VCC, GND` left-to-right)** sized and oriented for an optional `0.96" 128×64 SSD1306` I²C OLED module mounted rotated `180°` so the screen hangs off the top edge.
3. **Short-circuit-protected `+5V` and `0V` (`GND`) patch headers** (`330 Ω` per pin) plus **four passive 4-pin tie strips** (`L4|R4`) for breadboard-free patching with standard female DuPont jumper wires.
4. **A buffered stereo headphone / line output stage** (`TS922IDT` high-current rail-to-rail op-amp followers, `2.5 V` mid-rail input bias, `22 Ω` capacitive-load isolation, `2 × 100 µF = 200 µF` per channel Basic SMD `CASE-B 3528` tantalum DC-blocking capacitors, and `10 kΩ` anti-pop bleed resistors) driving a right-edge 3.5 mm stereo jack.

### Declarative Code-as-Hardware Workflow
Rather than hand-editing KiCad files directly, the entire hierarchical KiCad 10.0 project is generated deterministically from Python in the workspace root:
- **`../make_tiny1616four.py`** — Single source of truth (`PROJECT_SPEC` dict) defining board dimensions, DRC rules, custom library symbols/footprints, schematic coordinates, PCB coordinates, and LCSC/MPN metadata.
- **`../kicad10_hier_gen.py`** — Reusable hierarchical KiCad 10.0 generator producing `tiny1616four.kicad_pro`, `tiny1616four.kicad_sch` (A1 root sheet), `channel.kicad_sch` (A3 reusable subsheet instantiated 4×), `tiny1616four.kicad_pcb`, and project-local `tiny1616four.kicad_sym` / `tiny1616four.pretty`.
- **`../verify_kicad_project.py`** — Automated CLI gate running `kicad-cli sch erc` across all 5 sheets and `kicad-cli pcb drc --schematic-parity --all-track-errors`.

Regenerate and verify (100% routed 4-layer ERC + DRC + schematic parity) from the repo root with:
```bash
python3 make_tiny1616four.py && python3 verify_kicad_project.py tiny1616four
```

---

## 2. Physical Board Geometry, 4-Layer Stackup & 5-Region Layout

- **Overall Size**: **`4.0" wide × 5.0" tall`** (`101.60 mm × 127.00 mm`), **4-layer** `1.6 mm` FR-4, with **four corner `M3` grounded mounting holes (`H1`–`H4`, `3.20 mm` PTH drill, `6.40 mm` `GND` copper pad)** inset **`0.150"` (`3.81 mm`)** from each corner (`3.700" × 4.700"` / `93.98 × 119.38 mm` mounting grid).
- **4-Layer Copper Stackup & Routing Convention**:
  1. **`F.Cu` (Top Layer)** — Components + predominantly **horizontal** signal routing (with short local vertical/diagonal stubs as needed).
  2. **`In1.Cu` (Second Layer)** — Unbroken solid **`GND`** copper plane across the entire `4.0" × 5.0"` board (`0.40 mm` edge inset, `0.20 mm` clearance, thermal reliefs).
  3. **`In2.Cu` (Third Layer)** — Unbroken solid **`+5V`** copper plane across the entire `4.0" × 5.0"` board (`0.40 mm` edge inset, `0.20 mm` clearance, thermal reliefs), eliminating power-rail voltage sag across all four channels and the `TS922IDT` headphone stage.
  4. **`B.Cu` (Bottom Layer)** — Predominantly **vertical** signal routing.
- **Via Geometry**: **`0.60 mm` diameter / `0.40 mm` drill** (`0.10 mm` annular ring, `min_via_annular_width = 0.10 mm`).
- **Identical Stamped Channel Routing & Edge `UDPI` Distribution**:
  - All four channels (`X`, `Y`, `Z`, `T`) use the exact same stamped copper track and via pattern (`subsheets["channel"]["routes"]` & `["vias"]`).
  - Inside each channel cell, `UDPI` (`U?01` Pin 16) routes horizontally on `F.Cu` to a via on the left border of the cell (`dx = 1.50 mm, dy = 13.20 mm`), and `UDPI_X..T` travel along the empty channel perimeter borders (`x = 0.80 / 1.50 mm` on the outer left edge for `X, Z`, and `x = 51.60 / 52.30 mm` along the vertical center divider for `Y, T`, plus `y = 48.20..50.10 mm` along the horizontal top channel divider) into `U3` (`74HC4051`).
- **Sheet Origin**: `(25.40, 25.40) mm` in `tiny1616four.kicad_pcb`; all offsets in `make_tiny1616four.py` are relative to the board's top-left corner `(0, 0)`.
- **Front Silkscreen (`F.SilkS`) Divider Lines** (`0.25 mm` width) partition the front panel into five visual regions:
  - Horizontal below Common Region: `(0.60, 50.80) → (101.00, 50.80)`
  - Horizontal between `X/Y` and `Z/T`: `(0.60, 88.90) → (101.00, 88.90)`
  - Vertical between `X/Z` and `Y/T`: `(50.80, 50.80) → (50.80, 126.40)`

```
+-------------------------------------------------------------------+ y = 0.00 mm (0.0")
| [H1]    [J8: 1x4 OLED = SDA SCL VCC GND]  jerboa-1616-four  [H2]  |
|  [USB-C] -> CH340K -> 595 -> 4051   [VOL L] [VOL R]  TS922->[J6]  |
|  (Left Side)     [J9: 1x8 DNP UPDI]       D [PUSH] U5 (Right Side)|
|                                                                   |
|  [J1: 0V]   [J2: +5V]   [J3: TIE]  [J4: TIE] [J7: SCOPE] [J5: AUD]| (github.com/strickyak/jerboa ↑)
|  (8x 330R)  (8x 330R)   (L4 | R4)  (L4 | R4)   (A | B)   (L4 | R4)|
+---------------------------------+---------------------------------+ y = 50.80 mm (2.0")
|  X  (100-series, Page 2)        |  Y  (200-series, Page 3)        |
|     [PUSH]   [R Y G]    [POT]   |     [PUSH]   [R Y G]    [POT]   |
|         ATtiny1616  MCP6002     |         ATtiny1616  MCP6002     |
|    [INPUTS]    [L]    [OUTPUTS] |    [INPUTS]    [L]    [OUTPUTS] |
|                [M]              |                [M]              |
+---------------------------------+---------------------------------+ y = 88.90 mm (3.5")
|  Z  (300-series, Page 4)        |  T  (400-series, Page 5)        |
|     [PUSH]   [R Y G]    [POT]   |     [PUSH]   [R Y G]    [POT]   |
|         ATtiny1616  MCP6002     |         ATtiny1616  MCP6002     |
| [H3][INPUTS]   [L]    [OUTPUTS] |    [INPUTS]    [L] [OUTPUTS][H4]|
|                [M]              |                [M]              |
+---------------------------------+---------------------------------+ y = 127.00 mm (5.0")
x = 0.00                       x = 50.80                        x = 101.60 mm
```

---

## 3. Detailed Circuit Specification & Design Decisions

### A. Reusable Channel Module (`channel.kicad_sch` — `X`, `Y`, `Z`, `T`)
Adapted from `jerboa2f/channel.kicad_sch` with five key enhancements:
1. **Added Output `M` on `PB2` (Pin 12, `TCA0-WO2`)**: Expands `jerboa2f`'s 3-signal output header (`FLG`) into a full 4-signal `2×4` header (**`OUTPUTS` / `FLMG`**, matching **`INPUTS` / `KABC`**) and drives a second active-high white LED (`M`).
2. **Added `51 kΩ` (`0402` Basic `C25794`) Input Pulldowns on `A`, `B`, and `C` (`R?12`–`R?14`)**: Keeps unpatched channel inputs cleanly referenced at `0 V` (`GND`) without floating ADC/comparator pickup, placed to the left of `K, A, B` cleanly clear of the SW corner `M3` mounting hole (`H3`). (`SCOPE IN` `A` and `B` on `J7` likewise include `51 kΩ` pulldowns `R40`, `R41` below `J7`.)
3. **Vertical `L` / `M` LED Separation**: White `0805` LEDs `L` (`y = 27.40 mm`, top) and `M` (`y = 33.60 mm`, bottom) are stacked vertically `6.2 mm` apart at `x = 25.55 mm` between `INPUTS` (`KABC`) and `OUTPUTS` (`FLMG`) so you can tell at a glance which output is active.
4. **Upgraded All `200 Ω` (`0402`) Resistors to `330 Ω` `0603` Basic (`C23138`)**:
   - Protects `POT` wiper (`R?01`), buffered outputs `F1` (`R?06`) & `G1` (`R?07`), and logic/PWM outputs `L1` (`R?08`) & `M1` (`R?09`).
   - Why `330 Ω` `0603` (`C23138`, JLCPCB Basic): A sustained dead short of `+5V` to `GND` dissipates $P = 5^2 / 330 \approx 75.8\text{ mW}$ (`15.2 mA`), safely inside `0603`'s `100 mW` continuous rating (`0402` at `200 Ω` would see `125 mW` and `25 mA`, exceeding typical `62.5–100 mW` ratings), and uses a `$0`-setup JLCPCB Basic part. Two colliding outputs (`+5V` vs `0V`) share `660 Ω` total (`7.6 mA`).
5. **Standardized on Male Vertical SMD `2×4` Headers (`C32713284`)**: All patch points use `0.1"` square male pins labeled **`INPUTS`** (`K, A, B, C`) and **`OUTPUTS`** (`F, L, M, G`) so standard female-to-female jumper cables plug straight onto the top surface without through-hole pins poking through the back of the board.

#### `ATTINY1616-MNR` (`VQFN-20-1EP`, `3 × 3 mm`, `P=0.4 mm`, LCSC `C507118`) Pin Assignment
| Pin | Port | Net | Direction / Role | Key Peripherals (`ATtiny1616`) |
| :---: | :--- | :--- | :--- | :--- |
| **1, 2** | `PA2, PA3` | `NC` | Unconnected (`no_connect`) | — |
| **3, 21** | `GND, EPAD` | `GND` | Ground + center thermal pad (`0.6/0.4` via to `In1.Cu`) | `0V` return |
| **4** | `VCC` | `+5V` | Power (`10 µF` + `100 nF` local bypass, via to `In2.Cu`) | `+5V` supply |
| **5** | `PA4` | `B` | Patch input/IO (`KABC` row 3, pins `5,6`) | `ADC0-AIN4`, `TCA0-WO4` |
| **6** | `PA5` | `K` | Knob (`POT` via `330 Ω`) + Patch IO (`KABC` top row, pins `1,2`) | `ADC0-AIN5`, `TCA0-WO5` |
| **7** | `PA6` | `F` | Analog/DAC/PWM out → `MCP6002` Unit A → `330 Ω` → `F1` (`FLMG` top row, pins `1,2`) | **`DAC0-OUT`**, `ADC0-AIN6` |
| **8** | `PA7` | `A` | Patch input/IO (`KABC` row 2, pins `3,4`) | `ADC0-AIN7` |
| **9** | `PB5` | `G` | Signal out → `MCP6002` Unit B → `330 Ω` → `G1` (`FLMG` row 4, pins `7,8`) | `ADC1-AIN1`, `TCA0-WO2 (alt)` |
| **10** | `PB4` | `L` | Gate/PWM out → `330 Ω` → `L1` (`FLMG` row 2, pins `3,4`) + White LED `L` (`1k` to `GND`) | `ADC1-AIN0`, `TCA0-WO1 (alt)` |
| **11** | `PB3` | `NC` | Unconnected (`no_connect`) | — |
| **12** | `PB2` | `M` | Gate/PWM out → `330 Ω` → `M1` (`FLMG` row 3, pins `5,6`) + White LED `M` (`1k` to `GND`) | **`TCA0-WO2`**, `USART0-TXD` |
| **13, 14** | `PB1, PB0` | `NC` | Unconnected (`no_connect`) | — |
| **15** | `PC0` | `PUSH` | Active-low pushbutton (`SW?01` to `GND`, `47K` pull-up to `+5V`) | `TCB0-WO (alt)` |
| **16** | `PC1` | `LR` | Red status LED (active-low: `1k` + LED to `+5V`) | — |
| **17** | `PC2` | `LY` | Yellow status LED (active-low: `1k` + LED to `+5V`) | — |
| **18** | `PC3` | `LG` | Green status LED (active-low: `1k` + LED to `+5V`) | `TCA0-WO3 (alt)` |
| **19** | `PA0` | `UDPI` | Hierarchical port to `74HC4051` (`UDPI_X/Y/Z/T`) | **1-wire `UPDI` programming** |
| **20** | `PA1` | `C` | Patch input/IO (`KABC` row 4, pins `7,8`) | `ADC0-AIN1` |

*(Note on naming: The hierarchical port and root nets are intentionally spelled `UDPI` / `UDPI_X..T` per project convention; electrically this is Microchip's 1-wire `UPDI` interface on `PA0`.)*

---

### B. Common Region — Left-Side USB-C & Quad SerialUPDI Programmer
- **`USB1` (`TYPE-C 16PIN 2MD(073)`, LCSC `C2765186`)**: Mounted on the **left PCB edge** (`x = 5.60, y = 14.50, rot = -90`). `CC1` and `CC2` each have their own `5.1 kΩ` resistor (`R1`, `R2`) to `GND` so USB-C PD supplies always deliver `+5V` over C-to-C cables.
- **`U1` (`CH340K`, `ESSOP-10`, LCSC `C968586`)**:
  - Powered from `+5V` (`VCC` Pin 7, `100 nF` `C4`), with `100 nF` (`C3`) on internal 3.3 V regulator pin `V3` (Pin 10).
  - **One-wire SerialUPDI link**: `TXD` (Pin 8) connects through `4.7 kΩ` (`R4`) to `RXD` (Pin 9), forming `UPDI_COM`.
  - **Mux shift control**: `/DTR` (Pin 4) drives `SR_DATA` (`U2` Pin 14 `SER`), and `/RTS` (Pin 6) drives `SR_CLK` (**both** `U2` Pin 11 `SRCLK` and Pin 12 `RCLK`).
- **`U2` (`74HC595D`, `SOIC-16`, LCSC `C5947`)**:
  - `/OE` (Pin 13) tied to `GND` (outputs always enabled); `/SRCLR` (Pin 10) tied to `+5V`.
  - First 4 latched outputs control `U3`:
    - `QA` (Pin 15) → `MUX_NEN` (`U3` Pin 6 `/E`, active-low)
    - `QB` (Pin 1)  → `MUX_S0` (`U3` Pin 11 `S0`)
    - `QC` (Pin 2)  → `MUX_S1` (`U3` Pin 10 `S1`)
    - `QD` (Pin 3)  → `MUX_S2` (`U3` Pin 9 `S2`)
- **`U3` (`74HC4051PW`, `TSSOP-16`, LCSC `C5645`)**:
  - `VCC = +5V`, `GND = GND`, `VEE = GND` (`0..5V` analog switch domain).
  - Common `Z` (Pin 3) = `UPDI_COM`; channels `Y0..Y4` (Pins `13, 14, 15, 12, 1`) route to `UDPI_X`, `UDPI_Y`, `UDPI_Z`, `UDPI_T`, and **`UDPI_D`** (passing directly through the unpopulated `1×8` UPDI header `J9` at `(39.00..56.78, 23.80 mm)`).
- **`J9` (`UPDI_8P`, Unpopulated / DNP `1×8` `2.54 mm` Through-Hole Header near `U3`)**:
  - Placed right below `U3`/`RV1` at `y = 23.80 mm` (`x = 39.00..56.78 mm`), excluded from BOM and pick-and-place (`in_bom=False`, `in_pos_files=False`, `dnp=True`), providing direct bench/pogo/header access to all five UPDI targets:
    **`1=GND, 2=+5V, 3=UDPI_X, 4=UDPI_Y, 5=UDPI_Z, 6=UDPI_T, 7=UDPI_D, 8=GND`**.

#### Target Selection Truth Table (`QA..QD`)
| Target Channel | `QD` (`S2`) | `QC` (`S1`) | `QB` (`S0`) | `QA` (`/E`) | Hex (`QD..QA`) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **`X`** (`Y0`, Pin 13) | `0` | `0` | `0` | `0` | `0x0` |
| **`Y`** (`Y1`, Pin 14) | `0` | `0` | `1` | `0` | `0x2` |
| **`Z`** (`Y2`, Pin 15) | `0` | `1` | `0` | `0` | `0x4` |
| **`T`** (`Y3`, Pin 12) | `0` | `1` | `1` | `0` | `0x6` |
| **`D`** (`Y4`, Pin 1)  | `1` | `0` | `0` | `0` | **`0x8`** |
| **Idle / Isolated** | `x` | `x` | `x` | `1` | `0x1` |

---

### B2. Common Region — Display / Scope MCU `"D"` (`U5`, `SW1`, `J7`, `J8`)
- **`U5` (`ATtiny1616-MNR`, `VQFN-20-1EP`, LCSC `C507118`)**:
  - Uses the **exact same pins** as `U101..U401` for shared functions plus primary hardware `TWI0` for the OLED:
    - **Pin `15` (`PC0`)** = `DISP_PUSH` (`SW1` `K2-1808SN-A4SW-01` to `GND` + `R37` `47 kΩ` pull-up to `+5V`)
    - **Pin `8` (`PA7` / `ADC0-AIN7`)** = `DISP_A` (`J7` `SCOPE IN` left 4 pins `1, 3, 5, 7`)
    - **Pin `5` (`PA4` / `ADC0-AIN4`)** = `DISP_B` (`J7` `SCOPE IN` right 4 pins `2, 4, 6, 8`)
    - **Pin `14` (`PB0` / `TWI0-SCL`)** = `OLED_SCL` (`J8` Pin `2` + `R38` `10 kΩ` pull-up to `+5V`)
    - **Pin `13` (`PB1` / `TWI0-SDA`)** = `OLED_SDA` (`J8` Pin `1` + `R39` `10 kΩ` pull-up to `+5V`)
    - **Pin `19` (`PA0` / `UPDI`)** = `UDPI_D` (`U3` `Y4` Pin `1` + `J9` Pin `7`)
    - **Pin `4` (`VCC`)** = `+5V` (`C15` `10 µF` + `C16` `100 nF` bypass), **Pins `3, 21` (`GND, EPAD`)** = `GND`.
- **`J7` (`SCOPE IN`, `2×4` Male SMD Header `C32713284`)**:
  - Placed at `(74.20, 38.50 mm)` between the Ties (`J3`, `J4`) and `AUDIO IN` (`J5`). Left 4 pins (`1, 3, 5, 7`) are tied together (`DISP_A`) and Right 4 pins (`2, 4, 6, 8`) are tied together (`DISP_B`), so each 4-pin column acts simultaneously as an oscilloscope input and a passive 4-way pass-through tap!
- **`J8` (`OLED_12864`, Unpopulated / DNP `1×4` `2.54 mm` Through-Hole Header at Top Edge)**:
  - Placed as close to the top board edge as DRC allows at `y = 1.85 mm`, `x = 23.69..31.31 mm` (centered at `x = 27.50 mm` with `> 6 mm` mechanical clearance on both sides for a `27.3 mm`-wide `0.96"` OLED module).
  - Left-to-right pin order: **`1 = SDA, 2 = SCL, 3 = VCC (+5V), 4 = GND`**, matching a standard `Hosyond 0.96" 128×64 SSD1306` module (`GND, VCC, SCL, SDA` when upright) rotated **`180°` in-plane** so the display glass hangs upward off the top edge of the PCB.

---

### C. Common Region — Stereo Headphone / Line Output Stage (`J5` → `RV1`/`RV2` → `U4` → `J6`)
1. **Stereo Summing Patch Header `J5` (`AUDIO IN`, `2×4` Male SMD)**:
   - Left column (`1, 3, 5, 7`) sums through four `1 kΩ` resistors (`R21`–`R24`) into `AUD_SUM_L`.
   - Right column (`2, 4, 6, 8`) sums through four `1 kΩ` resistors (`R25`–`R28`) into `AUD_SUM_R`.
   - Unpatched pins simply float at high impedance without loading active signals; patching multiple `0..5V` synth outputs passively averages them cleanly without op-amp clipping.
2. **Left & Right `10 kΩ` Volume Potentiometers (`RV1` = `VOL L`, `RV2` = `VOL R`, Alps `RK09K1130AP5`, LCSC `C202373`)**:
   - Wired as passive voltage dividers **before** the `1 µF` AC coupling capacitors:
     - **Pin `3` (CW / Top)** = `AUD_SUM_L` (`RV1`) / `AUD_SUM_R` (`RV2`)
     - **Pin `2` (Wiper / Tap)** = `AUD_POT_L` (`RV1`) / `AUD_POT_R` (`RV2`)
     - **Pin `1` (CCW / Bottom)** = `GND`
   - Turning **clockwise** moves the wiper (`2`) toward `Pin 3`, smoothly increasing volume from silent (`0 V` at full CCW) to maximum (`100%` at full CW).
   - Placing `RV1`/`RV2` *upstream* of `C7`/`C8` isolates the `47 kΩ`/`47 kΩ` op-amp bias network from the `10 kΩ` DC path to `GND`, keeping `TS922IDT` biased at a rock-solid **`+2.50 V` DC** across all knob positions without DC pot-wiper scratchiness or output-cap charge shifts.
3. **AC Input Coupling & `2.5 V` Mid-Rail Bias**:
   - `1 µF` `0603` series capacitors (`C7`, `C8`) feed `47 kΩ` (`+5V`) / `47 kΩ` (`GND`) dividers (`R29`–`R32`, Thévenin resistance `23.5 kΩ`), centering the op-amp input at **`2.50 V` DC** with a `-3 dB` high-pass cutoff of $f_c \approx 6.1\text{–}6.8\text{ Hz}$ (`10k || 10k = 2.5 kΩ` max pot source impedance driving `23.5 kΩ`).
4. **`U4` (`TS922IDT`, `SO-8`, LCSC `C93687`) Voltage Followers**:
   - Dual rail-to-rail input/output op-amp capable of **`±80 mA`** output drive, wired as Left (Unit A) and Right (Unit B) unity-gain buffers (`+5V`/`GND` decoupled by `10 µF` `C9` + `100 nF` `C10`).
5. **Output Isolation, `2 × 100 µF` (`200 µF` / ch) Basic Tantalum Audio Caps, Anti-Pop Bleed & Right-Side Stereo Jack**:
   - **`22 Ω` `0603` series resistors (`R33`, `R35`)**: Isolate `TS922IDT` from headphone cable capacitance to prevent phase-margin oscillation and limit surge/short-circuit current.
   - **`2 × 100 µF` (`200 µF` per channel) `6.3 V` Molded SMD Tantalum capacitors (`C11 || C12` Left, `C13 || C14` Right — AVX `TAJB107K006RNJ`, `CASE-B 3528`, JLCPCB Basic `C16133`)**:
     - Oriented with **Pin `1` (`+` Anode, package stripe/bar) on the `+2.5 V` op-amp side** (`CAP_POS_L/R`) and **Pin `2` (`-` Cathode) on the `0 V` jack side** (`JACK_L/R`).
     - Gives $f_c = \frac{1}{2\pi \cdot 200\mu\text{F} \cdot (32\Omega + 22\Omega)} \approx 14.7\text{ Hz}$ into `32 Ω` headphones (`~0.35 Hz` into line inputs), halve ESR (`~0.85 Ω`), qualify for **JLCPCB Economic PCBA** (`1.9 mm` low profile on standard `8 mm` tape) with **`$0` Basic feeder fee**, and suffer **zero DC-bias capacitance loss or piezoelectric microphonics** (unlike `X5R` MLCCs).
   - **`10 kΩ` bleed resistors (`R34`, `R36`) to `GND`** on the jack side: Pre-charge `C11`–`C14` cleanly to `0 V` DC at power-on so plugging in headphones later does not produce a loud `2.5 V` discharge thump.
   - **`J6` (`PJ-320D`, LCSC `C431535`)**: Mounted flush on the **right PCB edge** (`x = 94.70, y = 14.50, rot = 180`), wired `T = JACK_L`, `R1 = JACK_R`, `R2 = GND`, `S = GND`.

---

### D. Common Region — Protected Rail, Tie & Scope Headers (`J1`–`J4`, `J7`, `J5`)
Placed on a uniform 6-header row at `y = 38.50 mm` (`x = 11.80, 27.40, 43.00, 58.60, 74.20, 89.80 mm`):
- **`J1` (`0V (330R)`)**: 8 independent `330 Ω` `0603` Basic (`C23138`) resistors (`R5`–`R12`) to `GND`.
- **`J2` (`5V (330R)`)**: 8 independent `330 Ω` `0603` Basic (`C23138`) resistors (`R13`–`R20`) to `+5V`.
- **`J3` & `J4` (`TIE L4|R4`)**: Left 4 pins (`1, 3, 5, 7`) tied together (`TIE_1` / `TIE_3`); Right 4 pins (`2, 4, 6, 8`) tied together (`TIE_2` / `TIE_4`), giving four passive 4-way multiples/tie strips.
- **`J7` (`SCOPE IN A | B`)**: Left 4 pins (`1, 3, 5, 7`) tied together (`DISP_A` → `U5` `PA7`); Right 4 pins (`2, 4, 6, 8`) tied together (`DISP_B` → `U5` `PA4`).
- **`J5` (`AUDIO IN L4|R4`)**: Left 4 pins sum via `1 kΩ` (`R21`–`R24`) to Left audio; Right 4 pins sum via `1 kΩ` (`R25`–`R28`) to Right audio.

---

## 4. Approved BOM & JLCPCB / LCSC Part Numbers

| Component / Function | Refs | Value / MPN | Package / Footprint | JLCPCB / LCSC |
| :--- | :--- | :--- | :--- | :---: |
| Channel + Display MCU (×5) | `U5, U101..U401` | `ATTINY1616-MNR` | `VQFN-20-1EP` (`3×3 mm`, `P=0.4 mm`) | **`C507118`** |
| Channel Dual Op-Amp (×4) | `U102..U402` | `MCP6002-I/SN` | `SOIC-8` | `C7377` |
| USB-UART Bridge | `U1` | `CH340K` *(WCH(Jiangsu Qin Heng))* | `ESSOP-10-150mil-1mm` (`3.9×4.9 mm`, `P=1.0 mm`, `EP=2.1×3.3 mm`) | **`C968586`** |
| Shift/Latch Register | `U2` | `74HC595D,118` | `SOIC-16` | `C5947` |
| 8:1 Analog Switch / Mux | `U3` | `74HC4051PW,118` | `TSSOP-16` | `C5645` |
| Headphone Dual Op-Amp | `U4` | `TS922IDT` | `SO-8` | `C93687` |
| **`2×4` Male SMD Pin Header (×14)** | `J1..J5, J7`, `J?01`, `J?02` | `hanxia HX PZ2.54-2x4P TP` | Vertical SMD, `P=2.54 mm` | **`C32713284`** |
| Unpopulated `1×4` OLED Header | `J8` | `OLED_12864` (`SDA, SCL, VCC, GND`) | `PinHeader_1x04_P2.54mm_Vertical` | **DNP** *(holes only)* |
| Unpopulated `1×8` UPDI Header | `J9` | `UPDI_8P` (`GND, +5V, X, Y, Z, T, D, GND`) | `PinHeader_1x08_P2.54mm_Vertical` | **DNP** *(holes only)* |
| USB-C 16-Pin Receptacle | `USB1` | `TYPE-C 16PIN 2MD(073)` | SMD + 2 NPTH pegs | `C2765186` |
| 3.5 mm Stereo Audio Jack | `J6` | `PJ-320D` | Horizontal SMD | `C431535` |
| `10 kΩ` Potentiometer (×6) | `RV1, RV2, RV101..RV401` | `Alps RK09K1130AP5` (`10k`) | Vertical THT | `C202373` |
| Tactile Pushbutton (×5) | `SW1, SW101..SW401` | `K2-1808SN-A4SW-01` | `4.2 × 3.2 mm` 4-pad SMD | `C92589` |
| **`330 Ω` Protection Resistor (×36)** | `R5..R20`, `R?01`, `R?06..R?09` | `330 Ω` (`0603WAF3300T5E`) | `0603` | **`C23138`** *(Basic)* |
| `22 Ω` Audio Isolation Resistor (×2) | `R33, R35` | `22 Ω` (`0603WAF220JT5E`) | `0603` | `C23345` |
| `1 kΩ` LED & Audio Sum Resistor (×28) | `R21..R28`, `R?03..05`, `R?10..11` | `1 kΩ` (`0402WGF1001TCE`) | `0402` | `C11702` |
| `2 kΩ` Power LED Resistor | `R3` | `2 kΩ` (`0402WGF2001TCE`) | `0402` | `C4109` |
| `4.7 kΩ` SerialUPDI Resistor | `R4` | `4.7 kΩ` (`0402WGF4701TCE`) | `0402` | `C25900` |
| `5.1 kΩ` USB-C CC Pull-Down (×2) | `R1, R2` | `5.1 kΩ` (`0402WGF5101TCE`) | `0402` | `C25905` |
| `10 kΩ` Bleed & I²C Pull-Up (×4) | `R34, R36, R38, R39` | `10 kΩ` (`0402WGF1002TCE`) | `0402` | `C25744` |
| `47 kΩ` Pull-Up / Bias Divider (×9) | `R29..R32, R37`, `R?02` | `47 kΩ` (`0402WGF4702TCE`) | `0402` | `C25792` |
| **`51 kΩ` Input Pulldown Resistor (×14)** | `R40, R41`, `R?12..R?14` | `51 kΩ` (`0402WGF5102TCE`, closest E24 Basic to `50K`) | `0402` | **`C25794`** *(Basic)* |
| **`100 µF` Audio Output Tantalum (×4)** | `C11..C14` | `AVX TAJB107K006RNJ` (`100 µF 6.3V ±10%`) | `CASE-B-3528-21(mm)` (`1.9 mm` tall) | **`C16133`** *(Basic)* |
| `10 µF` Bulk Decoupling Cap (×7) | `C1, C9, C15, C?01` | `10 µF` (`CL10A106KP8NNNC`) | `0603` | `C19702` |
| `1 µF` Audio Input Cap (×2) | `C7, C8` | `1 µF` (`CL10B105KO8NNNC`) | `0603` | `C15849` |
| `100 nF` Bypass Cap (×11) | `C2..C6, C10, C16, C?02` | `100 nF` (`CC0603KRX7R9BB104`) | `0603` | `C14663` |
| Red `0805` Basic LED (×5) | `D1, D?01` | `NCD0805R1` *(Foshan NationStar; `KT-0805R` `C2295` is Extended)* | `0805` (`PCM_JLCPCB:D_0805`) | **`C84256`** *(Basic)* |
| Yellow `0805` Basic LED (×4) | `D?02` | `KT-0805Y` *(Hubei KENTO Elec)* | `0805` (`PCM_JLCPCB:D_0805`) | **`C2296`** *(Basic)* |
| Green `0805` Basic LED (×4) | `D?03` | `KT-0805G` *(Hubei KENTO Elec)* | `0805` (`PCM_JLCPCB:D_0805`) | **`C2297`** *(Basic)* |
| White `0805` Basic LED (×8) | `D?04, D?05` | `KT-0805W` *(Hubei KENTO Elec)* | `0805` (`PCM_JLCPCB:D_0805`) | **`C34499`** *(Basic)* |

---

## 5. Snags for the Unwary (Hardware, Footprint & Firmware Gotchas)

### 1. `74HC595` Tied `SRCLK` + `RCLK` One-Clock Delay & Inverted `/DTR`, `/RTS`
Because `CH340K`'s `/RTS` drives **both** `SRCLK` (Pin 11) and `RCLK` (Pin 12) on `U2` (`74HC595`):
- **Snag A (1-clock pipeline lag)**: Per the `74HC595` datasheet, when `SRCLK` and `RCLK` are tied together, the shift register is always **one clock pulse ahead** of the storage/output latch! If you only pulse `/RTS` 4 times to shift in `[QD, QC, QB, QA]`, the outputs `QA..QD` still hold the previous bit pattern shifted by 3! **Your host programming script MUST issue 1 extra `/RTS` rising edge at the end** (5 rising edges total: shift `QD`, `QC`, `QB`, `QA`, then 1 dummy latch clock) so `QA..QD` update to the desired channel.
- **Snag B (Active-low modem lines)**: On `CH340K`, `/DTR` and `/RTS` are active-low pins:
  - In `pyserial`, `ser.dtr = True` drives `/DTR` **LOW (`0 V` = logic `0`)**, and `ser.dtr = False` drives `/DTR` **HIGH (`+5 V` = logic `1`)**.
  - A `74HC595` rising clock edge (`0 → 1` on `SR_CLK`) happens when `pyserial` transitions **`ser.rts = True` → `ser.rts = False`**!
- **Snag C (Linux/macOS auto-DTR on port open)**: Opening `/dev/ttyUSB*` in Linux or `pymcuprog`/`serialupdi` often toggles `DTR`/`RTS` automatically upon `open()`, which would clock garbage into `U2` and deselect the mux! Either configure `termios` (`-hupcl`) / open the port once, shift the 5-clock channel selection via `DTR`/`RTS`, and pass the already-open serial handle (or hold `DTR`/`RTS` steady during UPDI traffic).

### 2. Male vs. Female `2×4` SMD Footprint Column Mirroring!
In KiCad 10's standard footprint libraries at `rot = 0`:
- **Male** `PinHeader_2x04_P2.54mm_Vertical_SMD` (`C32713284`) places **Odd pins (`1,3,5,7`) on the LEFT (`dx = -2.525 mm`)** and **Even pins (`2,4,6,8`) on the RIGHT (`dx = +2.525 mm`)**—matching `Conn_02x04_Odd_Even` directly—and spans **`±5.89 mm`** wide across its gull-wing tabs.
- **Female** `PinSocket_2x04_P2.54mm_Vertical_SMD` mirrors the columns (`Odd = RIGHT`, `Even = LEFT`) because a socket mates upside-down relative to a header!
- **Never** swap `MALE_2X4_FP` back to `PinSocket` without also swapping odd/even columns on `J3`, `J4`, `J5`, `J7`, `_make_330r_bank_parts()`, and `_make_audio_sum_resistors()`.

### 3. `PJ-320D` (`J6`) 4-Pole TRRS Footprint vs. 3-Pole TRS Stereo Headphones
`PJ-320D` (`C431535`) is physically a **4-conductor (`T, R1, R2, S`)** jack:
- When a standard **3-pole TRS** stereo headphone plug is inserted, its long ground Sleeve bridges **`R2` and `S` together**.
- When a modern **4-pole CTIA** smartphone/laptop headset is inserted, `T = Left`, `R1 = Right`, **`R2 = GND`**, and `S = Mic`.
- **Never wire `R2` to `JACK_R`!** Doing so shorts the Right headphone channel directly to `GND` whenever a 3-pole TRS plug is inserted. Always wire `T = JACK_L`, `R1 = JACK_R`, **`R2 = GND`**, and **`S = GND`** so both 3-pole TRS headphones and 4-pole CTIA headsets work cleanly.
- Also note: `Jack_3.5mm_PJ320D_Horizontal` has 3 barrel-snout lines at `x = -8.375 mm` that overhang `2.0 mm` past the PCB edge when flush-mounted (`make_tiny1616four.py` moves those 3 lines from `F.SilkS` to `F.Fab` for `silk_edge_clearance`), and its `(0, 0)` origin sits `1.00 mm` left of EasyEDA's `C431535` pick-and-place centroid (`"FT Position Offset": "1.0, 0.0"` shifts `Mid X` from `94.7` to `93.7` at `rot = 180`).

### 4. Tactile Pushbutton `K2-1808SN-A4SW-01` (`C92589`) Internal Bar Orientation
On the `4.2 × 3.2 mm` 4-pad tactile switch (`KEY-SMD_4P-L4.2-W3.2-P2.20-LS5.1-TL`), pads **`1` and `2` are internally shorted** across the top bar and pads **`3` and `4` are internally shorted** across the bottom bar (pressing bridges `{1,2}` to `{3,4}`).
- *(Historical bug caught from `jerboa2f`)*: `jerboa2f`'s schematic symbol drew `1–3` shorted and `2–4` shorted, which would permanently short `PUSH` to `GND` if wired `{1,3}=PUSH, {2,4}=GND`. Always keep **`{1, 2} = PUSH`** and **`{3, 4} = GND`**.

### 5. `CH340K` (`U1`, `C968586`) Pin 10 (`V3`), `EPAD` (Pin 11) & `ESSOP-10` BOM Footprint Name
- **At `VCC = +5 V`, NEVER connect `V3` (Pin 10) to `+5 V`!** On `CH340K`, `V3` is the output of the internal `3.3 V` USB transceiver regulator when `VCC = 5 V` and must connect **only** to `100 nF` bypass capacitor `C3` to `GND` (`V3` is only tied to `VCC` in `3.3 V`-powered designs).
- **`EPAD` (Pin 11)** underneath the `ESSOP-10` package is `GND` (`U1` Pin 3 and Pin 11 are stacked at the same coordinate in KiCad's `Interface_USB:CH340K` symbol; `kicad10_hier_gen.py` deduplicates stacked pins automatically). Drop a `GND` via in `EPAD` to the inner `In1.Cu` ground plane.
- **`ESSOP-10-150mil-1mm` Exact JLCPCB BOM Package Matching & "Out of Production" Auto-Substitution**: KiCad names the physical `3.9 × 4.9 mm` (`150 mil` body width), `1.0 mm`-pitch, `2.1 × 3.3 mm`-EPAD footprint `SSOP-10-1EP_3.9x4.9mm_P1mm_EP2.1x3.3mm`, whereas JLCPCB catalogs `C968586` (`WCH(Jiangsu Qin Heng) CH340K`) with exact `Package` string **`ESSOP-10-150mil-1mm`**. `make_tiny1616four.py` names the footprint **`tiny1616four:ESSOP-10-150mil-1mm`** (`"FT Rotation Offset": "270"`), and `export_fab.py` asserts at export time that `U1` = `C968586` in `bom.csv`. **Manual Upload Check Required**: JLCPCB flags `C968586` as *"out of production"* in its catalog (even while holding thousands in stock!) and automatically substitutes another part on BOM upload—always manually re-select **`C968586`** on JLCPCB's BOM review screen before checkout.

### 6. `USB1` (`TYPE-C 16PIN 2MD(073)`) EasyEDA Footprint Patches
EasyEDA's raw footprint for `C2765186` defines the two `0.70 mm` plastic alignment holes as plated `thru_hole` pads with `size = 0.70 mm, drill = 0.70 mm` (`0 mm` annular ring!) and `0.1812 mm` hole-to-SMD-pad clearance, plus `F.SilkS` lines overlapping shield pads `13`/`14`. Keep the declarative `patches` in `make_tiny1616four.py` (`np_thru_hole` + silkscreen trim) and `min_hole_clearance: 0.18`.

### 7. Polarity of the `2 × 100 µF` Tantalum Output Capacitors (`C11`–`C14`, `C16133`)
A single-supply `+5 V` op-amp biased at **`+2.50 V` DC** driving a **`0 V` (`GND`)-referenced** headphone load (`R34`/`R36` `10 kΩ` bleed to `GND`) maintains a permanent, strictly positive **`+2.50 V` DC bias** across `C11`–`C14` (`CAP_POS_L/R = +2.5 V`, `JACK_L/R = 0 V` — safely derated at `40%` of `6.3 V`, with `22 Ω` series resistors eliminating inrush surge).
- **Watch Tantalum Stripe Convention & JLCPCB CPL Rotation Offsets**: Unlike diodes and aluminum cans (where the stripe marks `-` Cathode), **molded SMD tantalum capacitors mark Pin `1` (`+` Anode) with a stripe/bar**! On `PCM_JLCPCB:C_CASE-B-3528-21(mm)`, Pin `1` (`+`, left pad) already matches JLCPCB's `0°` orientation (`FT Rotation Offset = 0`). Meanwhile, KiCad's `PinHeader_2x04_P2.54mm_Vertical_SMD` (`C32713284`) requires `"FT Rotation Offset": "90"` and `Potentiometer_Alps_RK09K_Single_Vertical` (`C202373`) requires `"FT Rotation Offset": "270"` in `positions.csv`.

### 8. Alps `RK09K` Terminal `1` (CCW) vs. `3` (CW) vs. KiCad's `R_Potentiometer_US` Symbol!
KiCad's built-in `Device:R_Potentiometer_US` symbol places **Pin `1` at the TOP** and **Pin `3` at the BOTTOM** when unmirrored (`rot = 0`), tempting schematic authors (including `jerboa2f`) to connect `+5 V` / Signal Input to Pin `1` and `GND` to Pin `3`.
- On the physical **Alps `RK09K1130AP5`** (`Potentiometer_Alps_RK09K_Single_Vertical`), **Pin `1` is the Counter-Clockwise (CCW) end** and **Pin `3` is the Clockwise (CW) end**: rotating the vertical shaft **clockwise** (viewed from above) moves Wiper `2` **toward Pin `3`** (`R(2–3) → 0 Ω`).
- Because the shaft points straight up (`+Z`) out of `F.Cu`, in-plane footprint rotation (`rot = 0°`, `90°`, `180°`, `-90°`) does **not** change clockwise vs. counter-clockwise shaft sense.
- Therefore, all 6 potentiometers (`RV1`, `RV2`, and `RV101..RV401`) connect **Pin `3` = Top (`+5 V` or `AUD_SUM_L/R`)**, **Pin `2` = Wiper**, and **Pin `1` = Bottom (`GND`)**, and use `(mirror x)` on the schematic so Pin `3` sits cleanly at the top of the drawn symbol. Turning any knob clockwise always increases channel voltage or audio volume.

### 9. `0.96" 128×64 SSD1306` OLED Module Pin Order, `180°` Orientation & `5V`/`3.3V` I²C Levels
- **Verify Module `VCC`/`GND` Order Before Soldering**: Standard `Hosyond 0.96" 128×64 SSD1306` 4-pin modules have pins **`GND, VCC, SCL, SDA`** left-to-right along the top edge when viewed upright, which reverses to **`SDA, SCL, VCC, GND`** left-to-right when rotated `180°` in-plane to hang off the top edge (`J8`). *(Some non-Hosyond clone modules swap `GND` and `VCC`—always glance at the OLED silkscreen before plugging in!)*
- **`180°` Display Flip in Firmware**: Because the OLED hangs inverted (`180°` rotated) off the top edge, send SSD1306 init commands **`0xA0`** (segment remap normal) and **`0xC0`** (COM scan normal) instead of the usual `0xA1` / `0xC8` so text and oscilloscope traces render right-side up!
- **Why `R38` & `R39` (`10 kΩ` to `+5V`) Are Included on `OLED_SCL` / `OLED_SDA`**:
  1. When the optional OLED is **unplugged**, `TWI0` master hardware checks `SDA == 1 && SCL == 1` for `BUSSTATE = IDLE`; without on-board pull-ups, floating pins cause `TWI0` to stall indefinitely waiting for an idle bus.
  2. When a `Hosyond` OLED (which has an onboard `662K` `3.3 V` LDO and `4.7 kΩ` pull-ups to `3.3 V`) is **plugged in**, `10 kΩ` (`+5 V`) with `4.7 kΩ` (`+3.3 V`) sets the bus high level to **`~3.84 V`** (`< 115 µA`), comfortably above `ATtiny1616`'s worst-case `0.7 × VCC = 3.50 V` CMOS `V_IH` threshold while keeping current into the `3.3 V` OLED rail negligible.
- **Using External UPDI Header `J9` vs. On-Board USB UPDI**: Before attaching an external UPDI programmer to `J9`, make sure `U3` (`74HC4051`) is either unpowered or set to **Idle (`QA = 1`, `/E = HIGH`)** so `CH340K`'s `UPDI_COM` is isolated from the `UDPI_*` line you are driving externally.
