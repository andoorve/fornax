# `chip_top.sv` — Padring & Tapeout Top Level

**Source file:** `src/chip_top.sv`
**Clock domain:** Structural (zero sequential logic; connects GF180 padring directly to `chip_core`)

---

## 1. Purpose

`chip_top.sv` is the physical tapeout top-level module for the wafer.space GF180MCU MPW shuttle. It:
1. Aliases generic pad macro names onto either the foundry (`gf180mcu_fd_io`, default) or open-source community (`gf180mcu_ocd_io`) I/O cell library.
2. Instantiates all power, ground, clock, reset, dedicated-input, and bidirectional 24 mA tri-state pads required by the active slot (`slot_defines.svh`).
3. Instantiates `chip_core` with the slot's pad counts and SDRAM frequency parameters (`SDRAM_CLK_FREQ = 40`, `SDRAM_MIN_CLK_FREQ = 20`).
4. Instantiates the mandatory wafer.space shuttle identification macros (`qrcode_id`, `shuttle_id`, `project_id`, `marker`, `wafer_space_logo`).

---

## 2. Parameters & Port Interface

| Parameter | Default (`SLOT_1X0P5`) | Description |
|---|---|---|
| `NUM_DVDD_PADS` / `NUM_DVSS_PADS` | `7` / `7` | I/O supply/ground pad count (from `slot_defines.svh`) |
| `NUM_VDD_PADS` / `NUM_VSS_PADS` | `1` / `1` | Core supply/ground pad count |
| `NUM_INPUT_PADS` | `6` | Dedicated Schmitt-trigger input pads (`input_PAD[5:0]`) |
| `NUM_BIDIR_PADS` | `48` | Bidirectional 24 mA pads (`bidir_PAD[47:0]`) |
| `SDRAM_CLK_FREQ` | `40` | Max SDRAM clock in MHz |
| `SDRAM_MIN_CLK_FREQ` | `20` | Min SDRAM clock in MHz |

| Port | Dir | Width | Pad Cell | Notes |
|---|---|---|---|---|
| `VDD`, `VSS`, `DVDD`, `DVSS` | inout | 1 each | `vdd`/`vss`/`dvdd`/`dvss` | Conditional under `` `ifdef USE_POWER_PINS ``; shorted (`VDD=DVDD`, `VSS=DVSS`) under `PAD_gf180mcu_fd_io` |
| `clk_PAD` | inout | 1 | `in_s` (Schmitt) | `PU=0, PD=0` → `clk_PAD2CORE` |
| `rst_n_PAD` | inout | 1 | `in_c` (CMOS) | `PU=0, PD=0` → `rst_n_PAD2CORE` |
| `input_PAD` | inout | `NUM_INPUT_PADS` | `in_s` (Schmitt) | `PU`/`PD` driven by `chip_core.input_pu`/`input_pd` |
| `bidir_PAD` | inout | `NUM_BIDIR_PADS` | `bi_24t` (24 mA) | Full `A`/`OE`/`Y`/`CS`/`SL`/`IE`/`PU`/`PD` wired to `chip_core` |

---

## 3. Schematic

```
  External Bondpads (SLOT_1X0P5 — 72 total pads: 16 power/gnd + 2 clk/rst + 6 in + 48 bidir)
  ┌─────────────────────────────────────────────────────────────────────────┐
  │  DVDD x7, DVSS x7, VDD x1, VSS x1   (power/ground pad cells)            │
  │                                                                         │
  │  clk_PAD   ──► [ in_s (Schmitt) ] ──────────────────► clk               │
  │  rst_n_PAD ──► [ in_c (CMOS)    ] ──────────────────► rst_n             │
  │                                                                         │
  │  input_PAD[5:0]   ──► [ in_s x6 ] ◄── PU / PD ──────► input_*           │
  │                                                                         │
  │  bidir_PAD[47:0] ◄──► [ bi_24t x48 ] ◄─ A/OE/IE/CS/SL/PU/PD ──►         │
  │                                                      │                  │
  │                                               ┌──────▼───────────┐      │
  │                                               │   i_chip_core    │      │
  │                                               └──────────────────┘      │
  │  (* keep *) tapeout macros:                                             │
  │    qrcode_id | shuttle_id | project_id | marker | wafer_space_logo      │
  └─────────────────────────────────────────────────────────────────────────┘
```

---

## 4. Deep Implementation Details

### 4.1 Pad Library Aliasing & Unified Foundry Supply
```systemverilog
`ifdef PAD_gf180mcu_ocd_io
  `define gf180mcu_xxx_io__vdd    gf180mcu_ocd_io__vdd
  ...
`else
  `define gf180mcu_xxx_io__vdd    gf180mcu_fd_io__dvdd   // foundry pads share I/O & core rail
  ...
`endif
```
When `USE_POWER_PINS` and `PAD_gf180mcu_fd_io` are both defined, `assign VDD = DVDD; assign VSS = DVSS;` reflects the GF180MCU 5V foundry padring's single-domain supply rail.

### 4.2 Pad Cell Selection Rationale
- **`clk_pad` (`in_s`):** Schmitt-trigger hysteresis prevents double-clocking on slow/noisy external clock edges.
- **`rst_n_pad` (`in_c`):** Standard CMOS receiver; `chip_core` immediately synchronizes `rst_n_PAD2CORE` into `rst_n_q1`.
- **`inputs[5:0]` (`in_s`):** All 6 SPI inputs (mailbox `sclk`/`mosi`/`cs_n` + NET switch `sclk`/`mosi`/`cs_n`) use identical Schmitt-trigger pads so `sclk`-to-`mosi`/`cs_n` pad delays match and ringing on external SPI cables does not cause spurious `sclk` edges.
- **`bidir[47:0]` (`bi_24t`):** 24 mA drive strength meets 40 MHz SDR SDRAM capacitive load on `dq`/`addr`/`ctrl`; `(* keep *)` on every pad and tapeout macro prevents Yosys from pruning unreferenced physical instances.

---

## 5. Verification

`chip_top.sv` is excluded from Verilator RTL lint (`SRC_FILES` filters it out because PDK pad models are non-RTL) and is verified directly on the post-PnR gate-level netlist:

- **`tb/chip_gls_tb.sv`** (`make gls` and `make gls-sdf`):
  - Instantiates the routed `final/nl/chip_top.nl.v` together with `tb/ws_ip_stubs.v`, GF180 standard-cell primitives, GF180 `sram256`/`sram512` models, and `gf180mcu_fd_io.v`.
  - Includes `tb/chip_e2e_env.svh`, driving **only** `clk_PAD`, `rst_n_PAD`, `input_PAD`, and `bidir_PAD` with **zero `force` statements**.
  - In `make gls-sdf`, annotates the post-PnR corner SDF (`$sdf_annotate(sdf_path, dut)`) prepared by `scripts/prep_gls_sdf.py` and checks full-chip execution, SDRAM AC timing, NET CRC-16, and zero output-pad `X`-leaks through real pad cells.
