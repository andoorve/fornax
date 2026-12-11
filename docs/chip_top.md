# `chip_top.sv` — Padring & Tapeout Top Level

**Source file:** `src/chip_top.sv`
**Clock domain:** Structural (no sequential logic; connects padring directly to `chip_core`)

---

## 1. Purpose

`chip_top.sv` is the physical tapeout top-level module for the wafer.space GF180MCU MPW shuttle. It:
1. Maps generic pad macro names onto either the foundry (`gf180mcu_fd_io`) or open-source community (`gf180mcu_ocd_io`) I/O cell library.
2. Instantiates all power, ground, clock, reset, dedicated-input, and bidirectional tri-state pads required by the active slot (`slot_defines.svh`).
3. Instantiates `chip_core` with the slot's pad counts and SDRAM frequency parameters (`SDRAM_CLK_FREQ = 40`, `SDRAM_MIN_CLK_FREQ = 20`).
4. Instantiates the mandatory wafer.space shuttle identification macros (`qrcode_id`, `shuttle_id`, `project_id`, `marker`, `wafer_space_logo`).

---

## 2. Schematic

```
  External Bondpads (SLOT_1X0P5)
  ┌─────────────────────────────────────────────────────────────────────┐
  │  DVDD x7, DVSS x7, VDD x1, VSS x1   (power/ground pad cells)        │
  │                                                                     │
  │  clk_PAD   ──► [ in_s (Schmitt) ] ──────────────────► clk           │
  │  rst_n_PAD ──► [ in_c (CMOS)    ] ──────────────────► rst_n         │
  │                                                                     │
  │  input_PAD[5:0]   ──► [ in_s x6 ] ◄── PU / PD ──────► input_*       │
  │                                                                     │
  │  bidir_PAD[47:0] ◄──► [ bi_24t x48 ] ◄─ A/OE/IE/CS/SL/PU/PD ──►     │
  │                                                      │              │
  │                                               ┌──────▼───────────┐  │
  │                                               │    chip_core     │  │
  │                                               └──────────────────┘  │
  │  (* keep *) tapeout macros:                                         │
  │    qrcode_id | shuttle_id | project_id | marker | wafer_space_logo  │
  └─────────────────────────────────────────────────────────────────────┘
```

---

## 3. Key Implementation Details

### Pad Library Aliasing & Voltage Domain Shorting

```systemverilog
`ifdef PAD_gf180mcu_ocd_io
  `define gf180mcu_xxx_io__vdd    gf180mcu_ocd_io__vdd
  ...
  `define gf180mcu_xxx_io__bi_24t gf180mcu_ocd_io__bi_24t
`else
  `define gf180mcu_xxx_io__vdd    gf180mcu_fd_io__dvdd   // foundry pads share I/O & core supply
  ...
  `define gf180mcu_xxx_io__bi_24t gf180mcu_fd_io__bi_24t
`endif
```

When using foundry pads (`PAD_gf180mcu_fd_io`) with `USE_POWER_PINS`, `chip_top.sv` shorts `VDD = DVDD` and `VSS = DVSS` because the foundry library uses a unified supply rail.

### Pad Cell Choices
- **`clk_pad` (`in_s`):** Schmitt-trigger input pad (`PU=0, PD=0`) to reject noise on the external clock edge.
- **`rst_n_pad` (`in_c`):** Standard CMOS input (`PU=0, PD=0`).
- **`inputs[0..NUM_INPUT_PADS-1]` (`in_s`):** Schmitt-trigger inputs for all 6 SPI signals (matching delay and hysteresis across `sclk`/`mosi`/`cs_n`), with pull-up/pull-down controlled by `chip_core` (`PD=1` on SPI `sclk`/`mosi` `input[0,1,3,4]`, `PU=1, PD=0` on active-low `cs_n` `input[2,5]` when `SPI_EN = 1`).
- **`bidir[0..NUM_BIDIR_PADS-1]` (`bi_24t`):** 24 mA tri-state bidirectional pads driven by `bidir_out` (`A`), `bidir_oe` (`OE`), `bidir_ie` (`IE`), `bidir_cs` (`CS`), `bidir_sl` (`SL`), `bidir_pu` (`PU`), and `bidir_pd` (`PD`), returning pad state on `bidir_in` (`Y`). Every pad cell carries `(* keep *)` so synthesis never strips padring macros.

---

## 4. Verification

`chip_top.sv` is excluded from RTL Verilator lint (`SRC_FILES` filters it out because PDK pad models aren't RTL) and is instead verified directly on the post-PnR gate-level netlist:

- **`tb/chip_gls_tb.sv`** (`make gls` and `make gls-sdf`):
  - Instantiates the synthesized/routed `chip_top` netlist (`final/nl/chip_top.nl.v`) together with `tb/ws_ip_stubs.v`, GF180 standard cell primitives, GF180 `sram256`/`sram512` behavioral/specify models, and `gf180mcu_fd_io.v`.
  - Includes `tb/chip_e2e_env.svh`, driving **only** `clk_PAD`, `rst_n_PAD`, `input_PAD`, and `bidir_PAD` with **zero `force` statements**.
  - In `make gls-sdf`, annotates the post-PnR corner SDF (`$sdf_annotate(sdf_path, dut)`) via `scripts/prep_gls_sdf.py` and checks full-chip execution, SDRAM AC timing, NET CRC-16, and zero output-pad `X`-leaks through the real pad cells.
