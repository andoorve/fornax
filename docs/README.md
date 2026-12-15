# Fornax — RTL Architecture & Module Documentation (`docs/`)

This directory contains an annotated engineering deep-dive into every Verilog/SystemVerilog source file in `src/` — including full port/parameter tables, FSM state-transition tables, register/bitfield/pin maps, cycle-by-cycle timing diagrams, subtle RTL & physical-design invariants, formal proof coverage, and interactive **Waveform Tours**.

> **New to the chip?** Start with **[walkthrough.md](walkthrough.md)** — it generates one shared full-chip waveform (`tb/walkthrough.vcd` from `tb/walkthrough.s`), provides a master timestamp index across all 8 execution phases, and links into the **Waveform Tour** section at the bottom of each module doc below.

---

## 1. System Overview

**Fornax** is a **4-core RV32I + Zfinx single-precision FP cluster** targeting GF180MCU (`wafer.space` MPW, default slot `1x0p5`: 6 Schmitt input pads + 48 24 mA bidirectional pads + 16 power/ground + 2 clk/rst = 72 bondpads).

```
                          ┌───────────────────────────────────────────┐
                          │               chip_top.sv                 │
                          │  GF180 Padring + Tapeout ID / Logo Cells  │
                          └─────────────────────┬─────────────────────┘
                                                │
                          ┌─────────────────────▼─────────────────────┐
                          │               chip_core.sv                │
                          │  clk (2x) ──► ICG (icgtp_4) ──► clk_cpu   │
                          │                                           │
   Host SPI pads ◄───────►│ host_spi_slave ─► mailbox ┐               │
   (in[2:0], bi[46])      │ (sclk/2x)                 │ SDRAM mux     │
                          │                           ▼               │
   SDRAM pads ◄──────────►│  sdram_ctrl (2x) ◄── 1:2 bridge ◄──┐      │
   (bi[42:0])             │                                    │      │
                          │                               ┌────┴────┐ │
   Switch SPI pads ◄─────►│ net_spi_slave ─► net_ni ◄─ br ┤ datapath│ │
   (in[5:3], bi[47])      │ (sclk/2x)             (2x)    │  (1x)   │ │
   Aux West (bi[45:43])   └───────────────────────────────┴─────────┴─┘
                                                               │
         ┌──────────────────────┬───────────────────────┬──────┴───────────────┐
         ▼                      ▼                       ▼                      ▼
   4x Compute Cores        Shared I$ +             2x TDM Scratchpads     Collective
   fetch + backend         Broadcast Arbiter       SMEM0 (Cores 0-1)      Interconnect
   + ctlpath + lsu         + Cohort Lockstep       SMEM1 (Cores 2-3)      (14 int + 3 FP)
   (dec, rf, alu, fpu)     (icache + sram)         (512x32 @ 2x clk)
```

### Key Architectural Themes

1. **Two Synchronous Clocks (`clk` @ 40 MHz / 2× and `clk_cpu` @ 20 MHz / 1×) + Two Async SPI Clocks:** External `clk` drives `sdram_ctrl`, `mailbox`, `net_ni`, and the 2× TDM scratchpad SRAMs. A foundry Integrated Clock Gate (`icgtp_4`) divides it to `clk_cpu` for the 4 cores, shared I$, and arbiters. Responses crossing 2× → 1× stage exclusively on the **midpoint edge** (`clk_div_en == 0`) to eliminate ICG hold-skew hazards. Host and switch SPI shift registers run directly in their async `sclk` domains with whole-word 2-FF toggle CDC.
2. **One Shared I$ Serving 4 Cores (`datapath.sv` + `icache.sv` + `fetch.sv`):** A broadcast arbiter presents one leader's address to a single 1 KB direct-mapped I$ and broadcasts certified words to every core whose previous-cycle address matched (`addr_match_q`). A 20-FF **peer-mask cohort** layer keeps cores executing the same PC lockstepped across asymmetric LSU/SDRAM stalls.
3. **2-Stage Pipeline (IF → ID/EX/WB) with Multi-Cycle Stalls:** `fetch.sv` pipelines instruction fetch ahead of execution across the skew-1 synchronous I$ (`inst_r`/`pc_r`/`vld_r`, uniform 2-cycle redirect penalty) to sustain **1 CPI** on sequential ALU/branch/scratchpad-store streams. Because decode, execute, and writeback share one unpipelined stage, no data-hazard forwarding muxes are needed; multi-cycle operations (loads, SDRAM/NET accesses, collectives, FP add/mul/cvt) stall `fetch` until completion.
4. **Bank-Striped SDRAM & Off-Chip Switch Networking:** Each core owns a private SDRAM bank (`bank = core_id`) while code refills live in fixed Bank 0. Ordinary `LW`/`SW` to `0xF000_0000` route to `net_ni` instead of SDRAM for multi-chip messaging through an off-chip SPI switch.

---

## 2. Clock, Reset & CDC Domain Matrix

| Domain | Clock | Reset | Modules | Crossing Mechanisms |
|---|---|---|---|---|
| **2× System** | `clk` (40 MHz signoff) | `rst_n_sdram` (`rst_n_q1`, external `rst_n` only) | `sdram_ctrl`, `mailbox`, `net_ni`, `host_spi_slave`/`net_spi_slave` (`clk` side), TDM SRAMs | Midpoint staging (`clk_div_en==0`) to `clk_cpu`; 2-FF toggle CDC to/from SPI; 2-FF sync for `bidir_in[43]` GPIO |
| **1× Core** | `clk_cpu` (20 MHz, `icgtp_4`) | `rst_n_datapath` (`rst_n_q1 & mb_core_rst_n`), aligned via single `rst_n_1x` FF | `datapath`, 4× cores, `icache`, `collective`, SDRAM/NET arbiters | Single-FF sync to `clk` (`req_valid_2x`, `net_req_valid_2x`, `dp_done_2x`) |
| **Host SPI** | `input_in[0]` (`mb_sclk`, Mode 0) | Async `rst_n_sdram` + sync `c_frame_tog` epoch | `host_spi_slave` shift regs | `s_cmd_req` / `s_done_req` 2-FF toggles → `clk`; quasi-static `xc_tx_data` ← `clk` |
| **Switch SPI** | `input_in[3]` (`spi_s_sclk`, Mode 0) | Async `rst_n_sdram` + sync `c_frame_tog` epoch | `net_spi_slave` shift regs | `s_wd_req` / `s_lat_req` 2-FF toggles → `clk`; quasi-static `xc_word` ← `clk` |

---

## 3. System Address & Memory Map

| Address Space | Selector | Range | Backing Storage / Target |
|---|---|---|---|
| **Private Scratchpad** | `OP_LOAD_S` (`0x0B`) / `OP_STORE_S` (`0x2B`) | `0x000–0x3FF` (`addr[9:2]` = 256 words/core) | `SMEM0` (C0–1) / `SMEM1` (C2–3), 2× TDM `512×32` SRAM |
| **NET MMIO + GPIO** | `OP_LOAD`/`OP_STORE`, `addr[31:28] == 4'hF` | `0xF000_0000 – 0xF000_0018` (`addr[4:2]`) | `net_ni.sv` (`NET_ID`, `NET_STATUS`, `TX`/`RX`, `GPIO`, `NET_CTRL`) |
| **Private SDRAM Data** | `OP_LOAD`/`OP_STORE`, `addr[31:28] != 4'hF` | 26-bit local (`64 MB`/core) → 28-bit global | `sdram_ctrl.sv`, bank = `core_id[1:0]` (`{local[25:21], c[1:0], local[20:0]}`) |
| **Shared Instruction** | `fetch.imem_addr[25:0]` | 26-bit local → Bank 0 of SDRAM | 1 KB `icache.sv` (64 sets × 16B lines) → `sdram_ctrl` Bank `2'b00` |
| **Host Mailbox SPI** | `host_spi_slave` 48-bit frames | `cmd_addr[6:0]`: `0x00–0x24` | `mailbox.sv` (`ID`, `STATUS`, `CMD`, `ARG0`, `ARG1`, `DATA`, `NETCFG`, `NETCTL`) |

### On-Die Storage Footprint
- **Hard SRAM macros (14 total = 5.5 KB):** 6 × `sram256x8m8wm1` (I$: 256 × 48b = 1 KB data + 512 B tags) + 8 × `sram512x8m8wm1` (`SMEM0` + `SMEM1`: 2 × 2 KB).
- **Register files:** 4 × 31 × 32b = 3,968 FFs (no reset; shared by RV32I + Zfinx).
- **Cohort lockstep:** 20 FFs (`cohort_mask_q[15:0]` + `lane_done_q[3:0]`).
- **NI packet buffers:** 4 × 8 × 32b TX + 4 × 8 × 32b RX (`MAX_PAYLOAD_WORDS = 6`).

---

## 4. Module & Verification Index

| Doc | `src/` File(s) | Primary Testbench(es) | Formal / System / E2E Coverage |
|---|---|---|---|
| [defines.md](defines.md) | `core_defines.svh`, `slot_defines.svh`, `generated_defines.svh` | `decode_tb.sv` | All TBs |
| [chip_top.md](chip_top.md) | `chip_top.sv` | `chip_gls_tb.sv` | `make gls`, `make gls-sdf` |
| [chip_core.md](chip_core.md) | `chip_core.sv` | `chip_quiescence_tb.sv`, `chip_e2e_tb.sv` | `formal/chip_core_bridges.sby`, `chip_gls_tb.sv`, `prog_sdram_tb.sv` |
| [datapath.md](datapath.md) | `datapath.sv` | `datapath_tb.sv`, `arb_starve_tb.sv` | `formal/opt_equiv.sby`, `prog_tb.sv`, `prog_sdram_tb.sv`, `chip_e2e_tb.sv` |
| [fetch.md](fetch.md) | `fetch.sv` | `fetch_tb.sv` | `formal/fetch.sby`, `datapath_tb.sv`, `chip_e2e_tb.sv` |
| [icache.md](icache.md) | `icache.sv`, `cache_sram_I.sv` | `icache_tb.sv` | `formal/icache.sby`, `datapath_tb.sv`, `prog_sdram_tb.sv`, `chip_e2e_tb.sv` |
| [decode.md](decode.md) | `decode.sv`, `extend.sv` | `decode_tb.sv` | `backend_tb.sv`, `datapath_tb.sv` |
| [register_file.md](register_file.md) | `register_file.sv` | `register_file_tb.sv` | `backend_tb.sv`, `datapath_tb.sv` |
| [alu.md](alu.md) | `alu.sv` | `alu_tb.sv` | `formal/opt_equiv.sby`, `backend_tb.sv`, `datapath_tb.sv` |
| [backend.md](backend.md) | `backend.sv` | `backend_tb.sv` | `formal/opt_equiv.sby`, `datapath_tb.sv`, `chip_e2e_tb.sv` |
| [ctlpath.md](ctlpath.md) | `ctlpath.sv` | `ctlpath_tb.sv` | `datapath_tb.sv`, `chip_e2e_tb.sv` |
| [fpu.md](fpu.md) | `fpu.sv` | `fpu_tb.sv` (`tb/fpu_vecs.hex`) | `formal/opt_equiv.sby`, `backend_tb.sv`, `collective_tb.sv`, `chip_e2e_tb.sv` |
| [lsu.md](lsu.md) | `lsu.sv` | `lsu_tb.sv` | `formal/lsu_scratchpad.sby`, `datapath_tb.sv`, `chip_e2e_tb.sv` |
| [scratchpad.md](scratchpad.md) | `scratchpad.sv` | `lsu_tb.sv` | `formal/lsu_scratchpad.sby`, `datapath_tb.sv`, `chip_e2e_tb.sv` |
| [sram_wrappers.md](sram_wrappers.md) | `sram256_sp.sv`, `sram512_sp.sv`, `sram{256,512}x8m8wm1_wrapper.sv` | `icache_tb.sv`, `lsu_tb.sv` | `chip_gls_tb.sv` (real GF180 macros + SDF) |
| [collective.md](collective.md) | `collective.sv` | `collective_tb.sv` | `formal/collective.sby`, `datapath_tb.sv`, `chip_e2e_tb.sv` |
| [sdram_ctrl.md](sdram_ctrl.md) | `sdram_ctrl.sv` | `sdram_ctrl_tb.sv` (8× `sdram_model.sv`) | `formal/sdram_ctrl.sby`, `prog_sdram_tb.sv`, `chip_e2e_tb.sv`, `chip_gls_tb.sv` |
| [host_spi_slave.md](host_spi_slave.md) | `host_spi_slave.sv` | `mailbox_tb.sv` | `formal/host_spi_slave.sby`, `prog_sdram_tb.sv`, `chip_e2e_tb.sv`, `chip_gls_tb.sv` |
| [mailbox.md](mailbox.md) | `mailbox.sv` | `mailbox_tb.sv` | `formal/mailbox.sby`, `formal/opt_equiv.sby`, `chip_quiescence_tb.sv`, `chip_e2e_tb.sv` |
| [net_spi_slave.md](net_spi_slave.md) | `net_spi_slave.sv` | `spi_net_engine_tb.sv`, `spi_mport_ni_tb.sv` | `formal/net_spi_slave.sby`, `chip_e2e_tb.sv`, `chip_gls_tb.sv` |
| [net_ni.md](net_ni.md) | `net_ni.sv` | `spi_net_engine_tb.sv`, `spi_mport_ni_tb.sv`, `switch_top_tb.sv` | `formal/net_ni.sby`, `chip_quiescence_tb.sv`, `chip_e2e_tb.sv` |

---

## 5. Running Verification

| Command | What It Runs |
|---|---|
| `make test` | Runs `scripts/test.sh`: all 17 unit/fabric testbenches + `verilator-lint` (`chip_core` + `switch_top`/`spi_mport`) + `asm.py --self-test` + `chip_quiescence_tb` + `chip_e2e_tb` + `halt_quiesce.s` on `prog_sdram_tb` (22 checks total). Regenerates `tb/fpu_vecs.hex` first. |
| `make formal` | Runs all 11 SymbiYosys formal verification suites (13 tasks: `mailbox`, `net_ni`, `host_spi_slave`, `net_spi_slave`, `fetch`, `icache`, `chip_core_bridges`, `lsu_scratchpad`, `collective`, `sdram_ctrl`, `opt_equiv`). |
| `make lint` | `verilator --lint-only -Wall` on `chip_core` (`NUM_INPUT_PADS=6`, `NUM_BIDIR_PADS=48`) and `switch/switch_top.sv` + `switch/spi_mport.sv`. |
| `make e2e` | Full-chip RTL simulation (`chip_e2e_tb.sv` + `chip_e2e_env.svh`) with zero `force` statements, 2× SDR SDRAM models (`tb/sdram_model.sv`, overridable via `SDRAM_MODEL=...`), SPI mailbox boot, and `spi_mport` NET loopback. |
| `make e2e-stress` | Runs `stress_hazards.s`, `stress_stagger_net.s`, and `stress_smc_fencei.s` back-to-back in one chip session without resetting between programs. |
| `make halt-quiesce-check` | Runs `chip_quiescence_tb` + `halt_quiesce.s` (`+EXPECT_HALT_PENDING`) on `prog_sdram_tb`. |
| `make run-prog PROG=foo.s` | Assembles and runs a custom program on 4-core `prog_tb.sv` (ideal SDRAM model). |
| `make run-prog-sdram PROG=foo.s` | Same, through real `sdram_ctrl` + `mailbox` + SDR SDRAM models. |
| `make gls` / `make gls-sdf` | Post-PnR gate-level simulation (zero-delay or SDF-annotated) of `final/nl/chip_top.nl.v` using the exact same pad-level harness (`chip_e2e_env.svh`). |
