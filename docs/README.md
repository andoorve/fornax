# Fornax — RTL Architecture & Module Documentation (`docs/`)

This directory contains a deep-dive guide to every Verilog/SystemVerilog source file in `src/` — including block schematics, timing waveforms, exact RTL snippets, subtle design invariants, and how the testbenches in `tb/` verify each behavior.

> **New to the chip?** Start with **[walkthrough.md](walkthrough.md)** — it generates one shared full-chip waveform (`tb/walkthrough.vcd` from `tb/walkthrough.s`), provides a master timestamp index across all 8 execution phases, and links into the **Waveform Tour** section at the bottom of each module doc below.

---

## System Overview

**Fornax** is a **4-core RV32I + Zfinx single-precision FP cluster** targeting GF180MCU (`wafer.space` MPW, default slot `1x0p5` with 6 input pads and 48 bidirectional pads).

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
                          └───────────────────────────────┴─────────┴─┘
                                                               │
         ┌──────────────────────┬───────────────────────┬──────┴───────────────┐
         ▼                      ▼                       ▼                      ▼
   4x Compute Cores        Shared I$ +             2x TDM Scratchpads     Collective
   fetch + backend         Broadcast Arbiter       SMEM0 (Cores 0-1)      Interconnect
   + ctlpath + lsu         + Cohort Lockstep       SMEM1 (Cores 2-3)      (int + FP)
   (dec, rf, alu, fpu)     (icache + sram)         (512x32 @ 2x clk)
```

### Key Architectural Themes

1. **Two Clock Domains (`clk` @ 2× and `clk_cpu` @ 1×):** External `clk` (40 MHz / 25 ns signoff; SDRAM parameterized for 20–40 MHz) drives the SDRAM controller, host SPI mailbox, network interface, and the 2× TDM scratchpad macros. An Integrated Clock Gate (`icgtp_4`) divides it cleanly to `clk_cpu` (1×, 20 MHz) for the 4 cores, shared I$, and arbiters. Responses crossing back from 2× to 1× stage on the **midpoint edge** (`clk_div_en == 0`) to eliminate ICG hold-skew hazards.
2. **One Shared I$ Serving 4 Cores (`datapath.sv` + `icache.sv` + `fetch.sv`):** Rather than 4 instruction caches, a broadcast arbiter presents one leader's address to a single 1 KB direct-mapped I$ and broadcasts certified words to every core whose previous-cycle address matched. A 20-FF **peer-mask cohort** layer keeps cores executing the same PC lockstepped across asymmetric LSU/SDRAM stalls.
3. **2-Stage Pipeline (IF → ID/EX/WB) with Multi-Cycle Stalls:** `fetch.sv` pipelines instruction fetch ahead of execution across the skew-1 synchronous I$ (`inst_r`/`pc_r`/`vld_r` IF/EX register, uniform 2-cycle redirect penalty on taken branches/jumps) to sustain 1 CPI on sequential ALU/branch/scratchpad-store streams. Because decode, execute, and writeback all complete in one unpipelined backend stage, no data-hazard forwarding muxes are needed; multi-cycle operations (loads, SDRAM/NET accesses, collectives, FP add/mul/cvt) simply stall `fetch` until completion.
4. **Bank-Striped SDRAM & Off-Chip Switch Networking:** Each core owns a private SDRAM bank (`bank = core_id`) while code refills live in fixed bank 0. Ordinary `LW`/`SW` to `0xF000_0000` route to `net_ni` instead of SDRAM for multi-chip messaging through an off-chip SPI switch.

---

## Module & Verification Index

| Doc | `src/` File(s) | Primary Testbench(es) | System / E2E Coverage |
|---|---|---|---|
| [defines.md](defines.md) | `core_defines.svh`, `slot_defines.svh`, `generated_defines.svh` | `decode_tb.sv` | All TBs |
| [chip_top.md](chip_top.md) | `chip_top.sv` | `chip_gls_tb.sv` | `make gls`, `make gls-sdf` |
| [chip_core.md](chip_core.md) | `chip_core.sv` | `chip_quiescence_tb.sv`, `chip_e2e_tb.sv` | `chip_gls_tb.sv`, `prog_sdram_tb.sv` |
| [datapath.md](datapath.md) | `datapath.sv` | `datapath_tb.sv`, `arb_starve_tb.sv`, `formal/opt_equiv.sby` | `prog_tb.sv`, `prog_sdram_tb.sv`, `chip_e2e_tb.sv` |
| [fetch.md](fetch.md) | `fetch.sv` | `fetch_tb.sv`, `formal/fetch.sby` | `datapath_tb.sv`, `chip_e2e_tb.sv` |
| [icache.md](icache.md) | `icache.sv`, `cache_sram_I.sv` | `icache_tb.sv`, `formal/icache.sby` | `datapath_tb.sv`, `prog_sdram_tb.sv`, `chip_e2e_tb.sv` |
| [decode.md](decode.md) | `decode.sv`, `extend.sv` | `decode_tb.sv` | `backend_tb.sv`, `datapath_tb.sv` |
| [register_file.md](register_file.md) | `register_file.sv` | `register_file_tb.sv` | `backend_tb.sv`, `datapath_tb.sv` |
| [alu.md](alu.md) | `alu.sv` | `alu_tb.sv`, `formal/opt_equiv.sby` | `backend_tb.sv`, `datapath_tb.sv` |
| [backend.md](backend.md) | `backend.sv` | `backend_tb.sv`, `formal/opt_equiv.sby` | `datapath_tb.sv`, `chip_e2e_tb.sv` |
| [ctlpath.md](ctlpath.md) | `ctlpath.sv` | `ctlpath_tb.sv` | `datapath_tb.sv`, `chip_e2e_tb.sv` |
| [fpu.md](fpu.md) | `fpu.sv` | `fpu_tb.sv` (`tb/fpu_vecs.hex`) | `backend_tb.sv`, `collective_tb.sv`, `chip_e2e_tb.sv` |
| [lsu.md](lsu.md) | `lsu.sv` | `lsu_tb.sv` | `datapath_tb.sv`, `chip_e2e_tb.sv` |
| [scratchpad.md](scratchpad.md) | `scratchpad.sv` | `lsu_tb.sv` | `datapath_tb.sv`, `chip_e2e_tb.sv` |
| [sram_wrappers.md](sram_wrappers.md) | `sram256_sp.sv`, `sram512_sp.sv`, `sram256x8m8wm1_wrapper.sv`, `sram512x8m8wm1_wrapper.sv` | `icache_tb.sv`, `lsu_tb.sv` | `chip_gls_tb.sv` (real GF180 macros + SDF) |
| [collective.md](collective.md) | `collective.sv` | `collective_tb.sv` | `datapath_tb.sv`, `chip_e2e_tb.sv` |
| [sdram_ctrl.md](sdram_ctrl.md) | `sdram_ctrl.sv` | `sdram_ctrl_tb.sv` (8× `sdram_model.sv`), `formal/sdram_ctrl.sby` | `prog_sdram_tb.sv`, `chip_e2e_tb.sv`, `chip_gls_tb.sv` |
| [host_spi_slave.md](host_spi_slave.md) | `host_spi_slave.sv` | `mailbox_tb.sv`, `formal/host_spi_slave.sby` | `prog_sdram_tb.sv`, `chip_e2e_tb.sv`, `chip_gls_tb.sv` |
| [mailbox.md](mailbox.md) | `mailbox.sv` | `mailbox_tb.sv`, `formal/mailbox.sby` | `chip_quiescence_tb.sv`, `chip_e2e_tb.sv`, `chip_gls_tb.sv` |
| [net_ni.md](net_ni.md) | `net_spi_slave.sv`, `net_ni.sv` | `spi_net_engine_tb.sv`, `spi_mport_ni_tb.sv`, `switch_top_tb.sv`, `formal/net_spi_slave.sby`, `formal/net_ni.sby` | `chip_quiescence_tb.sv`, `chip_e2e_tb.sv`, `chip_gls_tb.sv` |

---

## Running Verification

| Command | What It Runs |
|---|---|
| `make test` | Runs `scripts/test.sh`: all 17 unit/fabric testbenches + `verilator-lint` (`chip_core` + `switch_top`/`spi_mport`) + `asm.py --self-test` + `chip_quiescence_tb` + `chip_e2e_tb` + `halt_quiesce.s` on `prog_sdram_tb` (22 checks total). Regenerates `tb/fpu_vecs.hex` first. |
| `make formal` | Runs all 11 SymbiYosys formal verification suites (13 tasks: `mailbox`, `net_ni`, `host_spi_slave`, `net_spi_slave`, `fetch`, `icache`, `chip_core_bridges`, `lsu_scratchpad`, `collective`, `sdram_ctrl`, `opt_equiv`). |
| `make lint` | `verilator --lint-only -Wall` on `chip_core` (`NUM_INPUT_PADS=6`, `NUM_BIDIR_PADS=48`) and `switch/switch_top.sv` + `switch/spi_mport.sv`. |
| `make e2e` | Full-chip RTL simulation (`chip_e2e_tb.sv` + `chip_e2e_env.svh`) with zero `force` statements, 2× SDR SDRAM models (`tb/sdram_model.sv`, overridable via `SDRAM_MODEL=...`), SPI mailbox boot, and `spi_mport` NET loopback. |
| `make e2e-stress` | Runs `stress_hazards.s`, `stress_stagger_net.s`, and `stress_smc_fencei.s` back-to-back in one chip session without resetting between programs. |
| `make halt-quiesce-check` | Runs `chip_quiescence_tb` + `halt_quiesce.s` (`+EXPECT_HALT_PENDING`) on `prog_sdram_tb`. |
| `make run-prog PROG=foo.s` | Assembles and runs a custom program on 4-core `prog_tb.sv` (ideal SDRAM model). |
| `make run-prog-sdram PROG=foo.s` | Same, through real `sdram_ctrl` + `mailbox` + SDR SDRAM models (`tb/sdram_model.sv` by default). |
| `make gls` / `make gls-sdf` | Post-PnR gate-level simulation (zero-delay or SDF-annotated) of `chip_top.nl.v` using the exact same pad-level harness (`chip_e2e_env.svh`). |
