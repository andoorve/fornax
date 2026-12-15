# Fornax — Interactive End-to-End Walkthrough (`docs/walkthrough.md`)

Read this before diving into individual module docs. It explains the whole chip by tracing **five concrete flows** across modules using exact RTL signal names from `src/`, paired with an **interactive waveform tour** of a single full-chip VCD (`tb/walkthrough.vcd`).

Each module doc (`docs/*.md`) also has a **Waveform Tour** section pointing into this same `tb/walkthrough.vcd`, so you can generate the waveform once and jump straight to the exact timestamps for any block.

---

## 1. Generate the Shared E2E Waveform (`tb/walkthrough.vcd`)

Run the dedicated 8-phase walkthrough program (`tb/walkthrough.s`) on the zero-force full-chip RTL testbench (`tb/chip_e2e_tb.sv` + `tb/chip_e2e_env.svh`) with real `sdram_ctrl`, 2× `W9825G6KH` SDR SDRAM models, async host SPI mailbox BFM, and the `switch/spi_mport.sv` CRC-16 network loopback:

```bash
make e2e PROG=tb/walkthrough.s PLUSARGS="+VCD=tb/walkthrough.vcd"
```

Open it in **Surfer** or **GTKWave**:

```bash
surfer tb/walkthrough.vcd
# or: gtkwave tb/walkthrough.vcd
```

- **Vendor SDRAM note:** By default, `make e2e` uses the Apache-2.0 cycle-accurate behavioral `W9825G6KH` model (`tb/sdram_model.sv`, `-DT5CL2 -DSDRAM_HAS_TIMING_ERRORS`). If you have an unencrypted Winbond `W9825G6KH.v` + `Config-AC.v` placed in `tb/`, pass `SDRAM_MODEL=tb/W9825G6KH.v` to the same command — all cycle-by-cycle timestamps match.
- **200 µs SDRAM power-up init:** By default, `$dumpoff` skips the 200 µs SDRAM power-up wait so the VCD stays small and starts right at `202.87 µs` (`STATUS.MEM_RDY == 1`). Pass `PLUSARGS="+VCD=tb/walkthrough.vcd +VCD_FULL"` if you also want to inspect the power-up `PRECHARGE ALL` / `AUTO-REFRESH` / `LMR` sequence.
- **Inspecting registers:** Icarus omits unpacked register arrays from VCDs, so `chip_e2e_tb.sv` mirrors every core's `x1..x31` as scalar wires at `chip_e2e_tb.g_vcd_core[0..3].g_vcd_reg[1..31].x`.
- **Root hierarchy:** All DUT signals live under `chip_e2e_tb.dut` (`chip_core`). Host/NET SPI + mailbox + NI live under `chip_e2e_tb.dut.g_hostif.*`; cores, I$, SMEM, and collectives live under `chip_e2e_tb.dut.u_datapath.*`.

---

## 2. Master Waveform Timeline (`tb/walkthrough.vcd`)

Use this table as your interactive index. Jump to any window in Surfer/GTKWave, load the signals listed, and follow the linked module doc for the deep dive:

| Window (µs) | Phase | What Happens | Module Waveform Tour |
|---|---|---|---|
| `202.87 – 357.59` | **0 · Boot & SPI Load** | `spi_mport` sends `OP_CFG` (`board=1, rank=5`); host enables `NETCTL=1`, streams 88 words of `tb/walkthrough.s` via `CMD_WRITE` into SDRAM Bank 0, verifies via `CMD_READ`, then sends `CMD_RUN` (`357.59 µs`) | [host_spi_slave.md](host_spi_slave.md), [mailbox.md](mailbox.md), [chip_core.md](chip_core.md) |
| `357.59 – 360.34` | **1 · I$ Miss, 1-CPI ALU, JAL/JALR** | Cold 4-word I$ refill from Bank 0; `coll.core_id` + 1-CPI ALU ops (`0x004–0x010`) broadcast to all 4 cores; `jal`/`jalr`/`beq` demonstrate the 2-cycle redirect penalty | [fetch.md](fetch.md), [icache.md](icache.md), [backend.md](backend.md) |
| `360.34 – 362.14` | **2 · Cohort Split & Barrier** | Divergent loop (`x6 = core_id + 1`) splits `cohort_mask_q` step-by-step (`0xffff → 0xeee1 → 0xcc21 → 0x8421`); `coll.barrier` (`362.09 µs`) rejoins all 4 back to `0xffff` | [datapath.md](datapath.md), [collective.md](collective.md) |
| `362.14 – 363.59` | **3 · TDM Scratchpad** | 1-cycle `sws` (`sp_store_1cyc`), 0-gap back-to-back 3-cycle `lws` (`u_lsu.state: 0→3→2→0`), byte-masked `sbs`, unsigned byte `lbus`, and final `lws` (`0x00A0_1010 + c*0x0001_0101`) | [lsu.md](lsu.md), [scratchpad.md](scratchpad.md) |
| `363.59 – 366.54` | **4 · Zfinx FPU** | Single-cycle `fmin.s`/`flt.s` (`364.49–364.54 µs`, `fpu.busy=0`) vs multi-cycle `fsub.s` (2 cyc), `fcvt.s.w` (2 cyc), `fmul.s` (5 cyc), `fadd.s` (2 cyc), `fcvt.w.s` (2 cyc) | [fpu.md](fpu.md) |
| `366.54 – 370.04` | **5 · Collectives** | `coll.add` (`366.59 µs`, sum=6), `coll.shuffle` ring rotate (`367.54 µs`), and non-associative `coll.fadd` sequential FPU tree (`369.34–369.99 µs`, `(1e7 + -1e7) + (1 + 1) = 2.0f`) | [collective.md](collective.md) |
| `370.04 – 382.09` | **6 · Bank-Striped SDRAM** | All 4 cores write private banks (`0x400`, row 1 miss → `ACTIVATE`+`WRITE`), hit open row (`0x404–0x40C`, `sw`+`lw`), then miss on row 4 (`0x1000` → `PRECHARGE`+`ACTIVATE`), interleaved with `AUTO-REFRESH` | [sdram_ctrl.md](sdram_ctrl.md), [datapath.md](datapath.md) |
| `382.09 – 411.44` | **7 · Off-Chip NET Loopback** | All 4 read `NET_ID` (`0x0001_0005`); Core 0 pushes 4-word packet to `NET_TX_DATA` (`tx_pick_v=1` at `391.39 µs`); `spi_mport` reads (`394.11 µs`), checks CRC-16, reflects via `OP_WRITE` (`403.00 µs`); Core 3 pops (`408.64 µs`) → `0xCAFE_3333` | [net_spi_slave.md](net_spi_slave.md), [net_ni.md](net_ni.md) |
| `390.94 – 422.89` | **8 · FENCE.I, HALT & Readback** | Staggered `fence.i` I$ flushes (`390.94`, `395.69`, `411.44 µs`) and halts (`cores_halted: 0110 → 0111 → 1111`); `quiescent` (`412.24 µs`) → `cleanup_done_q` (`412.31 µs`) → host `CMD_HALT` (`416.01 µs`) → `CMD_READ` (`421.71–422.89 µs`) | [icache.md](icache.md), [chip_core.md](chip_core.md), [mailbox.md](mailbox.md) |

---

## 3. The Whole Chip in 30 Seconds & Latency Reference

**Fornax** is a **4-core RV32I + Zfinx FP cluster** (`chip_top` → `chip_core` → `datapath`) that shares every expensive resource:
- **1 shared I$** (`icache`, 1 KB direct-mapped) feeding all 4 cores via a broadcast fetch arbiter + 20-FF peer-mask cohort lockstep.
- **2 shared scratchpads** (`SMEM0` for Cores 0–1, `SMEM1` for Cores 2–3), each a single 512×32 SRAM macro TDM-multiplexed at 2× clock (1 KB private/core).
- **1 SDRAM controller** (`sdram_ctrl`) behind a 5-port arbiter (4 core LSUs + 1 I$ refill port) and a host SPI `mailbox` mux.
- **1 collective interconnect** (`collective`) for cross-core barriers, reductions, and shuffles (`OP_COLL`).
- **1 network interface** (`net_ni` + `net_spi_slave`) for multi-chip messaging through an off-chip SPI switch.

### Instruction Execution Latency Reference (`clk_cpu` = 50 ns @ 20 MHz)

| Instruction Class | `clk_cpu` Cycles | Pipeline / Stall Notes |
|---|---|---|
| ALU (`ADD`, `SUB`, `SLL`, `SLT`, `LUI`, `AUIPC`, etc.) | **1** | 1 CPI sequential on warm I$; zero forwarding stalls |
| Branch (not taken) | **1** | `BEQ`/`BNE` use direct `rd1 == rd2` fast path |
| Branch (taken), `JAL`, `JALR` | **1 + 2 bubble** | Uniform 2-cycle skew-1 redirect (`1` cycle if target == `pc + 8`) |
| `OP_STORE_S` (`SBS`/`SHS`/`SWS`) | **1** | `sp_store_1cyc` in `S_IDLE`; 0-gap hazard-free before `LWS` |
| `OP_LOAD_S` (`LBS`/`LHS`/`LWS`/`LBUS`/`LHUS`) | **3** | `S_IDLE → S_SPWAIT → S_RESP` (TDM input reg + 2× SRAM + hold reg) |
| Zfinx 1-cycle (`FSGNJ*`, `FMIN`/`FMAX`, `FEQ`/`FLT`/`FLE`) | **1** | Combinational `single_res` in `S_IDLE` |
| Zfinx 2-cycle (`FADD.S`, `FSUB.S`, `FCVT.*`) | **2** | `S_IDLE → S_A` |
| Zfinx 5-cycle (`FMUL.S`, `FPU_HW_MUL`) | **5** | `S_IDLE → S_M1 → S_M2 → S_A → S_B` (3-cycle 24×8 Horner) |
| `COLL_CORE_ID` | **1** | Local; bypasses barrier |
| Integer collectives, `COLL_FMAX`, `COLL_FMIN` | **2** (+ barrier wait) | Stage-1 pre-flipped compare + Stage-2 shared ALU |
| `COLL_FADD` | **8** (+ barrier wait) | Stage 1 + 3× 2-cycle `u_coll_fpu` + `FP_DONE` |
| SDRAM `LW`/`SW` (uncontended open-row hit) | **~6–8** | `S_IDLE → S_MEM` + 1:2 bridge + `sdram_ctrl` + `S_RESP` |
| NET MMIO `LW`/`SW` (`0xF000_0000+`) | **~5** | `S_IDLE → S_MEM` + 1:2 NET bridge + 1-`clk` `net_ni` + `S_RESP` |

### The Two-Clock Rule (`chip_core.sv`)

| Domain | Clock | Modules | Reset |
|---|---|---|---|
| **2×** | `clk` (40 MHz) | `sdram_ctrl`, `host_spi_slave` (clk side), `mailbox`, `net_spi_slave` (clk side), `net_ni`, TDM scratchpad SRAMs | `rst_n_sdram` (external `rst_n` only — survives HALT) |
| **SPI** | `mb_sclk`, `spi_s_sclk` | `host_spi_slave` & `net_spi_slave` Mode-0 shift registers (2-FF toggle CDC to `clk`) | `rst_n_sdram` (async reset; sync frame-epoch toggle) |
| **1×** | `clk_cpu` (20 MHz, ICG `icgtp_4` gated by `clk_div_en`) | `datapath` (4 cores, `icache`, `collective`, arbiters) | `rst_n_datapath = rst_n_q1 & mb_core_rst_n` (held low until host sends `CMD_RUN`) |

**Crossing 1× → 2×:** `chip_core` registers 1× requests (`dp_mem_valid` → `req_valid_2x`, `dp_net_req_valid` → `net_req_valid_2x`) on `clk`.
**Crossing 2× → 1×:** Responses stage *only* on the midpoint edge (`clk_div_en == 0`) into `ready_mid_q`/`dout_mid_q` (and `net_ready_mid_q`/`net_rdata_mid_q`) so they never change on an active `clk_cpu` edge (zero ICG hold-skew hazard), then latch into `dp_ready_1x`/`dp_dout_1x` on `clk_cpu`.

---

## 4. Where Every Memory Access Goes

| Instruction | Condition | Destination | Latency | Backing Hardware |
|---|---|---|---|---|
| `LWS`/`SWS` (etc.) | `OP_LOAD_S` (`0x0B`) / `OP_STORE_S` (`0x2B`) | **Private Scratchpad** (1 KB / core) | Store: 1 cyc · Load: 3 cyc (`clk_cpu`) | 2× TDM 512×32 SRAM (`scratchpad.sv`) |
| `LW`/`SW` (etc.) | `OP_LOAD`/`OP_STORE` and `addr[31:28] == 4'hF` | **Network MMIO + GPIO** (`net_ni`) | Fixed bridge + NI latency | `net_ni.sv` (`0x00..0x18` word offsets) |
| `LW`/`SW` (etc.) | `OP_LOAD`/`OP_STORE` and `addr[31:28] != 4'hF` | **Private SDRAM Bank** | Variable (SDRAM + arbiter) | `sdram_ctrl.sv`, bank = `core_id[1:0]` |
| Instruction fetch | `imem_addr[25:0]` | **Shared I$ → SDRAM Bank 0** | Hit: 1 CPI · Miss: 4-word `burst4` | `icache.sv` → arbiter port 4, bank = `2'b00` |

**SDRAM 28-bit address layout** (`sdram_ctrl.sv` + `datapath.sv`):
- Core `c` presents 26-bit `lsu_sdram_addr[c][25:0]`; the arbiter inserts its bank bits: `{local[25:21], c[1:0], local[20:0]}`.
- I$ refill inserts fixed code bank `2'b00`: `{ic_ram_addr[25:21], 2'b00, ic_ram_addr[20:0]}`.
- Inside `sdram_ctrl`: `chip = addr[27:25]`, `row = {addr[24:23], addr[20:10]}`, `bank = addr[22:21]`, `col = {addr[9:2], 1'b0}`.

---

## 5. Five End-to-End Traces (with Waveform Checkpoints)

### Trace 1: Boot & Program Load (Host → SDRAM → Cores Start)

```
Host SPI pins (input_in[2:0], bidir[46])
  → g_hostif.u_host_spi_slave : Mode-0 48-bit frames (8b cmd + 8b dummy + 32b data)
                                s_cmd_req / s_done_req 2-FF toggle CDC → byte8_i / frame_done_i
  → g_hostif.u_mailbox        : cores held in reset (mb_core_rst_n = 0)
      • CMD_WRITE + DATA frames → pushes {arg0_byte, rx_data} into 8-deep fifo_q → drives mb_sd_*
      • chip_core mux (mb_busy=1) routes mailbox directly to u_sdram_ctrl (no datapath conflict)
      • CMD_READ prefetches word k+1 at byte8_i (overlapping SDRAM read with 40 sclk cycles)
  → Host sends CMD_RUN (ARG0 = entry word addr 0)
      • mailbox latches mb_entry_pc = 0 and raises mb_core_rst_n = 1
  → chip_core releases rst_n_datapath → datapath syncs rst_n_1x → core_rst_n (exact same clk_cpu edge)
  → All 4 fetch units exit reset at imem_addr_r = 0 with cohort_mask_q = 16'hFFFF
```

> **Verify in `tb/walkthrough.vcd` (`214.91 – 357.59 µs`):**
> Add `dut.g_hostif.u_mailbox.state`, `dut.mb_busy`, `dut.mb_core_rst_n`, `dut.rst_n_datapath`.
> 1. At **`214.91 µs`**, `u_mailbox.state` enters `1` (`S_W_WAIT`) and streams all 88 words of `tb/walkthrough.s` into SDRAM Bank 0 until `340.31 µs`.
> 2. At **`346.01 µs`** and **`352.51 µs`**, `u_mailbox.state` steps `2 → 3 → 0` (`CMD_READ`) to verify `prog[0]` (`0x020000DB`) and `prog[87]` (`0x00000013`).
> 3. At **`357.59 µs`**, `mb_core_rst_n` rises `0 → 1`, releasing `rst_n_datapath` on the next `clk` edge.

---

### Trace 2: Instruction Fetch, I$ Miss, and Broadcast to 4 Cores

```
4× fetch (imem_addr[0..3] == 0x000)
  → datapath broadcast arbiter:
      • leader_q (starts at 0) drives ic_addr = imem_addr[leader_q][25:0] into u_icache
      • addr_match_q[c] <= (imem_addr[c][25:0] == ic_addr) for every core c
      • leader_holding freezes leader_q while !ic_ready || ic_ram_valid (preserves p0_cont)
  → u_icache misses (cold tag):
      • ic_ready = 0; state -> S_MREQ; ic_ram_valid asserts with line-aligned ic_ram_addr = 0x000
  → datapath 5-port SDRAM arbiter (port 4 = IMiss):
      • grants port 4 with sdram_burst4_q = 1, bank = 2'b00
      • streams 4 beats (spaced 2 clk apart in sdram_ctrl) across midpoint 1:2 bridge into u_icache SRAM
  → Next cycle: u_icache certifies word 0 (ic_ready = 1, ic_dout = 0x020000DB)
  → Broadcast: imem_ready[c] = ic_ready && !cores_halted[c] && addr_match_q[c]
      • ALL 4 cores latch inst_r (and 4x replicated rs1/rs2 FFs) simultaneously and stream 0x004..0x010 at 1 CPI!
```

> **Verify in `tb/walkthrough.vcd` (`357.59 – 360.29 µs`):**
> Add `u_datapath.leader_q`, `ic_addr`, `ic_ready`, `ic_ram_valid`, `gen_core[0].u_fetch.pc`, `gen_core[0].u_fetch.aligned_r`.
> 1. Between **`357.6 – 358.4 µs`**, watch `ic_ram_valid=1` refill the first 4-word line (`0x000..0x00C`) from SDRAM Bank 0.
> 2. At **`358.49 – 358.69 µs`**, `pc` advances `0x004 → 0x008 → 0x00C → 0x010` on consecutive 50 ns `clk_cpu` edges (**1 CPI** across all 4 cores!).
> 3. At **`358.69 µs`** (`jal x4, sub_fn` at `0x010`), `aligned_r` drops for the 2-cycle redirect and `pc` lands on `sub_fn` (`0x01C`, `359.34 µs`), then returns via `jalr` (`0x020`) to `0x014` (`360.14 µs`).

---

### Trace 3: Executing a Load/Store — All 3 Memory Paths

On the cycle `fetch` presents a valid instruction (`inst_vld[c] == 1`):
1. `datapath` gates execution once per instruction via `inst_vld_exec[c] = inst_vld[c] && !lane_done_q[c] && !cores_halted[c]`.
2. `backend` decodes (`decode`), reads `register_file`, computes `lsu_addr = alu_result`, and passes `lsu_wdata = rd2`.
3. `ctlpath` asserts `lsu_req_valid = inst_vld_exec & is_mem` (intentionally unqualified by `~lsu_resp_valid` to stay loop-free) and holds `stall = 1` until `lsu_resp_valid` returns.

From `u_lsu`, the transaction branches into one of three paths:
- **Path A — Scratchpad (`LWS`/`SWS`/`SBS`/`LBUS`):**
  - *Store:* `lsu` asserts `sp_store_1cyc` and `resp_valid = 1` **in `S_IDLE`** (1-cycle retire). `scratchpad` captures `addr0_q/1_q` on `clk_cpu` and TDM-steers Even core (`clk_div_en=1`) and Odd core (`clk_div_en=0`) onto one 2× 512×32 SRAM (`we_d` guards hold regs against write-cycle `XX`).
  - *Load:* `lsu` steps `S_IDLE (0) → S_SPWAIT (3) → S_RESP (2) → S_IDLE (0)` (3 `clk_cpu` cycles; 0-gap `SWS → LWS` hazard-free).
- **Path B — SDRAM (`LW`/`SW`, `addr[31:28] != 4'hF`):**
  - `lsu` enters `S_MEM (1)` with `lsu_sdram_is_net = 0`. The 5-port arbiter maps Core `c` onto Bank `c[1:0]` and crosses the midpoint 1:2 bridge into `u_sdram_ctrl`.
- **Path C — Off-Chip Network (`LW`/`SW`, `addr[31:28] == 4'hF`):**
  - `lsu` enters `S_MEM (1)` with `op_is_net = 1`, diverting to the dedicated NET round-robin arbiter and midpoint 1:2 NET bridge into `g_hostif.u_net_ni`.

> **Verify all 3 paths in `tb/walkthrough.vcd`:**
> - **Path A (SMEM, `362.14 – 363.59 µs`):** Watch `gen_core[0].u_lsu.sp_store_1cyc` pulse at **`362.19 µs`** (`sws`) and **`363.19 µs`** (`sbs`), immediately followed by `u_lsu.state` stepping `0 → 3 → 2 → 0` for the 0-gap back-to-back `lws` (`362.34–362.44 µs`) and `lbus` (`363.34–363.44 µs`). Check `g_vcd_core[0..3].g_vcd_reg[8].x` = `0x00A0_1010..0x00A3_1313`.
> - **Path B (SDRAM, `370.04 – 382.09 µs`):** Watch `u_datapath.arb_grant_q` serve Cores 0..3 into Banks 0..3 (`u_sdram_ctrl.state`: row-1 miss `ACTIVATE`+`WRITE` at `370.04 µs`, row-1 hits at `372.09–376.99 µs`, row-4 `PRECHARGE`+`ACTIVATE` at `379.84 µs`).
> - **Path C (NET MMIO, `382.14 – 409.00 µs`):** Watch `u_datapath.net_req_valid` serve `NET_ID` reads (`382.14 µs`), Core 0's 4 `NET_TX_DATA` writes (`384.59–390.84 µs` → `u_net_ni.tx_pick_v=1` at **`391.39 µs`**), `u_mport.cmd_read` (`394.11 µs`) + `cmd_write` (`403.00 µs`), and Core 3's `NET_RX_DATA` pops (`408.64 µs` → `x30 = 0xCAFE_3333`).

---

### Trace 4: Cohort Lockstep & Fast Collectives (`OP_COLL`)

- **Cohorts (`datapath.sv`, 20 FFs):** `cohort_mask_q[c]` lists cores locked to core `c`'s PC. When a core finishes early (`lane_complete_now = 1`), it sets `lane_done_q[c] = 1` (dropping `inst_vld_exec[c] = 0` so side effects never replay) and holds `fetch_stall` until all mates finish. Divergent branches split `cohort_mask_q`; converging PCs merge it back via `pair_match` / `fall_join`.
- **Collectives (`collective.sv`, `OP_COLL = 7'h5B`):** Collectives bypass cohort wait (avoiding cross-cohort deadlock). When every core in `coll_eff_mask` arrives, `u_collective` runs a 2-cycle pre-flipped compare/ALU op or 8-cycle deterministic `(d0+d1)+(d2+d3)` FPU tree (`coll.fadd`) and pulses `coll_ready` to release the group together.

> **Verify in `tb/walkthrough.vcd`:**
> Add `u_datapath.cohort_mask_q` (hex), `u_datapath.lane_done_q`, and `u_datapath.u_collective.coll_ready`.
> 1. **Cohort split (`360.59 – 362.14 µs`):** Watch `cohort_mask_q` step `0xFFFF` → **`0xEEE1`** (`360.59 µs`, Core 0 exits `div_loop`) → **`0xCC21`** (`361.54 µs`, Core 1 exits) → **`0x8421`** (`361.84 µs`, all 4 solo).
> 2. **Barrier reconvergence (`362.09 µs`):** `u_collective.coll_ready` pulses `4'b1111`; one cycle later (`362.14 µs`), `cohort_mask_q` snaps back to **`0xFFFF`**.
> 3. **Reductions (`366.59`, `367.54`, `369.99 µs`):** `coll_ready = 4'b1111` completes `coll.add` (`x21 = 6`), `coll.shuffle` (`x23 = 0x1111/1212/1313/1010`), and `coll.fadd` (`x26 = 0x4000_0000` = `2.0f`).

---

### Trace 5: `FENCE.I`, HALT, Quiescence, and Host Readback

```
Core executes FENCE.I → u_icache.flush = 1 (clears valid0[63:0], aborts any in-flight fill via fill_aborted_q)
Core executes HALT (0x0000_007B, OP_HALT)
  → datapath sets cores_halted[c] = 1 (gates imem_ready, strips core c from live peer cohorts)
  → Once cores_halted == 4'b1111 AND all arbiters/LSUs/I$ idle:
      • datapath registers quiescent (1×) → chip_core captures dp_done_2x (2×)
  → chip_core waits for bridges_idle → latches net_cleanup_q <= 1 (persists across CMD_HALT until next CMD_RUN)
  → u_net_ni purges RX/partial TX, drains queued OP_READ → cleanup_done_q = 1 → net_quiescent = 1
  → mailbox STATUS.DONE = 1 → Host sends CMD_HALT (mb_core_rst_n = 0) → Host CMD_READ pulls SDRAM results
```

> **Verify in `tb/walkthrough.vcd` (`390.94 – 422.89 µs`):**
> Add `u_icache.flush`, `u_datapath.cores_halted`, `u_datapath.quiescent`, `g_hostif.u_net_ni.cleanup_done_q`, `dut.mb_core_rst_n`, `g_hostif.u_mailbox.state`.
> 1. **Staggered `fence.i` + `halt`:** Cores 1 & 2 flush (`390.94 µs`) and halt (`cores_halted = 4'b0110` at **`391.69 µs`**); Core 0 flushes (`395.69 µs`) and halts (`4'b0111` at **`396.54 µs`**); Core 3 finishes NET RX, flushes (`411.44 µs`), and halts (`4'b1111` at **`412.19 µs`**).
> 2. **Clean shutdown:** `quiescent` rises at **`412.24 µs`**, `u_net_ni.cleanup_done_q` rises at **`412.31 µs`** (`STATUS.DONE = 1`).
> 3. **Host handover:** Host sends `CMD_HALT` (`mb_core_rst_n → 0` at **`416.01 µs`**) and `CMD_READ` (`421.71 – 422.89 µs`) to read back `0x00A0_1010` from Bank 0 word `0x100`.

---

## 6. Next Steps

Keep `tb/walkthrough.vcd` open and jump to the **Waveform Tour** section at the bottom of any module doc in [README.md](README.md) to zoom into that block's internal FSMs, port tables, and edge cases.
