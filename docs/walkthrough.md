# Fornax — End-to-End Walkthrough (`docs/walkthrough.md`)

Read this before diving into individual module docs. It explains the whole chip by tracing **five concrete flows** across modules using exact RTL signal names from `src/`.

---

## 1. The Whole Chip in 30 Seconds

**Fornax** is a **4-core RV32I + Zfinx FP cluster** (`chip_top` → `chip_core` → `datapath`) that shares almost everything expensive:

- **1 shared instruction cache** (`icache`, 1 KB direct-mapped) feeding all 4 cores via a broadcast fetch arbiter + peer-mask cohort lockstep.
- **2 shared scratchpads** (`SMEM0` for Cores 0–1, `SMEM1` for Cores 2–3), each a single 512×32 SRAM macro time-division-multiplexed at 2× clock (256 words / 1 KB private per core).
- **1 SDRAM controller** (`sdram_ctrl`) behind a 5-port arbiter (4 core LSUs + 1 I$ refill port) and a host SPI `mailbox` mux.
- **1 collective interconnect** (`collective`) for cross-core barriers, reductions, and shuffles (`OP_COLL`).
- **1 network interface** (`net_ni`) for multi-chip messaging through an off-chip SPI switch.

### The Two-Clock Rule (`chip_core.sv`)

Everything splits into two synchronous clock domains derived from one external `clk`:

| Domain | Clock | Modules | Reset |
|---|---|---|---|
| **2×** | `clk` | `sdram_ctrl`, `host_spi_slave` (clk side), `mailbox`, `net_spi_slave` (clk side), `net_ni`, TDM scratchpad SRAMs | `rst_n_sdram` (external `rst_n` only — survives HALT) |
| **SPI** | `mb_sclk`, `spi_s_sclk` | `host_spi_slave` & `net_spi_slave` Mode-0 shift registers (2-FF toggle CDC to `clk`) | `rst_n_sdram` (async reset; sync frame-epoch toggle) |
| **1×** | `clk_cpu` (ICG `icgtp_4` gated by toggling `clk_div_en`) | `datapath` (4 cores, `icache`, `collective`, arbiters) | `rst_n_datapath = rst_n_q1 & mb_core_rst_n` (held low until host sends `CMD_RUN`) |

**Crossing 1× → 2×:** `chip_core` registers 1× requests (`dp_mem_valid` → `req_valid_2x`, `dp_net_req_valid` → `net_req_valid_2x`) on `clk`.
**Crossing 2× → 1×:** Responses stage *only* on the midpoint edge (`clk_div_en == 0`) into `ready_mid_q`/`dout_mid_q` (and `net_ready_mid_q`/`net_rdata_mid_q`) so they never change on an active `clk_cpu` edge (zero ICG hold-skew hazard), then latch into `dp_ready_1x`/`dp_dout_1x` on `clk_cpu`.

---

## 2. Where Every Memory Access Goes

A core has **three** disjoint data destinations, chosen by opcode and top address nibble:

| Instruction | Condition | Destination | Latency | Backing Hardware |
|---|---|---|---|---|
| `LWS`/`SWS` (etc.) | Custom opcode `OP_LOAD_S` (`0x0B`) / `OP_STORE_S` (`0x2B`) | **Private Scratchpad** (1 KB / core) | Store: 1 cyc · Load: 3 cyc (`clk_cpu`) | 2× TDM 512×32 SRAM (`scratchpad.sv`) |
| `LW`/`SW` (etc.) | `OP_LOAD`/`OP_STORE` and `addr[31:28] == 4'hF` | **Network MMIO** (`net_ni`) | Fixed bridge + NI latency | `net_ni.sv` (`0x00..0x18` word offsets) |
| `LW`/`SW` (etc.) | `OP_LOAD`/`OP_STORE` and `addr[31:28] != 4'hF` | **Private SDRAM Bank** | Variable (SDRAM + arbiter) | `sdram_ctrl.sv`, bank = `core_id[1:0]` |
| Instruction fetch | `imem_addr[25:0]` | **Shared I$ → SDRAM Bank 0** | Hit: 1 CPI · Miss: 4-word burst | `icache.sv` → arbiter port 4, bank = `2'b00` |

**SDRAM 28-bit address layout** (`sdram_ctrl.sv` + `datapath.sv`):
- Core `c` presents 26-bit `lsu_sdram_addr[c][25:0]`; the arbiter inserts its bank bits: `{local[25:21], c[1:0], local[20:0]}`.
- I$ refill inserts fixed code bank `2'b00`: `{ic_ram_addr[25:21], 2'b00, ic_ram_addr[20:0]}`.
- Inside `sdram_ctrl`: `chip = addr[27:25]`, `row = {addr[24:23], addr[20:10]}`, `bank = addr[22:21]`, `col = {addr[9:2], 1'b0}`.

---

## 3. Five End-to-End Traces

### Trace 1: Boot & Program Load (Host → SDRAM → Cores Start)

```
Host SPI pins (input_in[2:0], bidir[46])
  → host_spi_slave (sclk / 2× clk) : Mode-0 48-bit frames (8b cmd + 8b dummy + 32b data), toggle CDC → byte8_i / frame_done_i
  → mailbox   (2× clk)         : cores are held in reset (mb_core_rst_n = 0)
      • CMD_WRITE + DATA frames → queues words in 8-deep fifo_q → drives mb_sd_valid/addr/din
      • chip_core mux (mb_busy=1) routes mailbox directly to u_sdram_ctrl (no datapath conflict)
      • Host writes program into Bank 0 and initial per-core data into Banks 0..3
  → Host sends CMD_RUN (ARG0 = entry word addr)
      • mailbox latches mb_entry_pc = ARG0 << 2 and raises mb_core_rst_n = 1
  → chip_core releases rst_n_datapath → datapath syncs rst_n_1x → core_rst_n (same clk_cpu edge)
  → All 4 fetch units exit reset at imem_addr_r = entry_pc with cohort_mask_q[c] = 4'b1111
```

---

### Trace 2: Instruction Fetch, I$ Miss, and Broadcast to 4 Cores

```
4× fetch (imem_addr[0..3] == entry_pc)
  → datapath broadcast arbiter:
      • leader_q (starts at 0) drives ic_addr = imem_addr[leader_q][25:0] into u_icache
      • addr_match_q[c] <= (imem_addr[c][25:0] == ic_addr) for every core c
  → u_icache misses (cold tag):
      • ic_ready drops to 0; fetch rewinds/parks bus at `want`
      • ic_ram_valid asserts with line-aligned ic_ram_addr
  → datapath 5-port SDRAM arbiter (port 4 = IMiss):
      • grants port 4 with sdram_burst4_q = 1, bank = 2'b00
      • streams 4 beats (arb_burst_cnt 0..3) across the 1:2 bridge:
          dp_mem_valid → req_valid_2x → u_sdram_ctrl → ready_mid_q (clk_div_en==0) → dp_ready_1x
      • each beat asserts ic_ram_ready; icache writes the 4 words into its SRAM line
  → Next cycle: u_icache certifies word at ic_addr (ic_ready = 1, ic_dout = instruction)
  → Broadcast: imem_ready[c] = ic_ready && !cores_halted[c] && addr_match_q[c]
      • ALL 4 cores whose previous-cycle address matched latch inst_r simultaneously!
```

*Why this stays fast:* while cores stay at the same PC, `leader_q` rotates every 4 deliveries (`quantum_q == 3`), `ic_addr` never jumps, and all 4 cores sustain **1 instruction/core/cycle** off a single 1 KB I$.

---

### Trace 3: Executing a Load/Store — All 3 Memory Paths

On the cycle `fetch` presents a valid instruction (`inst_vld[c] == 1`):
1. `datapath` gates execution once per instruction via `inst_vld_exec[c] = inst_vld[c] && !lane_done_q[c] && !cores_halted[c]`.
2. `backend` decodes (`decode`), reads `register_file` (`rd1`, `rd2`), computes effective address `lsu_addr = alu_result` (`rs1 + imm`), and passes `lsu_wdata = rd2`.
3. `ctlpath` asserts `lsu_req_valid = inst_vld_exec & is_mem` and holds `stall = 1` until `lsu_resp_valid` returns.

From `u_lsu`, the transaction branches into one of three paths:

- **Path A — Scratchpad (`is_scratchpad == 1`, `LWS`/`SWS`):**
  - *Store (`SWS`):* `lsu` asserts `sp_store_1cyc` and `resp_valid = 1` **in `S_IDLE`** (1-cycle retire). `scratchpad` latches `addr0_q`/`addr1_q` on `clk_cpu`, then `sp_clk_div_en` steers Even core (`addr0_q`, `clk_div_en=1`) and Odd core (`addr1_q`, `clk_div_en=0`) onto the single 2×-clocked 512×32 SRAM (`{1'b0, sp_addr}` vs `{1'b1, sp_addr}`).
  - *Load (`LWS`):* `lsu` steps `S_IDLE → S_SPWAIT → S_RESP` (3 `clk_cpu` cycles) while the request crosses the input pipeline register, runs in its 2× TDM slot, and lands in `rdata0_hold`/`rdata1_hold`. In `S_RESP`, `lsu` byte/halfword-extracts `sp_rdata` and pulses `resp_valid`.

- **Path B — SDRAM (`is_scratchpad == 0`, `addr[31:28] != 4'hF`):**
  - `lsu` enters `S_MEM`, raising `lsu_sdram_valid[c]` with `lsu_sdram_is_net[c] = 0`.
  - `datapath` maps port `c` onto bank `c[1:0]`. The 5-port arbiter prioritizes LSU ports (`0..3`) over IMiss (`4`), with an escape counter (`ESC_THRESH = 64`) so IMiss cannot starve.
  - Request crosses the 1:2 bridge (`req_valid_2x` → `sdram_ctrl` → `ready_mid_q` → `dp_ready_1x`) and pulses `lsu_sdram_ready[c]`.
  - `lsu` captures `rdata_q <= sdram_dout`, transitions to `S_RESP` (`resp_valid = 1`), `ctlpath` pulses `reg_wen` (`wb_sel = WB_SEL_MEM`), and drops `stall`.

- **Path C — Off-Chip Network (`is_scratchpad == 0`, `addr[31:28] == 4'hF`):**
  - `lsu` enters `S_MEM` with `op_is_net = 1`; `is_net[c]` diverts it **away from SDRAM** into the dedicated NET round-robin arbiter (`net_req_valid`, `net_req_core = net_g`, `net_req_addr = addr[4:2]`).
  - Request crosses the 1:2 NET bridge (`net_req_valid_2x` → `u_net_ni` → `net_ready_mid_q` → `net_ready_1x`).
  - Inside `net_ni`, `0x08` (`NET_TX_DATA`) pushes words into core `core_id`'s TX buffer (`2 + LEN` words queue it for the external SPI switch to `READ`), `0x0C` (`NET_RX_DATA`) pops from its RX queue, `0x04` reads `NET_STATUS`, and `0x00` reads `NET_ID`.
  - `net_resp` pulses `lsu_sdram_ready[c]` → `S_RESP` → writeback.

*Note on non-memory ops:* ALU, branch, jump, and single-cycle FP ops (`FSGNJ`/`FMIN`/`FCMP`) retire in **1 cycle** with no forwarding muxes needed (decode + execute + writeback all happen in one backend stage). Multi-cycle FP ops (`FADD`/`FMUL`/`FCVT`) simply hold `fpu_busy` → `ctlpath.stall = 1` until `fpu_done`.

---

### Trace 4: Cohort Lockstep & Fast Collectives (`OP_COLL`)

Because 4 cores share 1 I$, letting cores drift apart on asymmetric stalls (e.g., Core 0 hits an open SDRAM row, Core 1 misses) would thrash the fetch arbiter.

- **Cohorts (`datapath.sv`, 20 FFs):** `cohort_mask_q[c]` lists cores locked to core `c`'s PC. When Core 0 finishes its instruction (`lane_complete_now[0] = 1`) while cohort mate Core 1 is still stalled, Core 0 sets `lane_done_q[0] = 1` (suppressing `inst_vld_exec[0]` so its instruction does not re-execute) and holds `fetch_stall[0] = 1`. Once all mates in `cohort_mask_q` finish, `cohort_release` fires and they advance together. If mates branch to different PCs, `next_mask` splits them into separate cohorts; if separate cohorts land on the same PC in compatible fetch phase, `pair_match` merges them back.
- **Collectives (`collective.sv`, `OP_COLL = 7'h5B`):** Collectives *bypass* cohort wait (avoiding deadlock across cohorts). Each core presents `coll_op`, `coll_data = rd1`, and `coll_meta = rd2[5:0]` (`[3:0]` = participating mask, `0` = all 4). When every core in `coll_eff_mask` arrives, `collective` runs a 2-cycle shared reduction (or sequential FPU tree for `COLL_FADD`), drives `coll_rdata`, and pulses `coll_ready` to release the group — which then naturally re-merges into one cohort on `pc + 4`.

---

### Trace 5: HALT, Quiescence, and Host Readback

```
Core executes HALT (0x0000_007B, OP_HALT)
  → datapath sets halted_q[c] = 1:
      • gates imem_ready[c] = 0 (fetch bus freezes, no new I$ misses)
      • strips core c from every live peer's cohort_mask_q (live cores never stall on halted cores)
  → Once all 4 cores halt AND arb_busy==0, net_busy==0, ic_ram_valid==0, lsu_sdram_valid==0:
      • datapath asserts quiescent (1×) → chip_core captures dp_done_2x (2×)
  → chip_core waits for bridges_idle (both 1:2 bridges empty) → sets net_cleanup_q = 1
  → u_net_ni drains in-flight packets and asserts net_quiescent
  → cluster_done = start_cleanup && net_quiescent → feeds mailbox STATUS.DONE
  → Host polls STATUS via SPI, sees DONE=1, sends CMD_HALT (drops mb_core_rst_n=0),
    then issues CMD_READ frames to pull results out of SDRAM Banks 0..3.
```

---

## 4. Watch It Live in GTKWave (Fastest Way to Cement It)

Run the full-chip RTL testbench with VCD dumping enabled (it automatically skips the 200 µs SDRAM init wait):

```bash
make e2e PLUSARGS="+VCD=tb/e2e.vcd"
gtkwave tb/e2e.vcd
```

Add these ~15 signals (grouped by trace) and step through one run — everything above maps 1:1 to what you'll see:

1. **Clocks & Boot (`dut` = `chip_core`):** `clk`, `clk_div_en`, `clk_cpu`, `mb_core_rst_n`, `rst_n_datapath`, `mb_busy`
2. **Fetch & Cohorts (`dut.u_datapath`):** `leader_q`, `ic_addr`, `ic_ready`, `ic_ram_valid`, `gen_core[0].u_fetch.pc`, `gen_core[0].u_fetch.inst`, `cohort_mask_q`, `lane_done_q`
3. **Memory & Arbiters (`dut.u_datapath` + `dut`):** `arb_busy`, `arb_grant_q`, `sdram_valid`, `dp_mem_ready`, `net_busy`, `net_req_valid`, `quiescent` (per-core regs `x1..x31` are also exposed under `g_vcd_core[0..3].g_vcd_reg[1..31].x`)

Once this clicks, jump into the module docs in [README.md](README.md) only for the specific block you're modifying.
