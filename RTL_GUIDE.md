# Verilog Source Guide (`src/`)

A module-by-module walkthrough of the 4-core RV32I+Zfinx cluster ASIC in `src/`. Each section focuses on the problem the hardware solves, its timing contract, and the exact SystemVerilog snippets that implement it.

---

## 1. Big Picture & File Map

The chip is a **4-core RV32I + Zfinx FP cluster** with:
- **1 shared instruction cache** (`icache.sv`) served by a broadcast fetch arbiter + peer-mask cohort lockstep (`datapath.sv`)
- **2 shared 2x-clocked TDM scratchpads** (`scratchpad.sv`) giving each core a private 1 KB fast local memory
- **1 fast collective interconnect** (`collective.sv`) for single-instruction barriers, reductions, shuffles, and FP sums across the 4 cores
- **1 external 16-bit SDRAM controller** (`sdram_ctrl.sv`) supporting up to 8 chips × 4 banks (256 MB)
- **1 host SPI mailbox** (`spi_slave.sv`, `mailbox.sv`) for loading programs, reading/writing SDRAM, and controlling `RUN`/`HALT`
- **1 off-chip switch network interface** (`net_ni.sv`) exposed to cores as an MMIO window at `0xF000_0000`

```
                          ┌───────────────────────────────────────────┐
                          │               chip_top.sv                 │
                          │  Padring (power/clk/rst/input/bidir)      │
                          │  + wafer.space tapeout ID/logo cells      │
                          └─────────────────────┬─────────────────────┘
                                                │
                          ┌─────────────────────▼─────────────────────┐
                          │               chip_core.sv                │
                          │                                           │
                          │  clk (2x) ──► ICG ──► clk_cpu (1x)        │
                          │                                           │
   Host SPI pads ────────►│ spi_slave ─► mailbox ───┐                 │
   (50,51,in[0:1])        │   (2x clk)              │ SDRAM mux       │
                          │                         ▼                 │
   SDRAM pads ◄──────────►│  sdram_ctrl (2x) ◄── 1:2 bridge ◄──┐      │
   (0..42)                │                                    │      │
                          │                               ┌────┴────┐ │
   Switch SPI pads ◄─────►│  net_ni (sclk/2x) ◄─ 1:2 br ◄─┤ datapath│ │
   (43..46)               │                               │  (1x)   │ │
                          └───────────────────────────────┴─────────┴─┘
                                                               │
         ┌──────────────────────┬───────────────────────┬──────┴───────────────┐
         ▼                      ▼                       ▼                      ▼
   4x Compute Cores        Shared I$ +             2x TDM Scratchpads     Collective
   fetch + backend         Broadcast Arbiter       SMEM0 (C0,C1)          Interconnect
   + ctlpath + lsu         + Cohort Lockstep       SMEM1 (C2,C3)          (int + FP)
   (alu, fpu, rf, dec)     (icache + sram)         (512x32 @ 2x clk)
```

### Complete `src/` Inventory (27 files)

| File | Clock Domain | Role | Section |
|---|---|---|---|
| `generated_defines.svh` | — | Auto-generated build macros (`SLOT_1X0P5`, SRAM lib) | §2 |
| `slot_defines.svh` | — | Pad counts per wafer.space slot size | §2 |
| `core_defines.svh` | — | RV32I + custom opcodes, ALU/FP/COLL encodings, feature flags | §2 |
| `chip_top.sv` | — | Padring instantiation, foundry/OCD macro aliases, tapeout markers | §2 |
| `chip_core.sv` | `clk` (2x) & `clk_cpu` (1x) | Clock gating, reset tree, 1:2 bridges, pad muxing, quiescence | §3 |
| `datapath.sv` | `clk_cpu` (1x) + `clk_2x` | 4 cores, I$ arbiter, cohort lockstep, 5-port SDRAM & NET arbiters | §4 |
| `fetch.sv` | `clk_cpu` | Skew-1 instruction fetch unit with rewind/park | §5 |
| `icache.sv` | `clk_cpu` (or 2x TDM) | Direct-mapped I$, skew-1 certification, 4-word line refill | §5 |
| `cache_sram_I.sv` | SRAM clk | Packs `{pad, tag, data}` into byte-wide `sram256_sp` tiles | §5 |
| `decode.sv` | comb | Instruction decoder (RV32I + scratchpad + FP + COLL + HALT) | §6 |
| `extend.sv` | comb | I/S/B/J/U immediate sign-extender | §6 |
| `register_file.sv` | `clk_cpu` | 31×32 integer register file (`x0` hardwired 0) | §6 |
| `alu.sv` | comb | 32-bit RV32I ALU | §6 |
| `backend.sv` | `clk_cpu` | Wires decode, regfile, ALU, FPU, branch comparator, WB mux | §6 |
| `ctlpath.sv` | comb | Stall, branch redirect, I$ flush, writeback & LSU control | §6 |
| `fpu.sv` | `clk_cpu` | Zfinx binary32 FPU (1/2/5-cycle FSM, RNE, FTZ) | §7 |
| `lsu.sv` | `clk_cpu` | Load/store FSM: 1-cyc SP store, 3-cyc SP load, SDRAM/NET routing | §8 |
| `scratchpad.sv` | `clk_cpu` + `clk_2x` | 2x-clocked TDM dual-port wrapper over single-port SRAM | §8 |
| `sram256_sp.sv` | SRAM clk | Multi-bank/multi-byte tiling over `sram256x8m8wm1_wrapper` | §8 |
| `sram512_sp.sv` | SRAM clk | Multi-bank/multi-byte tiling over `sram512x8m8wm1_wrapper` | §8 |
| `sram256x8m8wm1_wrapper.sv` | SRAM clk | GF180 256×8 hard SRAM macro vs behavioral sim model | §8 |
| `sram512x8m8wm1_wrapper.sv` | SRAM clk | GF180 512×8 hard SRAM macro vs behavioral sim model | §8 |
| `collective.sv` | `clk_cpu` | 4-core barrier + int/FP reductions + shuffle/scatter | §9 |
| `sdram_ctrl.sv` | `clk` (2x) | 16-bit SDR SDRAM controller, 32 open-row trackers, `burst4` | §10 |
| `spi_slave.sv` | `clk` (2x) | Mode-0 40-bit async-input SPI slave (3-FF sync) | §11 |
| `mailbox.sv` | `clk` (2x) | Host register/command FSM, 8-word write FIFO, RUN/HALT | §11 |
| `net_ni.sv` | `spi_s_sclk` & `clk` (2x) | Per-core TX/RX buffers + SPI switch link engine + CRC-16 | §12 |

---

## 2. Chip Boundary, Pads & Build Defines

**Files:** `generated_defines.svh`, `slot_defines.svh`, `core_defines.svh`, `chip_top.sv`

### Build & Slot Configuration

The Makefile generates `generated_defines.svh` (e.g., `` `define SLOT_1X0P5 `` and `` `define SRAM_gf180mcu_ocd_ip_sram ``). `slot_defines.svh` turns that slot macro into exact pad counts. For `SLOT_1X0P5`:
- `NUM_INPUT_PADS = 2`, `NUM_BIDIR_PADS = 52`, `NUM_ANALOG_PADS = 0`
- 7 DVDD / 7 DVSS (I/O) and 1 VDD / 1 VSS (core)

`chip_top.sv` wraps `chip_core` in the GF180MCU padring. It aliases foundry (`gf180mcu_fd_io`) vs community (`gf180mcu_ocd_io`) pad cell names via `` `gf180mcu_xxx_io__* `` macros, instantiates:
- Power/ground pads (`dvdd_pads`, `dvss_pads`, `vdd_pads`, `vss_pads`)
- `clk_pad` (Schmitt trigger `in_s`) and `rst_n_pad` (CMOS `in_c`)
- `NUM_INPUT_PADS` CMOS inputs and `NUM_BIDIR_PADS` tri-state bidirs (`bi_24t`)
- Required wafer.space tapeout cells (`qrcode_id`, `shuttle_id`, `project_id`, `marker`, `wafer_space_logo`) marked `(* keep *)`.

### ISA & Feature Flags (`core_defines.svh`)

Beyond standard RV32I, `core_defines.svh` defines five extensions encoded in RISC-V custom/FP opcode spaces:

```systemverilog
`define OP_LOAD_S   7'h0B  // custom-0: scratchpad loads  (LBS/LHS/LWS/LBUS/LHUS)
`define OP_STORE_S  7'h2B  // custom-1: scratchpad stores (SBS/SHS/SWS)
`define OP_COLL     7'h5B  // custom-2: 4-core collectives
`define OP_FP       7'h53  // Zfinx single-precision FP (uses integer x0-x31)
`define OP_HALT     7'h7B  // custom-3: exact word 0x0000007B halts the core
```

Two compile-time policy macros toggle large hardware blocks:
- `` `define FPU_HW_MUL `` — enables the 5-cycle chunked multiplier inside each core's FPU (`FPU_ENABLE_MUL = 1`). Undefining it makes `FMUL.S` decode as a no-op and saves ~50k µm²/core.
- `` `define NET_RING_EN `` — instantiates `net_ni.sv`. Undefining it stubs NET MMIO accesses to return `0` immediately and reports instant quiescence.

---

## 3. SoC Shell, Clocking & 1:2 Bridges (`chip_core.sv`)

### 3.1 Two-Domain Clocking (`clk` @ 2x → `clk_cpu` @ 1x)

External `clk` runs at 2× the CPU clock (e.g., 40 MHz SDRAM/host/NI → 20 MHz CPU). Rather than using a flip-flop divider (which creates a derived clock with bad skew), `chip_core.sv` toggles `clk_div_en` every `clk` edge and feeds it into a foundry Integrated Clock Gate (`icgtp_4` in synthesis, a negative-level latch + AND in sim):

```systemverilog
always_ff @(posedge clk) begin
  rst_n_q1       <= rst_n;
  rst_n_datapath <= rst_n_q1 & mb_core_rst_n;
  rst_n_sdram    <= rst_n_q1;
  if (!rst_n_datapath) clk_div_en <= 1'b1;
  else                 clk_div_en <= ~clk_div_en;
end
```

```
clk        : _|¯|_|¯|_|¯|_|¯|_|¯|_
clk_div_en : ¯¯¯|___|¯¯¯|___|¯¯¯|_
clk_cpu    : _|¯|_____|¯|_____|¯|_   (active edge only when clk_div_en == 1)
```

Notice the **two reset domains**:
- `rst_n_sdram` — driven only by external `rst_n`. Resets `sdram_ctrl`, `spi_slave`, `mailbox`, and `net_ni`.
- `rst_n_datapath` — `rst_n_q1 & mb_core_rst_n`. Held low at power-on until the host issues mailbox `RUN`; re-asserted by `HALT`. Because the mailbox uses `rst_n_sdram`, halting the cores never cuts off the host.

### 3.2 The Midpoint-Only 1:2 Clock-Ratio Bridge

**The problem:** `datapath` runs on `clk_cpu` (1×) while `sdram_ctrl` and `net_ni` run on `clk` (2×). Because `clk_cpu` passes through an ICG cell, its rising edge lags `clk` by clock-tree insertion delay. If a 2× register changed on the same `clk` edge that triggers `clk_cpu`, the 1× receiver could see a **hold violation**.

**The fix:** Output staging registers (`ready_mid_q`, `dout_mid_q`) are updated **only on the midpoint edge** (`clk_div_en == 0`), half a `clk_cpu` period away from the active `clk_cpu` rising edge (`clk_div_en == 1`):

```systemverilog
if (!clk_div_en) begin
  // Midpoint edge: safe to launch into clk_cpu domain
  if (ctrl_mem_ready && !mb_busy) begin
    req_done_2x <= 1'b1;
    ready_mid_q <= 1'b1;
    dout_mid_q  <= ctrl_mem_dout;
    ready_hold  <= 1'b0;
  end else begin
    ready_mid_q <= ready_hold;
    dout_mid_q  <= dout_hold;
    ready_hold  <= 1'b0;
  end
end else if (ctrl_mem_ready && !mb_busy) begin
  // Active clk_cpu edge: park response in *_hold until the midpoint edge
  req_done_2x <= 1'b1;
  ready_hold  <= 1'b1;
  dout_hold   <= ctrl_mem_dout;
end
```

`req_done_2x` guarantees each 1× request is presented to `sdram_ctrl` only once (`mux_valid = req_valid_2x && !req_done_2x`), and `!mb_busy` ensures the datapath never grabs a `ctrl_mem_ready` meant for the host mailbox. The exact same bridge pattern is repeated for the NET core port (`net_ready_mid_q` / `net_rdata_mid_q`).

### 3.3 Quiescence & Completion Handshake

Before the host can issue `HALT` cleanly, every in-flight transaction must drain and stale post-halt network packets must not leak into the next run:

```systemverilog
wire bridges_idle  = !req_valid_2x && !req_done_2x && !ready_hold && !ready_mid_q &&
                     !net_req_valid_2x && !net_req_done_2x && !net_ready_hold && !net_ready_mid_q;
wire start_cleanup = mb_core_rst_n && dp_done_2x && bridges_idle;
wire cluster_done  = start_cleanup && net_quiescent;
```

1. All 4 cores execute `HALT` and drain their local LSU/I$/arbiter traffic → `datapath` asserts `quiescent` (`dp_done_2x`).
2. Both 1:2 bridges finish delivering final beats (`bridges_idle`) → `start_cleanup` latches `net_cleanup_q = 1`.
3. `net_ni` flushes stale RX queues, finishes any active TX stream, and asserts `net_quiescent`.
4. `cluster_done` feeds `mailbox.done_i` (`STATUS.DONE`), unlocking `CMD_HALT`.

### 3.4 Pad Map (`SPI_EN` = `NUM_BIDIR_PADS >= 52 && NUM_INPUT_PADS >= 2`)

| Pads | Function | Direction |
|---|---|---|
| `bidir[15:0]` | `sdram_dq[15:0]` | Bidir (`sdram_dq_oe`) |
| `bidir[28:16]` | `sdram_addr[12:0]` | Output |
| `bidir[30:29]` | `sdram_ba[1:0]` | Output |
| `bidir[32:31]` | `sdram_dqm[1:0]` | Output |
| `bidir[38:33]` | `csn`, `rasn`, `casn`, `wen`, `cke`, `clk` | Output |
| `bidir[39]` | `sdram_init_done` | Output |
| `bidir[42:40]` | `sdram_cs_id[2:0]` (8-chip select ID) | Output |
| `bidir[46:43]` | Switch NET SPI: `sclk`(46), `mosi`(45), `miso`(44), `cs_n`(43) | 44 bidir, others in w/ PU |
| `bidir[49:47]` | Spare inputs (pull-up enabled) | Input |
| `bidir[51:50]` | Host Mailbox SPI: `miso`(51), `cs_n`(50) | 51 bidir, 50 in w/ PU |
| `input[1:0]` | Host Mailbox SPI: `mosi`(1), `sclk`(0) | Input (pull-down) |

On smaller slots (`!SPI_EN`), `g_no_hostif` removes the mailbox and NI, ties `mb_core_rst_n = 1`, and lets cores free-run from `PC = 0`.

---

## 4. 4-Core Datapath Orchestration (`datapath.sv`)

`datapath.sv` instantiates 4 cores (`fetch` + `backend` + `ctlpath` + `lsu`), 2 shared scratchpads, 1 shared I$, 1 collective unit, and the arbiters tying them together.

### 4.1 The Shared I$ Broadcast Arbiter

#### 1. The problem it solves
There are 4 cores but only **one** instruction cache (plus one SDRAM refill port behind it). Each core drives its own `imem_addr[c]` every cycle. The arbiter must:
1. Pick one **leader** core whose `imem_addr` is driven into the I$ as `ic_addr`.
2. When the I$ certifies a word, broadcast it to **every** live core that requested that exact address — not just the leader.

#### 2. The I$ timing contract (skew-1)
`icache.sv` guarantees: `ic_ready` certifies `ic_dout` for the address that was on `cpu_addr_i` on the **previous** clock edge.

```
cycle N:   ic_addr = A               (SRAM read issued)
cycle N+1: ic_ready=1, ic_dout=mem[A] (certified answer for A)
```

If you naively rotated the leader every cycle across divergent cores, the word arriving in cycle N+1 would belong to the old leader while `ic_addr` is already pointing at a new core — breaking certification or wasting bandwidth.

#### 3. Address-match broadcast + skew-1 hold + 4-word quantum
Every cycle, every core compares its own `imem_addr` against `ic_addr` and latches the match bit before the clock edge:

```systemverilog
assign ic_addr = imem_addr[leader_q][CORE_MEM_W-1:0];

always_ff @(posedge clk) begin
  for (int ci = 0; ci < NUM_CORES; ci++) begin
    addr_match_q[ci] <= (imem_addr[ci][CORE_MEM_W-1:0] == ic_addr);
  end
  ...
end

// Broadcast response (cycle N+1)
assign imem_rdata[gi] = ic_dout;
assign imem_ready[gi] = ic_ready && !cores_halted[gi] && addr_match_q[gi];
```

Leader switching follows three rules:
- **Eligibility:** `fetch_req[ga] = !cores_halted[ga] && (!inst_vld[ga] || !fetch_stall[ga])`. Stalled cores are skipped so active cores aren't blocked.
- **Skew-1 hold rule:** `leader_holding = fetch_req[leader_q] && (!ic_ready || ic_ram_valid)`. Never switch leader mid-delivery or mid-SDRAM-refill.
- **4-delivery quantum:** Once the leader gets 4 certified words (`leader_served && quantum_q == 2'd3`), or stops requesting, round-robin rotates `leader_q <= next_leader` and `rr_ptr_q <= next_leader + 2'd1`.
  - When all 4 cores run the same PC (**converged**), rotating the leader keeps `ic_addr` unchanged → zero switch penalty, **1 inst/core/cycle** broadcast!
  - When cores run different code (**divergent**), the 4-word quantum amortizes the skew-1 switch bubble across 4 instructions.

---

### 4.2 Peer-Mask Cohort Lockstep

#### Why it exists
Suppose all 4 cores start converged at the same PC and hit a `LW` instruction. Because SDRAM requests are serialized through a 5-port arbiter, Core 0 gets its load back 15 cycles before Core 3. Without lockstep, Core 0 would run ahead, diverge its PC from Cores 1–3, and shatter I$ broadcast efficiency.

#### How it works (20 flip-flops total)
Each lane `c` holds:
- `cohort_mask_q[c*4 +: 4]` (4 bits, reset `4'b1111`): bitmask of peers currently lockstepped with lane `c`.
- `lane_done_q[c]` (1 bit): lane `c` already retired its current instruction and is waiting for its cohort mates.

```systemverilog
// Execute each instruction at most once even while holding fetch_stall
assign inst_vld_exec[c] = inst_vld[c] && !lane_done_q[c] && !cores_halted[c];

assign lane_complete_now[gc] = inst_vld_exec[gc] && !stall[gc];
assign lane_done_any[gc]     = lane_done_q[gc] || lane_complete_now[gc] || cores_halted[gc];

// Wait until every peer in cohort_mask_q is done (except collectives, which bypass)
assign cohort_release[gc] = (inst_vld_exec[gc] && is_coll[gc])
                            ? lane_complete_now[gc]
                            : ((cohort_mask_q[gc*NUM_CORES +: NUM_CORES] & lane_done_any)
                               == cohort_mask_q[gc*NUM_CORES +: NUM_CORES]);
assign fetch_stall[gc]    = !cohort_release[gc];
```

Key subtleties:
1. **Collective bypass:** A collective instruction's wait is *software-bounded* (e.g., waiting on a core in a different cohort). Holding cohort peers on a collective could deadlock, so collectives retire immediately on `coll_ready`, strip themselves from their old cohort's mask (`~releasing_any`), and rejoin naturally when peers reach the same PC.
2. **Dynamic split & rejoin:** Whenever lanes release (`releasing_live`), `pair_match` partitions them by `(eff_next_pc, eff_br_taken)`. If cores take different directions on a branch, they cleanly split into sub-cohorts. When separate cohorts arrive at the same PC on the same cycle (e.g., exiting a barrier) with compatible fetch phases, `cross_join` merges them back and forces a clean redirect (`fetch_br_taken = cohort_release && (eff_br_taken || cross_join)`) so their `fetch` stream states align identically.
3. **Halted lanes:** When a lane retires `HALT`, `halted_next` strips it from every peer's mask so live lanes never wait on a dead core.
4. **Sim-only invariants:** Under `` `ifndef USE_GF180_HARD_CELLS ``, assertions verify mask symmetry, zero halted members in live masks, and exact `(inst_vld, pc, imem_addr)` equality across cohort mates every cycle.

---

### 4.3 5-Port SDRAM Arbiter

Ports `0..3` are `LSU[0..3]`; port `4` is the single shared I$ miss port (`ic_ram_valid`).

**Bank striping:** Each core's 26-bit local address is mapped into 28-bit physical SDRAM space so every core owns a private DRAM bank (`CORE_BANK = c[1:0]`), while code refills always target bank `0`:

```systemverilog
// LSU[c] -> private bank c[1:0]
assign port_addr[c] = {lsu_sdram_addr[c][25:21], CORE_BANK, lsu_sdram_addr[c][20:0]};
// IMiss (port 4) -> fixed code bank 0
assign port_addr[4] = {ic_ram_addr[25:21], 2'b00, ic_ram_addr[20:0]};
```

**Priority + Starvation Escape:**
- Normally, **LSU ports outrank IMiss** (`!is_ic = (idx != 3'd4)`), with round-robin (`rr_ptr`) breaking ties within a rank.
- Each waiting port increments an 8-bit counter `esc_wait[p]`. Once `esc_wait[p] >= 64` (`ESC_THRESH`), its rank bit upgrades to `{1'b1, !is_ic}`, guaranteeing continuous LSU traffic can never starve instruction refills.
- When port 4 wins, `sdram_burst4_q <= 1'b1` holds the grant across all 4 words (`arb_burst_cnt = 0..3`), auto-incrementing `sdram_addr_q[3:2]` as each `sdram_ready` pulse arrives.

### 4.4 NET MMIO Arbiter & Hardened TDM Phase FFs

- **NET window:** Any non-scratchpad LSU request with `addr[31:28] == 4'hF` sets `lsu_sdram_is_net[c]`. It is excluded from the SDRAM arbiter and routed to a simple 4-core round-robin arbiter driving `net_req_*` (`net_req_addr = lsu_sdram_addr[net_g][4:2]`, 3-bit word offset).
- **Hardened TDM phase FFs:** Each of the 2 shared scratchpads needs its own local copies of `clk_div_en` (`sp_clk_div_en`, `sp_hold_clk_div_en`). Under synthesis (`USE_GF180_HARD_CELLS`), `datapath.sv` instantiates explicit `gf180mcu_fd_sc_mcu7t5v0__dffq_4` cells so Yosys `opt_merge` cannot collapse them back into `chip_core.clk_div_en` and blow up fanout.

---

## 5. Instruction Fetch & Shared I$ (`fetch.sv`, `icache.sv`, `cache_sram_I.sv`)

### 5.1 Fetch Unit (`fetch.sv`)

`fetch.sv` converts the skew-1 `imem` bus into a clean `inst_vld` / `inst` / `pc` interface for decode. It keeps just two groups of registers:
- **Present slot (decode-facing):** `inst_r`, `pc_r`, `vld_r`
- **Stream registers (bus-facing):** `imem_addr_r` (leads `want` by 1 word during steady 1-CPI streaming) and `aligned_r` (1 bit: "will the word arriving next cycle be `want`?").

```systemverilog
assign can_accept    = !vld_r || !stall;
assign want          = vld_r ? (pc_r + 32'd4) : pc_r;
assign inst_latch_en = imem_ready && can_accept && aligned_r && !branch_taken;
assign want_next     = branch_taken  ? branch_target :
                       inst_latch_en ? (want + 32'd4) : want;

// Self-correcting alignment: compares own bus register to next wanted PC
always_ff @(posedge clk) begin
  ...
  aligned_r <= (imem_addr_r == want_next);
end
```

**Why `aligned_r` is so clean:** Because the skew-1 I$ guarantees next cycle's `imem_rdata` is `mem[imem_addr_r]`, whether that word is the one fetch needs is simply `(imem_addr_r == want_next)`. No pipeline counters to desync.

**Steady-state 1-CPI streaming:**
```
cycle N:   present=PC,   want=PC+4,  imem_addr_r=PC+8   (mem[PC+4] arrives & latches!)
cycle N+1: present=PC+4, want=PC+8,  imem_addr_r=PC+12  (mem[PC+8] arrives & latches!)
```

**Stall / Miss rewind:** If decode stalls (`vld_r && stall`) or `imem_ready` drops while `imem_addr_r != want`, `rewind` pulls `imem_addr_r` back to `want` so the exact needed word is parked on the bus ready for 0-cycle wakeup on un-stall (never fetching speculative lines past `want + 4`).

**Branch redirect:** `branch_taken` clears `vld_r`, forces `imem_addr_r <= branch_target` and `pc_r <= branch_target`, and suppresses `inst_latch_en` so the stale fall-through word on the bus is dropped. Redirect penalty is a uniform **2 cycles**.

### 5.2 Instruction Cache (`icache.sv`)

Direct-mapped, 64 sets × 16-byte lines (4 words/line = 1 KB, 256 SRAM rows). `datapath.sv` instantiates it with `TDM_DUAL = 0` (single-port 1× clock).

#### Skew-1 Certification Pipeline
Reads happen **every cycle** implicitly whenever `state == S_STREAM`. On cycle N, the SRAM reads row `cpu0_addr`; metadata for that read is registered into `pend0_*`:

```systemverilog
pend0_q       <= cpu0_addr;
pend0_p4_q    <= cpu0_addr + WORD_STEP;
pend0_rd_q    <= (state != S_MREQ);
pend0_valid_q <= valid0[set_idx] || (fill_completing_same_set);
```

On cycle N+1, the SRAM outputs `cache_rdata` and `cache_tag_out` for `pend0_q`, and certification checks them:

```systemverilog
assign p0_cert     = pend0_rd_q && pend0_valid_q && !flush_q &&
                     (cache_tag_out == pend0_q[ADDR_WIDTH-1 : OFFSET_BITS+SET_BITS]);
assign cpu_ready_o = (state == S_STREAM) && p0_cert;
assign cpu_dout_o  = cache_rdata;
```

#### Miss Detection & Line Refill
A miss fires only if certification failed **and** the consumer is still following the same address lineage (`p0_cont = (cpu0_addr == pend0_q) || (cpu0_addr == pend0_p4_q)`), and not flushing or halted:

```systemverilog
assign p0_miss = (state == S_STREAM) && !flush && !cpu_halted_i &&
                 p0_cont && pend0_rd_q && !p0_cert;
```

On `p0_miss`:
1. `state` enters `S_MREQ` and latches `addr_q <= pend0_q`.
2. `ram_valid_o = 1` requests all 4 words of the line (`fill_cnt = 0..3`, `p0_fill_addr = {addr_q[...:4], fill_cnt, 2'b00}`).
3. Each `ram_ready_i` beat writes `(tag, ram_rdata_i)` directly into the SRAM row and increments `fill_cnt`.
4. On beat 3 (`p0_last_beat`), `valid0[p0_saved_idx] <= 1'b1` and `state` returns to `S_STREAM`.

**Flush-during-refill race fix:** If `FENCE.I` pulses `flush` while `S_MREQ` is mid-refill, `valid0` clears immediately and `fill_aborted_q <= 1'b1`. The in-flight SDRAM burst still drains cleanly to completion, but `fill_aborted_q` blocks its final beat from setting `valid0` with pre-flush instructions.

*(Note: `icache.sv` also contains legacy `HASH_ON` XOR-folded indexing and `TDM_DUAL = 1` dual-port 2× logic used by earlier configs; with the single shared broadcast I$ in `datapath.sv`, both are compiled out.)*

### 5.3 Tag+Data SRAM Packer (`cache_sram_I.sv`)

Stores each word alongside its tag in a single SRAM row so one read fetches both simultaneously:
- With `ADDR_WIDTH = 26`, `NUM_LINES = 256` (`IDX_BITS = 8`), `LINE_BYTES = 4` (`OFFSET_BITS = 2`):
  - `TAG_BITS = 26 - 8 - 2 = 16` bits
  - `SUM_BITS = 16 + 32 = 48` bits → `PACK_BYTES = 6` (`PACK_BITS = 48`, `PAD_BITS = 0`)
- Instantiates `sram256_sp #(.DEPTH(256), .WIDTH(48))` (6 × 256×8 hard SRAM tiles).

---

## 6. Single-Core Pipeline (`decode.sv`, `extend.sv`, `register_file.sv`, `alu.sv`, `backend.sv`, `ctlpath.sv`)

Each core is a **non-pipelined execute stage** fed by `fetch.sv`:
- Simple ALU, branch, jump, and 1-cycle scratchpad store instructions execute and retire in **1 cycle** (`1 CPI`).
- Multi-cycle instructions (loads, SDRAM stores, collectives, multi-cycle FP ops) assert `stall` to freeze `fetch` until completion, then write back on the final cycle — so **no forwarding or hazard detection logic is needed**.

### 6.1 `decode.sv` & `extend.sv`
- `extend.sv` unpacks RV32I `I`, `S`, `B`, `J`, and `U` immediates from `instr[31:7]`.
- `decode.sv` decodes all 40 RV32I ops plus:
  - `OP_LOAD_S` / `OP_STORE_S`: sets `is_load`/`is_store` **and** `is_scratchpad = 1` (same `funct3` width codes as standard loads/stores).
  - `OP_COLL`: extracts `coll_op = {funct7[1:0], funct3}` (5 bits).
  - `OP_FP`: builds 11-bit `fpu_op = {funct7, funct3, fcvt_rs2_lsb}` and validates legal encodings (any illegal FP op or disabled `FMUL.S` forces `reg_wen = 0`, turning it into a safe no-op).
  - `OP_HALT`: only exact `32'h0000_007B` asserts `is_halt = 1`.

### 6.2 `register_file.sv` & `alu.sv`
- `register_file.sv`: 31 flip-flop registers (`registers[1:31]`), synchronous write gated by `we && A3 != 5'd0`, two combinational read ports returning `32'b0` when `A1`/`A2 == 0`.
- `alu.sv`: combinational 32-bit unit supporting `ADD/AUIPC`, `SUB`, `XOR`, `OR`, `AND`, `SLL`, `SRL`, `SRA`, `SLT`, `SLTU`, and `LUI` (pass-through `b`).

### 6.3 `backend.sv`
Connects `decode`, `register_file`, `alu`, and `fpu`, plus three notable design choices:
1. **Dedicated branch comparator** straight off `rd1`/`rd2` (bypassing the ALU input and 16:1 output muxes to shorten the branch-to-fetch critical path):
   ```systemverilog
   assign br_eq   = (rd1 == rd2);
   assign br_lt_u = (rd1 < rd2);
   assign br_lt_s = (rd1[31] != rd2[31]) ? rd1[31] : br_lt_u;
   assign alu_zero = !br_cond_true;
   ```
2. **Branch target mux** — notice `HALT` redirects to `pc` itself (parking the fetch bus) and `FENCE.I` redirects to `pc + 4` (flushing the prefetched instruction):
   ```systemverilog
   assign branch_target = is_halt    ? pc :
                          is_fence_i ? pc_plus_4 :
                          is_jalr    ? {alu_result[31:1], 1'b0} : pc_plus_imm;
   ```
3. **Collective isolation:** `coll_data = is_coll ? rd1 : 32'd0;` and `coll_meta = is_coll ? rd2[5:0] : 6'd0;` prevents non-collective register toggling from switching the global 4-core collective crossbar.
4. **5-way writeback mux** (`wb_sel`): selects `ALU`, `MEM` (`lsu_resp_data`), `PC4` (for JAL/JALR), `COLL` (`coll_rdata`), or `FPU` (`fpu_result`).

### 6.4 `ctlpath.sv`
Purely combinational control equations:

```systemverilog
assign stall        = inst_vld & ((is_mem & ~lsu_resp_valid) |
                                  (is_coll & ~coll_ready)    |
                                  (is_fpu & fpu_busy));
assign branch_taken = inst_vld & (take_branch | is_jal | is_jalr | is_fence_i | is_halt);
assign icache_flush = inst_vld & is_fence_i;
assign lsu_req_valid = inst_vld & is_mem;   // intentionally NOT gated by ~lsu_resp_valid!
assign reg_wen      = inst_vld & reg_wen_dec &
                      (is_mem ? lsu_resp_valid :
                       is_coll ? coll_ready :
                       is_fpu ? fpu_done : 1'b1);
```

**Why `lsu_req_valid` is NOT gated by `~lsu_resp_valid`:** For 1-cycle scratchpad stores (`sp_store_1cyc`), `lsu.sv` drives `resp_valid` combinationally from `req_valid`. Gating `lsu_req_valid` on `~lsu_resp_valid` would create a combinational loop. Instead, `lsu.sv` only samples `req_valid` in `S_IDLE`, and `datapath.sv` drops `inst_vld_exec` once a lane finishes while waiting on cohort peers — preventing double-writes.

---

## 7. Per-Core Zfinx Floating-Point Unit (`fpu.sv`)

Implements IEEE-754 binary32 under the **Zfinx** convention (operands and results live in integer registers `x0–x31`, no separate FP register file).

**Numeric contract:**
- Round-to-nearest-even (RNE) only; no `fflags`/`fcsr`.
- Subnormals flushed to signed zero (FTZ) on both inputs and outputs.
- All NaN outputs produce canonical quiet NaN `0x7FC00000`.

### Latency & FSM (`S_IDLE → S_M1 → S_M2 → S_A → S_B`)

| Instructions | Cycles | Stage Breakdown |
|---|---|---|
| `FSGNJ/N/X`, `FMIN/FMAX`, `FEQ/FLT/FLE` | **1** | Combinational in `S_IDLE` (`done = 1`, `busy = 0`) |
| `FADD.S`, `FSUB.S` | **2** | Issue: align + 27-bit add/sub → `S_A`: CLZ normalize + RNE round |
| `FCVT.W/WU.S`, `FCVT.S.W/WU` | **2** | Issue: classify/shift/CLZ → `S_A`: RNE round + clamp/sign |
| `FMUL.S` (`ENABLE_MUL=1`) | **5** | Issue + `S_M1` + `S_M2`: 3× 24×8 Horner chunks → `S_A`: normalize extract → `S_B`: RNE round |

### Clever Hardware Tricks Inside `fpu.sv`

1. **Exact 27-bit subtraction with 3 guard bits (G, R, S):**
   `s_ge` orders operands so `big27 >= ali27` always. When subtracting, any bits shifted out (`ali_sticky = 1`) represent a small positive $\varepsilon \in (0,1)$, so subtracting `ali_sticky` borrows 1 and leaves exact sticky remainder $(1-\varepsilon)$:
   ```systemverilog
   assign add_diff = {1'b0, big27} - {1'b0, ali27} - {27'b0, ali_sticky};
   ```
   This guarantees 0-ULP bit-exact RNE across all cancellation and borrow corner cases.

2. **Total-order integer key (`a_key` / `b_key`) for comparisons:**
   After FTZ, flipping all bits of negative floats and setting bit 31 of positive floats maps IEEE-754 order directly onto unsigned integer `<`:
   ```systemverilog
   assign a_key = a_ftz[31] ? ~a_ftz : (a_ftz | 32'h8000_0000);
   assign cmp_lt = !a_nan && !b_nan && !both_zero && (a_key < b_key);
   ```

3. **Area-saving 24×8 Horner multiplier (`g_mul`):**
   Instead of a large 24×24 array multiplier, `FMUL.S` reuses one 24×8 multiplier over 3 cycles (MSB chunk first: `m2[23:16]`, `m2_q[15:8]`, `m2_q[7:0]`):
   ```systemverilog
   assign ppi = mul_a * mul_dig;
   // S_M1 / S_M2:
   mul_acc_q <= {mul_acc_q[39:0], 8'b0} + {{16{1'b0}}, ppi};
   ```
   Instantiating `fpu #(.ENABLE_MUL(0))` strips out `g_mul` completely — used by `collective.sv` for its shared FP adder.

---

## 8. Load/Store Unit & TDM Scratchpads

**Files:** `lsu.sv`, `scratchpad.sv`, `sram256_sp.sv`, `sram512_sp.sv`, `sram256x8m8wm1_wrapper.sv`, `sram512x8m8wm1_wrapper.sv`

### 8.1 Load/Store Unit (`lsu.sv`)

A 4-state FSM (`S_IDLE`, `S_MEM`, `S_SPWAIT`, `S_RESP`) handling three memory targets with different latencies:

| Access | FSM Path | Latency (`clk_cpu`) |
|---|---|---|
| Scratchpad store (`SBS`/`SHS`/`SWS`) | `S_IDLE` (`sp_store_1cyc=1`, stays in `S_IDLE`) | **1 cycle** |
| Scratchpad load (`LBS`/`LHS`/`LWS`/...) | `S_IDLE → S_SPWAIT → S_RESP` | **3 cycles** |
| SDRAM or NET MMIO (`0xF...`) | `S_IDLE → S_MEM` (wait `sdram_ready`) `→ S_RESP` | Variable + 2 |

```systemverilog
assign sp_store_1cyc = req_valid && (state == S_IDLE) && req_scratchpad && req_store;
assign resp_valid    = (state == S_RESP) || sp_store_1cyc;
```

- **Store byte steering:** `SB` replicates `req_wdata[7:0]` across all 4 byte lanes and shifts `4'b0001 << req_addr[1:0]` into `wmask`; `SH` replicates `[15:0]` and sets `wmask = 4'b1100` or `4'b0011`.
- **Load extraction:** In `S_RESP`, `raw_rdata` selects `sp_rdata` (for scratchpad) or registered `rdata_q` (for SDRAM/NET), then slices and sign/zero-extends per `op_ldtype` (`LB`/`LH`/`LW`/`LBU`/`LHU`) and `op_addr[1:0]`.
- **NET window tag:** In `S_IDLE`, `op_is_net <= !req_scratchpad && (req_addr[31:28] == 4'hF)` marks requests for the NET arbiter instead of SDRAM.

### 8.2 2x-Clocked TDM Scratchpad (`scratchpad.sv`)

**The problem:** 4 cores need 4 KB of fast local memory, but 4 separate SRAM macros waste area and routing. Instead, `datapath.sv` instantiates **2** physical 512×32 single-port SRAMs (`SMEM0` for Cores 0–1, `SMEM1` for Cores 2–3) and time-division-multiplexes each macro at `clk_2x` (2× CPU frequency). Core 0 owns rows `0..255` (`{1'b0, addr}`), Core 1 owns rows `256..511` (`{1'b1, addr}`).

**How timing & isolation work (`TDM_DUAL = 1`):**
1. **Input pipeline (`clk` = 1×):** Both ports capture `addr/we/wmask/wdata` on `posedge clk` into `addr0_q`/`addr1_q` etc. This splits the long core-to-SRAM wire (gets a full 50 ns `clk_cpu` cycle) from the short mux-to-macro hop (meets the 25 ns `clk_2x` window) — which is why scratchpad loads take 3 `clk_cpu` cycles (`S_IDLE` drive → `S_SPWAIT` input-reg + TDM execute → `S_RESP` hold-reg read).
2. **Phase muxing (`clk_2x`):**
   ```systemverilog
   assign sram_clk   = clk_2x;
   assign sram_addr  = clk_div_en ? addr0_q  : addr1_q;
   assign sram_we    = clk_div_en ? we0_q    : we1_q;
   assign sram_wmask = clk_div_en ? wmask0_q : wmask1_q;
   assign sram_wdata = clk_div_en ? wdata0_q : wdata1_q;
   ```
3. **Write-garbage guard (`we_d`):** The GF180 SRAM macro outputs `X` (undefined) on `Q` during a write cycle. Delaying `sram_we` by 1 `clk_2x` cycle (`we_d`) ensures `rdata0_hold`/`rdata1_hold` only latch valid read results and never corrupt a core's held word with write-cycle garbage:
   ```systemverilog
   always_ff @(posedge clk_2x) begin
     if (!hold_clk_div_en) begin
       if (!we_d) rdata0_hold <= sram_rdata;  // Port 0's read result
     end else begin
       if (!we_d) rdata1_hold <= sram_rdata;  // Port 1's read result
     end
   end
   ```

### 8.3 SRAM Tiling & Foundry Wrappers

- **`sram256_sp.sv` / `sram512_sp.sv`:** Generic single-port SRAM tilers parameterized by `DEPTH` (multiple of 256 or 512) and `WIDTH` (multiple of 8). They tile `BANKS = DEPTH / ROWS` × `BYTES = WIDTH / 8` byte-wide wrappers, gating each tile's write enable with `we && wmask[j] && (bank_sel == BIDX)` and registering `bank_q` to mux `dout` for multi-bank memories.
- **`sram256x8m8wm1_wrapper.sv` / `sram512x8m8wm1_wrapper.sv`:** Under `` `ifdef GF180 `` (set when `SRAM_gf180mcu_ocd_ip_sram` or `USE_POWER_PINS` is defined), instantiates the hard macro `gf180mcu_ocd_ip_sram__sram{256,512}x8m8wm1`. Otherwise provides a behavioral model that deliberately drives `q_reg <= 8'hXX` on write or chip-disabled cycles so simulation catches any missing write-garbage guards!

---

## 9. Fast 4-Core Collective Interconnect (`collective.sv`)

Executes single-instruction hardware barriers, integer/FP reductions, broadcasts, and byte shuffles across any subset of the 4 cores (`OP_COLL = 7'h5B`).

### Group Matching & Execution Model

Each core supplies:
- `coll_data[c]` = `rs1` (32-bit operand)
- `coll_meta[c][3:0]` = 4-bit participating core mask (`4'b0000` is shorthand for `4'b1111`, all 4 cores)
- `coll_meta[c][5:4]` = 2-bit source/root core index (for `SHUFFLE` / `SCATTER_B`)

A group fires (`coll_group_rdy[i] = 1`) as soon as **every** core `k` in core `i`'s mask is requesting with the **exact same mask**. The lowest-numbered ready core leads and selects `coll_active_op`.

**Exceptions & latencies:**
- `COLL_CORE_ID`: completes immediately in **1 cycle** (`coll_ready[i] = 1`, returns `{30'd0, i[1:0]}`) without waiting for peers.
- All integer ops + `COLL_FMAX`/`COLL_FMIN`: **2 cycles** (Stage 1 match + latch → Stage 2 reduce & deliver).
- `COLL_FADD`: **8 cycles** (Stage 1 latch + 3 sequential 2-cycle FP adds + deliver).

### Timing-Optimized 2-Stage Reduction Tree

To keep the critical path short, **pairwise 32-bit comparisons run in Stage 1** in parallel with regfile `rd2` read and barrier matching:

```systemverilog
// Pre-flip inputs locally so one unsigned '>=' tree handles MAX, MIN, MAXU, MINU, FMAX, FMIN
assign c_flip_mask    = {c_signed_cmp ^ c_min_cmp, {31{c_min_cmp}}};
assign coll_cmp_in[c] = c_fp
    ? ((coll_op[c] == `COLL_FMIN) ? ~fp_key(coll_data[c]) : fp_key(coll_data[c]))
    : (coll_data[c] ^ c_flip_mask);

assign coll_ge_01 = (coll_cmp_in[0] >= coll_cmp_in[1]);
assign coll_ge_23 = (coll_cmp_in[2] >= coll_cmp_in[3]);
```

At the Stage 1 clock edge, the winning values `coll_cmp01_q` and `coll_cmp23_q`, a group-wide `nan_any_q`, and identity-filled operands (`0xFFFFFFFF` for `AND`, `-inf` for `FMAX`, `+inf` for `FMIN`, `0` otherwise) are latched. Stage 2 then needs only one final compare (`coll_cmp01_q >= coll_cmp23_q`) or balanced 4-way `ADD`/`XOR`/`OR`/`AND`/`BALLOT`/`ALLGATHER_B`.

### Deterministic `COLL_FADD`

Floating-point addition isn't associative, so `collective.sv` uses **one** shared `fpu #(.ENABLE_MUL(0))` in a fixed balanced tree `(d0 + d1) + (d2 + d3)` (`FP_W01 → FP_W23 → FP_WFIN → FP_DONE`), guaranteeing bit-identical results regardless of core arrival order. While `fp_busy` is high, new groups wait (`fp_free = 0`).

---

## 10. External SDRAM Controller (`sdram_ctrl.sv`)

Drives up to **8 × 16-bit SDR SDRAM chips** (256 MB total, e.g., Winbond `W9825G6KH`) on the 2× clock `clk`.

### Address Mapping & Dual-Frequency Timing

```
addr[27:25] -> cur_chip_w (3 bits: 8 chips via external 3-to-8 CS decoder on sdram_cs_id)
addr[22:21] -> cur_bank_w (2 bits: 4 banks/chip = 32 total banks)
{addr[24:23], addr[20:10]} -> cur_row_w (13 bits)
{addr[9:2], 1'b0}          -> column address (BL=2: 2×16-bit beats = 1×32-bit word)
```

Notice the two clock parameters:
- `SDRAM_CLK_FREQ` (default 40 MHz): **fastest** clock — rounds *up* min-wait timers (`WAIT_200US`, `tRP`, `tRCD`, `tRFC`, `tMRD`) so DRAM timing minimums are never violated.
- `SDRAM_MIN_CLK_FREQ` (default 20 MHz): **slowest** clock — rounds *down* `tREFI` (`7800 ns`) so refresh never falls behind even at slow clocks (over-refreshing at faster clocks is safe).

All timing/policy registers also have a runtime config port (`cfg_wr`/`cfg_rd`), currently tied off in `chip_core.sv`.

### Open-Page Tracking & Credit-Based Refresh

- **32 open-row trackers:** `bank_open_valid[31:0]` + `open_row[0:31]`. To keep synthesis from creating a giant 32-to-1 comparator cone, hit detection is explicitly partitioned into 4 per-bank 8-to-1 muxes (`gen_bank_hit`) followed by a final 4-to-1 select on `cur_bank_w`.
- **Timing closure trick in `IDLE`:** `wait_cnt_nxt = tim_trp_cyc` and `ret_state_nxt = ACTIVATE` are pre-loaded unconditionally on `valid && !ready`, taking `same_row_hit` off those register cones (if a hit occurs, `READ_CMD`/`WRITE_L` overwrites them next cycle).
- **Refresh credits:** Every `tREFI` cycles, `ref_credit` increments (up to `ref_credits_max = 8`):
  - `ref_credit >= ref_soft_thresh (1)` → refreshes opportunistically when idle.
  - `ref_credit >= ref_force_thresh (4)` → precharges all 8 chips (`PRE_ALL`) and forces a `REFRESH` across all 8 chips (`chip_cnt = 0..7`) before serving new requests.

### 16-bit Bus Assembly & Pipelined `burst4` Reads

Because the SDRAM data bus is 16 bits wide (`BL = 2`), every 32-bit word takes two beats:
- **Clocking:** `sdram_clk = ~clk` (180° phase shift), and read data defaults to capture on `negedge clk` (`dq_negedge`) for clean setup/hold margin.
- **Single read:** `READ_CMD` → wait `CAS` cycles → `READ_L` (captures `[15:0]`) → `READ_H` (captures `[31:16]`) → `WAIT_STATE` (1 cycle) → `ready = 1`.
- **4-word I$ refill (`burst4 = 1`):** Issues 4 pipelined `CMD_READ` commands spaced 2 cycles apart using the sideband `cmd_beat_cnt`/`cmd_phase` loop at the bottom of `always_comb`:
  ```systemverilog
  if (cmd_beat_cnt != 2'd0) begin
    if (!cmd_phase) cmd_phase_nxt = 1'b1;
    else begin
      command_nxt      = CMD_READ;
      saddr_nxt        = {2'b00, (!pol_keep_open && (cmd_beat_cnt == 2'd3)),
                          1'b0, addr[9:4], cmd_beat_cnt, 1'b0};
      cmd_phase_nxt    = 1'b0;
      cmd_beat_cnt_nxt = cmd_beat_cnt + 2'd1;
    end
  end
  ```
  Meanwhile `READ_L` ↔ `READ_H` loops back-to-back 4 times, pulsing `ready` once per 32-bit word without returning to `IDLE` between beats.

---

## 11. Host Interface: SPI Slave & Mailbox (`spi_slave.sv`, `mailbox.sv`)

### 11.1 `spi_slave.sv`

Mode 0 (`CPOL=0, CPHA=0`), MSB-first, fixed **40-bit frames**:
```
bits [39]     : RnW (1 = read, 0 = write)
bits [38:32]  : 7-bit register address
bits [31:0]   : 32-bit data (MOSI on write, MISO on read)
```

**CDC:** `sclk_i`, `mosi_i`, and `cs_n_i` are asynchronous to `clk`. They pass through 3-FF synchronizers (`sclk_q`, `csn_q`), and edges are detected strictly between stages `q[1]` and `q[2]` (never `q[0]`, preventing metastable fanout):

```systemverilog
wire sclk_rise  =  sclk_q[1] & ~sclk_q[2];
wire sclk_fall  = ~sclk_q[1] &  sclk_q[2];
wire csn_rise   =  csn_q[1]  & ~csn_q[2];
```

- At bit 7 (`bit_cnt == 7`), `byte8_o` pulses for 1 `clk` cycle → `mailbox` combinationally drives `tx_data_o` / `tx_load_o`, loading `tx_sr` and asserting `miso_oe_o`.
- On subsequent `sclk_fall` edges, MISO shifts out MSB-first — guarded by `bit_cnt >= 6'd9` so the falling edge of bit 7 does **not** shift away bit 31 before the host samples it!
- At bit 39 (`bit_cnt == 39`), `frame_done_o` pulses for 1 `clk` cycle → `mailbox` commits writes (early `cs_n` rise aborts cleanly with no side effects).

### 11.2 `mailbox.sv`

Runs on `clk` (2×) and survives `HALT` (only reset by external `rst_n`).

#### Register Map

| Addr | Name | R/W | Purpose |
|---|---|---|---|
| `0x00` | `ID` | R | Constant `32'h434C_5354` (`"CLST"`) |
| `0x04` | `STATUS` | R | `{16'h0, err[7:0], 4'b0, (core_rst_n & done_i), mem_rdy_i, core_rst_n, busy}` |
| `0x08` | `CMD` | W | `01`=NOP, `02`=WRITE, `03`=READ, `04`=RUN, `05`=HALT, `06`=ACK |
| `0x0C` | `ARG0` | R/W | 28-bit **word** address (auto-increments per DATA word; converted to `{arg0[25:0], 2'b00}` for SDRAM) |
| `0x10` | `ARG1` | R/W | Transfer word count |
| `0x14` | `DATA` | R/W | Streamed data window during active `WRITE`/`READ` |
| `0x20` | `NETCFG` | R/W | Sideband read/write to `net_ni` (`NET_ID`) |
| `0x24` | `NETCTL` | R/W | Sideband read/write to `net_ni` (`NET_CTRL.ENABLE`) |

#### Transfer Mechanics
- **Host WRITE (`S_W_WAIT`):** Each `DATA` write frame pushes `{arg0_byte, rx_data_i}` into an **8-entry FIFO** (`fifo_q`) so SDRAM refresh stalls never drop streaming SPI words. Whenever `!sd_valid && fifo_cnt != 0`, the FIFO pops into the SDRAM port. Overflow sets `ERR_FIFO`.
- **Host READ (`S_R_PRIME` → `S_R_WAITDATA`):** Issuing `CMD_READ` immediately prefetches word 0 from SDRAM into `readback`. When the host reads `DATA`, `readback` is already ready at `byte8_i`; at `frame_done_i`, the mailbox auto-prefetches `arg0 + 1` until `count == 1`.
- **Abort recovery:** Writing `CMD_NOP` while `busy` resets `state <= S_IDLE` and clears the write FIFO (leaving any already-issued `sd_valid` to finish cleanly on the SDRAM bus) and sets `ERR_CMD_BUSY`.
- **Execution safety:** `CMD_WRITE`/`CMD_READ`/`CMD_RUN` are rejected (`ERR_RUN`) while cores are running; `CMD_RUN` checks `arg0 < PROG_END` (`0x1000` words) and sets `entry_pc = arg0 << 2`; `CMD_HALT` requires `done_i == 1` (cluster quiescent) if cores are running.

---

## 12. Off-Chip Switch Network Interface (`net_ni.sv`)

Provides multi-chip message passing via an off-chip SPI switch (switch = SPI master, chip = SPI slave). The die stores **no routing tables or topology** — it only maintains 4 per-core TX buffers and 4 per-core RX queues (`MAX_PAYLOAD_WORDS = 6` → 8 words/slot: 2 header + up to 6 payload).

### 12.1 Two-Clock CDC (`spi_s_sclk` ↔ `clk`)

SPI bit shifting happens directly on `spi_s_sclk` (full-duplex 32-bit words, MSB first), while packet state lives in `clk` (2×). Rather than syncing individual bits, whole words cross via **2-FF toggle handshakes** (toggling at most once per 32 `sclk` cycles):

- **Switch → Chip (`s_wd_req`):** At bit 30 of each word, `sclk` latches the full 32-bit word into `s_rx_word` + word index `s_wd_idx` and toggles `s_wd_req`. `clk` detects `wd_evt = (wd_sync[1] != wd_last)` and reads the quasi-static `s_rx_word`/`s_wd_idx`.
- **Chip → Switch (`s_lat_req`):** At word start, `sclk` latches `xc_word` into `s_miso`, saves `s_lat_idx`, and toggles `s_lat_req`. `clk` sees `lat_evt` and prepares the next word in `xc_word` well before the next 32-bit boundary.
- **Frame reset split:** Shift position/counters (`s_started`, `s_pos`, `s_wcnt`) reset asynchronously on `spi_s_cs_n` high (`s_frame_rst_n = rst_n && !spi_s_cs_n`), while handoff regs (`s_rx_word`, `s_wd_req`, etc.) reset only on `!rst_n` so `clk` can still safely sample the final word even if `cs_n` rises immediately after it.

### 12.2 Switch Link Protocol

Every `cs_n` frame starts with word 0 = `CMD {30'b0, OP[1:0]}`, word 1 = bubble (gives `clk` time to decode CMD and load `xc_word`), and words 2+ = data:

| OP | Name | Direction | Behavior |
|---|---|---|---|
| `0` | `OP_POLL` | Chip → Switch | Returns 1 status word: `{13'b0, net_enable, link_ok, ~q_full[3:0], tx_pick[1:0], pick_pending[10:0]}` |
| `1` | `OP_READ` | Chip → Switch | Drains `tx_pick`'s buffer (`LEN+3` words: header0 with forced MAGIC `2'b10`, header1, `LEN` payload, plus on-the-fly **CRC-16/CCITT-FALSE** `{crc, 16'h0}`). Unfinished frames abort cleanly on `fr_end`. |
| `2` | `OP_WRITE` | Switch → Chip | Validates header0 (`MAGIC == 2'b10`, `LEN <= 6`), writes words `0..LEN+1` into every core's `q_buf[c]` selected by multicast mask `rx_word[13:10]` (if `net_enable && link_ok && !quiesce_i && !q_full[c]`), consumes the trailing CRC word, and commits `q_full[c] <= 1`. |
| `3` | `OP_CFG` | Switch → Chip | Word 0 writes `{link_ok, rsvd, board[13:0], rank[15:0]}`; word 1 mirrors 8-bit `link_errs`. |

**TX debounce (`LOC_ARB_AGE = 16`):** A queued TX buffer waits 16 `clk` cycles before becoming eligible (`tx_elig`) for `OP_POLL`/`OP_READ`, giving software time to abort/overwrite a packet by re-pushing word 0 if needed.

### 12.3 Core MMIO Contract (`0xF000_0000 + offset`)

| Word Offset | Byte Addr | Name | R/W | Meaning |
|---|---|---|---|---|
| `0` | `0x00` | `NET_ID` | R | `{id_board[15:0], id_rank[15:0]}` |
| `1` | `0x04` | `NET_STATUS` | R | `{8'b0, link_errs, 13'b0, link_ok, tx_free[core], rx_avail[core]}` |
| `2` | `0x08` | `NET_TX_DATA` | W | Per-core TX push: word 0 latches `LEN`, then `1+LEN` words queue the packet (`t_queued[c] <= 1`). Re-pushing a MAGIC word 0 while queued (not yet sending) restarts the buffer. |
| `3` | `0x0C` | `NET_RX_DATA` | R | Per-core RX pop: reads `q_buf[c][q_len - q_rem]` and decrements `q_rem`; hitting `q_rem == 1` clears `q_full[c]`. |
| `6` | `0x18` | `NET_CTRL` | R | `{31'b0, net_enable}` (written only by host mailbox sideband; `0→1` clears `link_errs`). |

**Quiescence cleanup:** When `quiesce_i` asserts (after all cores halt and bridges drain), `net_ni` clears all `q_full`/`q_len`/`q_rem` and idle partial TX counts, waits for any in-flight `OP_READ` to finish shifting its CRC word, and asserts `quiescent_o`. Ongoing `OP_POLL`/`OP_CFG` frames from the switch do not disturb `quiescent_o`.
