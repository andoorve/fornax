# `datapath.sv` — 4-Core Cluster, Broadcast I$ Arbiter, Cohort Lockstep & Arbiters

**Source file:** `src/datapath.sv`
**Clock domains:** `clk` (`clk_cpu`, 1× = 20 MHz) for all cores, I$, collective, and arbiters; `clk_2x` (`clk`, 2× = 40 MHz) for TDM scratchpad phase FFs

---

## 1. The Big Idea

`datapath.sv` integrates all 4 RV32I + Zfinx cores with one shared 1 KB I$, two shared 2× TDM 2 KB scratchpads, one collective interconnect, one 5-port SDRAM arbiter, and one 4-core NET MMIO arbiter. Three coordinating blocks keep all 4 cores fed from one I$ and one SDRAM port:
1. **Shared I$ Broadcast Arbiter:** Drives one leader's `imem_addr` to `u_icache`, and broadcasts certified words to *every* core whose previous-cycle address matched (`addr_match_q`).
2. **20-FF Peer-Mask Cohort Lockstep:** Holds fast-finishing cores across asymmetric SDRAM/LSU stalls so converged cores never drift apart and thrash the broadcast I$.
3. **5-Port SDRAM Arbiter + 4-Core NET Arbiter:** Bank-stripes core `c` onto SDRAM Bank `c`, prioritizes demand LSUs over IMiss refills with a 64-cycle starvation escape, and diverts `0xF000_0000` accesses to `net_ni`.

---

## 2. Parameters & Port Interface

| Parameter | Default | Meaning |
|---|---|---|
| `NUM_CORES` / `ADDR_WIDTH` / `DATA_WIDTH` | `4` / `32` / `32` | 4-core RV32 cluster |
| `MEM_ADDR_W` / `CORE_MEM_W` | `28` / `26` | 28b global SDRAM byte addr (256 MB) / 26b per-core local addr (64 MB/core) |
| `SP_ROWS` / `SP_ADDR_W` | `256` / `8` | Per-core 1 KB scratchpad half (512 rows per shared macro) |

| Port | Dir | Width | Domain | Reset | Description |
|---|---|---|---|---|---|
| `clk`, `clk_2x`, `clk_div_en`, `rst_n`, `entry_pc` | in | 1/1/1/1/32 | `clk_cpu`/`clk_2x` | — | Clocks, TDM phase, `rst_n_datapath`, and reset PC |
| `sdram_addr`, `sdram_din`, `sdram_wmask`, `sdram_valid`, `sdram_burst4` | out | 28/32/4/1/1 | `clk_cpu` | `0` | Bank-striped SDRAM request (`burst4=1` on Port 4 IMiss) |
| `sdram_dout`, `sdram_ready` | in | 32 / 1 | `clk_cpu` | — | Response from `chip_core` 1:2 SDRAM bridge |
| `net_req_valid`, `net_req_core`, `net_req_we`, `net_req_addr`, `net_req_wdata` | out | 1/2/1/3/32 | `clk_cpu` | `0` | Dedicated NET MMIO port (`net_req_core` enables per-core TX/RX aliases) |
| `net_resp`, `net_rdata` | in | 1 / 32 | `clk_cpu` | — | Response from `chip_core` 1:2 NET bridge |
| `cores_halted`, `quiescent` | out | 4 / 1 | `clk_cpu` | `0` | Per-core halt bitmap and registered all-drained status |

---

## 3. Block-by-Block Annotated RTL Walkthrough (`src/datapath.sv`)

### 3.1 Single-Entry Reset Synchronization (`rst_n_1x` → `rst_n_sync` / `core_rst_n`)

```systemverilog
  (* keep *) logic rst_n_1x;
  (* keep *) logic rst_n_sync;
  always_ff @(posedge clk) begin
    rst_n_1x   <= rst_n;
    rst_n_sync <= rst_n_1x;
  end
  // Inside each gen_core[c]:
  (* keep *) logic core_rst_n;
  always_ff @(posedge clk) core_rst_n <= rst_n_1x;
```
- **Why this matters:** `rst_n` (`rst_n_datapath`) crosses from 2× `clk` into 1× `clk_cpu`. Passing it through **one single `clk_cpu` FF (`rst_n_1x`)** and then fanning strictly inside `clk_cpu` to `rst_n_sync` and all 4 `core_rst_n` FFs guarantees all 4 cores, `icache`, `collective`, and both arbiters exit reset on the **exact same `clk_cpu` rising edge** — impossible for Core 0 to start 1 cycle ahead of Core 1!

### 3.2 Per-Core Halt Latch & Once-Only Execution Gate (`gen_core[0..3]`)

```systemverilog
  logic halted_q;
  always_ff @(posedge clk) begin
    if (!core_rst_n) halted_q <= 1'b0;
    else if (lane_complete_now[c] && is_halt[c]) halted_q <= 1'b1;
  end
  assign cores_halted[c] = halted_q;

  // Once-only execution gating: while waiting on cohort peers (or halted),
  // decode/execute side effects are suppressed.
  assign inst_vld_exec[c] = inst_vld[c] && !lane_done_q[c] && !cores_halted[c];
```
- **`inst_vld_exec[c]`** is what feeds `u_backend.inst_vld`, `u_ctlpath.inst_vld`, and `u_collective.inst_vld`! When Core 0 finishes a `LW` or `SWS` ahead of Core 3, `lane_done_q[0]` goes `1` on the next cycle, dropping `inst_vld_exec[0]` to `0` so Core 0 NEVER re-executes the store/FPU/writeback while waiting.
- Inside `u_fetch`, `.imem_ready(imem_ready[c] && !halted_q)` freezes a halted core's fetch bus permanently at the halt PC.

### 3.3 Hardened TDM Scratchpad Phase FFs (`gen_smem[0..1]`)

```systemverilog
  assign tdm_div_en_d = (!rst_n) ? 1'b1 : ~clk_div_en;
`ifdef USE_GF180_HARD_CELLS
  (* keep *) gf180mcu_fd_sc_mcu7t5v0__dffq_4 u_sp_clk_div_ff      (.CLK(clk_2x), .D(tdm_div_en_d), .Q(sp_clk_div_en));
  (* keep *) gf180mcu_fd_sc_mcu7t5v0__dffq_4 u_sp_hold_clk_div_ff (.CLK(clk_2x), .D(tdm_div_en_d), .Q(sp_hold_clk_div_en));
```
- Instantiates two explicit `dffq_4` cells per scratchpad cluster so Yosys `opt_merge` cannot collapse them back into `chip_core.clk_div_en` (splitting input-mux and output-hold fanout locally beside each SRAM macro).

### 3.4 Shared I$ Broadcast Fetch Arbiter

```systemverilog
  assign fetch_req[ga]  = !cores_halted[ga] && (!inst_vld[ga] || !fetch_stall[ga]);
  assign leader_holding = fetch_req[leader_q] && (!ic_ready || ic_ram_valid);
  assign leader_served  = ic_ready && addr_match_q[leader_q];
  assign ic_addr        = imem_addr[leader_q][CORE_MEM_W-1:0];

  always_ff @(posedge clk) begin
    if (!rst_n_sync) begin
      leader_q <= 2'd0; rr_ptr_q <= 2'd0; quantum_q <= 2'd0; addr_match_q <= '0;
    end else begin
      for (int ci = 0; ci < NUM_CORES; ci++)
        addr_match_q[ci] <= (imem_addr[ci][CORE_MEM_W-1:0] == ic_addr);

      if (leader_holding) begin
        // Skew-1 hold rule: never switch address lineage mid-delivery/refill.
      end else if (leader_found &&
                   (!fetch_req[leader_q] || (leader_served && (quantum_q == 2'd3)))) begin
        leader_q  <= next_leader;
        rr_ptr_q  <= next_leader + 2'd1;
        quantum_q <= 2'd0;
      end else if (leader_served) begin
        quantum_q <= quantum_q + 2'd1;
      end
    end
  end

  assign imem_rdata[gi] = ic_dout;
  assign imem_ready[gi] = ic_ready && !cores_halted[gi] && addr_match_q[gi];
```
Walk through **why every line is necessary**:
1. **`addr_match_q[ci] <= (imem_addr[ci] == ic_addr)`:** Because `u_icache` is skew-1, `ic_dout` on cycle N+1 belongs to cycle N's `ic_addr`. Latching which cores matched cycle N's `ic_addr` means **every** matching core accepts `ic_dout` on cycle N+1 — even if `leader_q` switched to a different core at the N→N+1 edge!
2. **`leader_holding = fetch_req[leader_q] && (!ic_ready || ic_ram_valid)`:** Prevents switching `leader_q` away while the I$ is ramping up or mid-SDRAM refill (which would break `icache.p0_cont` and starve the leader).
3. **4-delivery quantum (`quantum_q == 2'd3`):** Converged cores all drive the same `imem_addr`, so rotating `leader_q` leaves `ic_addr` unchanged (**0 bubbles, 1 CPI × 4 cores**); divergent cores get 4 words per turn to amortize the 1-cycle skew-1 switch penalty.

### 3.5 Peer-Mask Cohort Control (`gen_cohort_comb` / `gen_pair_a` / `gen_cohort_seq`)

```systemverilog
  assign lane_complete_now[gc] = inst_vld_exec[gc] && !stall[gc];
  assign lane_done_any[gc]     = lane_done_q[gc] || lane_complete_now[gc] || cores_halted[gc];
  assign halted_next[gc]       = cores_halted[gc] || (lane_complete_now[gc] && is_halt[gc]);
  assign eff_br_taken[gc]      = !lane_done_q[gc] && core_br_taken[gc];
  assign fall_pc[gc]           = pc[gc] + 32'd4;
  assign fall_park[gc]         = (imem_addr[gc] == fall_pc[gc]);
  assign eff_next_pc[gc]       = eff_br_taken[gc] ? branch_target[gc] : fall_pc[gc];

  assign cohort_release[gc]    = (inst_vld_exec[gc] && is_coll[gc])
                                 ? lane_complete_now[gc]
                                 : ((cohort_mask_q[gc*4 +: 4] & lane_done_any) == cohort_mask_q[gc*4 +: 4]);
  assign releasing_live[gc]    = cohort_release[gc] && (lane_done_q[gc] || lane_complete_now[gc]) && !halted_next[gc];
  assign fetch_stall[gc]       = !cohort_release[gc];
  assign fetch_br_target[gc]   = eff_next_pc[gc];
  assign fetch_br_taken[gc]    = cohort_release[gc] && (eff_br_taken[gc] || fall_join[gc]);
```
And the pairwise partition + update:
```systemverilog
  assign fall_pair_ok[gc*4 + gk]   = (gc != gk) && !cohort_mask_q[gc*4 + gk] &&
                                     (fall_pc[gk] == fall_pc[gc]) && (fall_park[gc] == fall_park[gk]);
  assign fall_join_pair[gc*4 + gk] = fall_pair_ok[gc*4 + gk] && releasing_live[gc] && releasing_live[gk] &&
                                     !eff_br_taken[gc] && !eff_br_taken[gk];
  assign pair_match[gc*4 + gk]     = (gc != gk) && releasing_live[gc] && releasing_live[gk] &&
                                     (eff_next_pc[gk] == eff_next_pc[gc]) &&
                                     (eff_br_taken[gk] == eff_br_taken[gc]) &&
                                     (cohort_mask_q[gc*4 + gk] ||
                                      ((imem_addr[gc] == eff_next_pc[gc]) == (imem_addr[gk] == eff_next_pc[gk])));
```
And sequential update (`gen_cohort_seq`):
- On `releasing_live[gs]`: `cohort_mask_q[gs] <= next_mask[gs]` (self bit OR `pair_match[gs]`), `lane_done_q[gs] <= 0`.
- Otherwise (not releasing): **strips** `~releasing_any & ~halted_next` from `cohort_mask_q[gs]` so bypass-released collectives and halted peers never stay inside a live core's mask! If `lane_complete_now && !cohort_release && !halted_next`, sets `lane_done_q[gs] <= 1`.
- **Why `fall_join` instead of `cross_join` in `fetch_br_taken`?** A taken branch (`eff_br_taken == 1`) already redirects `fetch`, so cross-cohort merges only need to alter `fetch_br_taken` on **fall-through** exits (like `coll.barrier`). Precomputing `fall_pair_ok` from registered `pc`/`imem_addr`/`cohort_mask_q` keeps it completely off the branch-resolution critical path (`formal/opt_equiv.sby` proves equivalence!).

### 3.6 Five-Port SDRAM Arbiter, Starvation Escape, NET Arbiter & Quiescence

```systemverilog
  // Ports 0..3 (LSU[c]): bank = c[1:0]; Port 4 (IMiss): fixed bank 2'b00
  assign port_valid[c] = lsu_sdram_valid[c] && !is_net[c];
  assign port_addr[c]  = {lsu_sdram_addr[c][25:21], CORE_BANK, lsu_sdram_addr[c][20:0]};
  assign port_addr[4]  = {ic_ram_addr[25:21], 2'b00, ic_ram_addr[20:0]};
```
Priority selection (`always_comb`):
```systemverilog
  sum4 = {1'b0, rr_ptr} + 4'(p);
  if (sum4 >= 4'(NUM_ARB_PORTS)) sum4 = sum4 - 4'(NUM_ARB_PORTS);
  idx = sum4[2:0];
  esc_rank = {esc_wait_bus[idx*ESC_W +: ESC_W] >= ESC_THRESH, (idx != 3'd4)};
  if (port_valid_bus[idx] && (!any_req || esc_rank > pick_rank)) ...
```
- **Why 4-bit `sum4`?** With 5 ports (`0..4`), `rr_ptr = 4` + `p = 4` = `8` would overflow a 3-bit sum to `0` and silently skip port 3!
- **Rank `{escaped, !is_ic}`:** Normal LSUs (`2'b01`) beat normal IMiss (`2'b00`). If IMiss waits `>= 64` cycles (`ESC_THRESH`), it promotes to `2'b10` and beats non-escaped LSUs (`2'b01`), guaranteeing bounded latency.
- **Port 4 `burst4`:** Sets `sdram_burst4_q <= 1`, holding the grant across `arb_burst_cnt = 0..3` and incrementing `sdram_addr_q[3:2]` on each `sdram_ready`.
- **Quiescence:** `quiescent <= (&cores_halted) && !arb_busy && !net_busy && !ic_ram_valid && !(|lsu_sdram_valid_bus)` registered in `clk_cpu`.

---

## 4. Deep Cycle-by-Cycle Worked Traces

### Trace 1: Broadcast I$ Switch Between Divergent Cores (Why `addr_match_q` Delivers Zero Corruption)
Suppose Core 0 is at `0x100` (`leader_q = 0, quantum_q = 3`) and Core 1 is at `0x200` (`rr_ptr_q = 1`):
- **T0:** `ic_addr = 0x10C`. `addr_match_q` was `4'b0001` → Core 0 gets `mem[0x108]` (`leader_served = 1`). `quantum_q == 3` switches `leader_q <= 1, quantum_q <= 0`, while `addr_match_q` latches `4'b0001` (Core 0 matched `0x10C`).
- **T1:** `leader_q = 1` drives `ic_addr = 0x200`. SRAM finishes T0's `0x10C` (`ic_ready = 1`): because `addr_match_q == 4'b0001`, **Core 0 still receives `mem[0x10C]`** while Core 1 sees `addr_match_q[1] == 0` and latches `addr_match_q <= 4'b0010` for `0x200`.
- **T2:** `ic_ready = 1` delivers `mem[0x200]` to Core 1!

### Trace 2: Asymmetric `LW` Stall → Divergent Branch Split → Barrier Reconvergence
1. **Asymmetric `LW` (`cohort_mask_q = 16'hFFFF`):** Core 0 finishes at T10 → `reg_wen[0]=1`, `lane_done_q[0] <= 1`. From T11..T29, `inst_vld_exec[0] = 0` (no side effects!) and `fetch_stall[0] = 1`. At T30 Core 3 finishes → `lane_done_any == 4'b1111` → all 4 release together at `pc + 4`, staying `16'hFFFF`!
2. **Divergent branch (`bne x6, x0, div_loop`):** Core 0 not-taken (`0x034`), Cores 1–3 taken (`0x028`). `pair_match` partitions `next_mask` into `4'b0001` for Core 0 and `4'b1110` for Cores 1–3 → **`cohort_mask_q = 16'hEEE1`**.
3. **Barrier reconvergence (`coll.barrier`):** All 4 solo (`16'h8421`) arrive on different cycles and wait with `imem_addr` parked at `0x03C`. When Core 3 arrives, `coll_ready = 4'b1111` releases all 4 on the same cycle; `pair_match` sets all 4 masks to `4'b1111` (`16'hFFFF`) and `fall_join` redirects all 4 `fetch` units into exact lockstep!

---

## 5. Verification & Waveform Tour

- **`tb/datapath_tb.sv`**: 135-instruction 4-core SPMD + MPMD program with continuous simulation assertions checking cohort symmetry, no halted lanes in live masks, and exact `(inst_vld, pc, imem_addr)` equality within every cohort.
- **`tb/arb_starve_tb.sv`**: Forces all 5 SDRAM ports valid for 3,000 cycles; proves `esc_wait[4]` hits `64` and max wait ≤ `96` cycles.
- **`formal/opt_equiv.sby`**: Proves `fall_join` precomputation bit-exact equivalent to `eff_br_taken || cross_join`.

### Waveform Tour (`tb/walkthrough.vcd`)
Inspect `chip_e2e_tb.dut.u_datapath.*`:
- **Broadcast fetch (`358.44 – 358.69 µs`):** `addr_match_q == 4'b1111` delivers each instruction to all 4 cores simultaneously.
- **Cohort split & merge (`360.59 – 362.14 µs`):** `cohort_mask_q` steps `0xFFFF → 0xEEE1 → 0xCC21 → 0x8421`, snapping back to `0xFFFF` at `362.14 µs` after `coll.barrier`.
- **Staggered halt & quiescence (`391.69 – 412.24 µs`):** `cores_halted` steps `0110 → 0111 → 1111`, followed by `quiescent = 1` at `412.24 µs`.
