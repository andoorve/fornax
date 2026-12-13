# `datapath.sv` — 4-Core Cluster, Broadcast I$ Arbiter, Cohort Lockstep & Arbiters

**Source file:** `src/datapath.sv`
**Clock domains:** `clk` (`clk_cpu`, 1×) for all cores/I$/arbiters; `clk_2x` for TDM scratchpad phase FFs

---

## 1. Purpose

`datapath.sv` is the heart of the 4-core processor. It instantiates:
- **4 RV32I+Zfinx cores** (`fetch` + `backend` + `ctlpath` + `lsu` + per-core `halted_q` register)
- **2 shared 2× TDM 2 KB scratchpads** (`SMEM0` for Cores 0–1, `SMEM1` for Cores 2–3) with hardened GF180 phase FFs
- **1 shared 1× instruction cache** (`icache.sv`) fronted by a **broadcast fetch arbiter**
- **Peer-mask cohort lockstep logic** (20 FFs) keeping same-PC cores synchronized across asymmetric stalls
- **1 fast collective interconnect** (`collective.sv`)
- **1 five-port SDRAM arbiter** (4 LSU ports + 1 IMiss refill port) with bank striping and starvation escape
- **1 four-core NET MMIO arbiter** (`0xF000_0000` window) and cluster **quiescence** detector

---

## 2. Schematic

```
               ┌────────────────────────────────────────────────────────┐
               │         Shared 1KB I$ (icache, 1x clk)                 │
               │        ▲ ic_addr                │ ic_dout, ic_ready    │
               └────────┼────────────────────────┼──────────────────────┘
                        │                        │ broadcast + addr_match_q[c]
               ┌────────┴────────┐      ┌────────▼──────────────────────┐
               │  I$ Arbiter     │      │   Peer-Mask Cohort Control    │
               │  leader_q/rr/q  │      │   cohort_mask_q[15:0]         │
               └────────▲────────┘      │   lane_done_q[3:0]            │
                        │ imem_addr[0:3]└────────┬──────────────────────┘
                        │                        │ fetch_stall/br_taken/inst_vld_exec
   ┌────────────────────┼────────────────────────┼──────────────────────┐
   │  Core 0            │  Core 1                │  Core 2    │  Core 3 │
   │  fetch/backend/    │  fetch/backend/        │  ...       │  ...    │
   │  ctlpath/lsu       │  ctlpath/lsu           │            │         │
   └──┬──────┬───────┬──┴───┬──────┬───────┬─────┴────┬───────┴───┬─────┘
      │      │       │      │      │       │          │           │
      │      └───────┼──────┘      │       │          │           │
      │      ┌───────▼────────┐    │  ┌────▼──────────▼───────────▼──┐
      │      │ SMEM0 (C0,C1)  │    │  │       collective.sv          │
      │      │ SMEM1 (C2,C3)  │    │  │  (4-core barrier/int/FP ALU) │
      │      │ 2x TDM SRAM    │    │  └──────────────────────────────┘
      │      └────────────────┘    │
      ▼                            ▼
  ┌──────────────────────────┐  ┌──────────────────────────────────────┐
  │ 4-Core NET MMIO Arbiter  │  │  5-Port SDRAM Arbiter (RR + Escape)  │
  │ (addr[31:28] == 4'hF)    │  │  P0..3: LSU[c] (bank=c)              │
  │ -> net_req_*             │  │  P4:    IMiss  (bank=0, burst4=1)    │
  └──────────────────────────┘  └──────────────────┬───────────────────┘
                                                   ▼
                                            sdram_* (to 1:2 bridge)
```

---

## 3. Reset Alignment Inside `clk_cpu`

```systemverilog
(* keep *) logic rst_n_1x;
(* keep *) logic rst_n_sync;
always_ff @(posedge clk) begin
  rst_n_1x   <= rst_n;
  rst_n_sync <= rst_n_1x;
end
// Inside each gen_core[c]:
always_ff @(posedge clk) core_rst_n <= rst_n_1x;
```

Only a **single** flip-flop (`rst_n_1x`) crosses from `clk` (2×) into `clk_cpu` (1×). `rst_n_sync` and all four `core_rst_n` registers sample `rst_n_1x` strictly inside `clk_cpu`, guaranteeing all 4 cores, the I$, the collective unit, and the arbiters release reset on the exact same `clk_cpu` edge.

---

## 4. Shared I$ Broadcast Arbiter — Detailed Walkthrough

### 4.1 The Problem & Skew-1 Contract

There are 4 fetch units (`imem_addr[0..3]`) but only **one** I$. `icache.sv` has a **skew-1** timing contract: `ic_ready` certifies `ic_dout` for the `ic_addr` driven on the **previous** clock edge.

```
cycle N:   ic_addr = A                     (SRAM read issued)
cycle N+1: ic_ready = 1, ic_dout = mem[A]  (certified answer for A)
```

Naively rotating the leader every cycle across divergent cores would deliver cycle N's word while `ic_addr` already points at another core, breaking certification or wasting every other cycle.

### 4.2 Address-Match Broadcast

Instead of tracking "which core was leader last cycle," every core self-identifies by comparing its `imem_addr` against `ic_addr` before each clock edge:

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

Timeline:
```
cycle N:   ic_addr = imem_addr[leader_q]. All 4 cores compare imem_addr[c] == ic_addr
           -> latched into addr_match_q[3:0]
cycle N+1: ic_ready = 1, ic_dout = mem[ic_addr_prev]
           Every live core with addr_match_q[c] == 1 receives imem_ready[c] = 1
           and latches the same ic_dout simultaneously!
```

### 4.3 Eligibility, Skew-1 Hold Rule & 4-Delivery Quantum

```systemverilog
assign fetch_req[ga]  = !cores_halted[ga] && (!inst_vld[ga] || !fetch_stall[ga]);
assign leader_holding = fetch_req[leader_q] && (!ic_ready || ic_ram_valid);
assign leader_served  = ic_ready && addr_match_q[leader_q];
```

1. **Eligibility (`fetch_req`):** Halted or stalled cores (`inst_vld && fetch_stall`) are ineligible so they don't hog the I$ while waiting on memory/cohorts.
2. **Skew-1 Hold (`leader_holding`):** While the leader is active and the I$ is either ramping (`!ic_ready`) or mid-SDRAM refill (`ic_ram_valid`), the arbiter **never switches leader** — preventing abandoned fills or broken `p0_cont` lineage.
3. **4-Delivery Quantum (`quantum_q`):** After 4 certified deliveries (`leader_served && quantum_q == 2'd3`), or when the current leader stops requesting, circular RR (`rr_ptr_q`) picks `next_leader`:
   - **Converged streams (SPMD):** All cores drive the same `imem_addr`, so rotating `leader_q` leaves `ic_addr` unchanged → **zero bubble, 1 inst/core/cycle** across all 4 cores.
   - **Divergent streams (MPMD):** The 4-word quantum amortizes the skew-1 switch penalty over 4 instructions per core.

---

## 5. Peer-Mask Cohort Lockstep

### 5.1 Why It Exists

If all 4 cores start converged and execute `LW`, the 5-port SDRAM arbiter serves Core 0 first and Core 3 last (~20+ cycles later). Without lockstep, Core 0 would run ahead, diverge its PC from Cores 1–3, and collapse broadcast I$ efficiency from 4× down to 1×.

### 5.2 State & Mechanics (20 Flip-Flops)

- `cohort_mask_q[c*4 +: 4]` (4 bits/core, reset `4'b1111`): symmetric partition bitmask of peers lockstepped with core `c`.
- `lane_done_q[c]` (1 bit/core): core `c` already retired its current instruction and is holding `fetch_stall` waiting for its cohort mates.

```systemverilog
// Suppress decode/exec side effects while waiting for peers (or halted)
assign inst_vld_exec[c]      = inst_vld[c] && !lane_done_q[c] && !cores_halted[c];
assign lane_complete_now[gc] = inst_vld_exec[gc] && !stall[gc];
assign lane_done_any[gc]     = lane_done_q[gc] || lane_complete_now[gc] || cores_halted[gc];

// Ordinary ops wait for entire cohort mask; collectives bypass to avoid circular wait
assign cohort_release[gc]    = (inst_vld_exec[gc] && is_coll[gc])
                               ? lane_complete_now[gc]
                               : ((cohort_mask_q[gc*NUM_CORES +: NUM_CORES] & lane_done_any)
                                  == cohort_mask_q[gc*NUM_CORES +: NUM_CORES]);
assign fetch_stall[gc]       = !cohort_release[gc];
```

### 5.3 Split, Cross-Cohort Rejoin, Collective Bypass & Halt

1. **Dynamic split on divergent branch:** When a cohort releases (`releasing_live`), `pair_match[gc*4 + gk]` groups releasing lanes that agree on `eff_next_pc` and `eff_br_taken`. Lanes branching differently split cleanly into separate sub-cohorts.
2. **Cross-cohort rejoin (`cross_join` / `fall_join`):** Two lanes from *different* cohorts that release on the same cycle to the same `eff_next_pc` with compatible fetch phase (`(imem_addr[gc] == eff_next_pc[gc]) == (imem_addr[gk] == eff_next_pc[gk])`) merge into one cohort via `pair_match`. Because a taken branch already redirects, `fetch_br_taken = cohort_release && (eff_br_taken || fall_join)` precomputes fall-through pair geometry (`fall_pc = pc + 4`, `fall_park = (imem_addr == fall_pc)`) off the branch-resolution critical path (`formal/opt_equiv.sby` proves equivalence to `eff_br_taken || cross_join`).
3. **Collective bypass:** Because `coll_ready` depends on software-chosen masks that can span cohorts, waiting inside a cohort could deadlock. Collectives retire immediately on `coll_ready`, strip themselves from non-releasing peers' masks (`~releasing_any`), and naturally re-merge on the cycle all barrier participants exit together.
4. **Halted lanes:** Retiring `OP_HALT` sets `halted_q <= 1`, gates `imem_ready && !halted_q` so `fetch` freezes at the halt PC, and strips the halted bit (`~halted_next`) from every peer's mask.
5. **Simulation invariants (`ifndef USE_GF180_HARD_CELLS`):** Every clock cycle asserts:
   - `lane_done_q` is never set on a taken branch,
   - `cohort_mask_q` is strictly symmetric (`mask[i][k] == mask[k][i]`),
   - no halted lane appears in any live mask, and
   - every pair of lanes sharing a cohort has identical `(inst_vld, pc, imem_addr)`.

---

## 6. Five-Port SDRAM Arbiter & NET Arbiter

### 6.1 Address Bank Striping

```systemverilog
// Ports 0..3 (LSU[c]): core c owns bank c[1:0] of every SDRAM chip
assign port_valid[c] = lsu_sdram_valid[c] && !is_net[c];
assign port_addr[c]  = {lsu_sdram_addr[c][25:21], c[1:0], lsu_sdram_addr[c][20:0]};

// Port 4 (IMiss): fixed code bank 0
assign port_valid[4] = ic_ram_valid;
assign port_addr[4]  = {ic_ram_addr[25:21], 2'b00, ic_ram_addr[20:0]};
```

### 6.2 Demand-Over-Prefetch Priority + 64-Cycle Starvation Escape

Each port computes a 2-bit rank:
```systemverilog
esc_rank = {esc_wait_bus[idx*ESC_W +: ESC_W] >= ESC_THRESH, (idx != 3'd4)};
```
- **Normal (`esc_wait < 64`):** LSU ports (`rank = 2'b01`) outrank IMiss (`rank = 2'b00`), with `rr_ptr` breaking ties.
- **Starvation escape (`esc_wait >= 64`):** Waiting port promotes to bit 1 = `1` (`2'b10` for IMiss, beating non-escaped LSUs `2'b01`), guaranteeing bounded wait under continuous LSU storms.
- **4-word `burst4` refill:** When port 4 wins, `sdram_burst4_q <= 1'b1` holds the grant across `arb_burst_cnt = 0..3`, incrementing `sdram_addr_q[3:2]` on each `sdram_ready`.

### 6.3 NET Arbiter, Hardened TDM Phase FFs & Quiescence

- **NET arbiter:** Simple 4-core RR over `is_net[c] = lsu_sdram_valid[c] && lsu_sdram_is_net[c]`, holding `net_busy` until `net_resp`, then muxing `net_rdata` back onto `lsu_sdram_dout[c]`.
- **Hardened TDM phase FFs:** Under `USE_GF180_HARD_CELLS`, `gen_smem[0..1]` instantiate explicit `gf180mcu_fd_sc_mcu7t5v0__dffq_4` cells (`u_sp_clk_div_ff`, `u_sp_hold_clk_div_ff`) so Yosys `opt_merge` cannot collapse per-cluster TDM clocks back into `chip_core.clk_div_en`.
- **Quiescence:** `quiescent` registers `(&cores_halted) && !arb_busy && !net_busy && !ic_ram_valid && !(|lsu_sdram_valid_bus)` before crossing to the 2× clock domain.

---

## 7. Verification

- **`tb/datapath_tb.sv`:** Runs a 135-instruction 4-core SPMD + MPMD program exercising:
  - Private SMEM (`SWS`/`LWS`/`SBS`/`LHUS`), asymmetric delay loops (divergent cohorts), all 14 integer collectives (all-4 + subgroup masks `{0,1}` / `{2,3}`), per-core SDRAM bank isolation + multi-chip routing (`local_addr[25:23] -> sdram_addr[27:25]`), staggered `FENCE.I` + self-modifying code at `0x204`, and continuous cohort invariant assertions.
- **`tb/arb_starve_tb.sv`:** Forces all 5 SDRAM arbiter ports valid forever (4 continuous LSU store storms + 1 IMiss read) for 3,000 cycles; proves every port gets grants, `esc_wait[4]` actually hits `64`, and no port ever waits longer than `ESC_THRESH + 32 = 96` cycles.
- **`tb/prog_tb.sv` & `tb/prog_sdram_tb.sv`:** Generic 4-core assembly runners (`make run-prog`, `make run-prog-sdram`), including `tb/halt_quiesce.s` (`+EXPECT_HALT_PENDING`) testing halt-during-prefetch quiescence.
- **`tb/chip_e2e_tb.sv`:** Runs `e2e_prog.s` plus `make e2e-stress` (`stress_hazards.s`, `stress_stagger_net.s`, `stress_smc_fencei.s`).

---

## 8. Waveform Tour (`tb/walkthrough.vcd`)

Generate the shared E2E waveform via [walkthrough.md](walkthrough.md#1-generate-the-shared-e2e-waveform-tbwalkthroughvcd) and inspect `chip_e2e_tb.dut.u_datapath.*`:

- **4-core broadcast fetch (`358.44 – 358.69 µs`):** Watch `leader_q` drive `ic_addr` while `addr_match_q == 4'b1111` delivers each instruction to all 4 cores simultaneously.
- **Cohort split & barrier merge (`360.59 – 362.14 µs`):** During `div_loop`, watch `cohort_mask_q` (display in hex) split `0xFFFF → 0xEEE1` (`360.59 µs`, Core 0 exits) → `0xCC21` (`361.54 µs`, Core 1 exits) → `0x8421` (`361.84 µs`, all 4 solo). At `362.09 µs`, `u_collective.coll_ready = 4'b1111` releases the barrier and `cohort_mask_q` snaps back to `0xFFFF` (`362.14 µs`).
- **5-port SDRAM arbiter (`370.04 – 382.09 µs`):** Watch `arb_busy` and `arb_grant_q` round-robin across LSU ports `0..3` (and port `4` for I$ refills) as all 4 cores store to private banks `0..3`.
- **Staggered halt & quiescence (`391.69 – 412.24 µs`):** `cores_halted` steps `4'b0110` (`391.69 µs`) → `4'b0111` (`396.54 µs`) → `4'b1111` (`412.19 µs`), immediately followed by `quiescent = 1` at `412.24 µs`.
