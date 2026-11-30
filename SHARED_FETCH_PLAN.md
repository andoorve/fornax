# Shared Fetch Plan: Broadcast I$ Arbiter + Minimal Peer-Mask Cohorts

Share one 1x-clocked instruction cache and one SDRAM refill port across all
four independent cores using a lightweight broadcast arbiter (four existing
`fetch.sv` units, one 1x `icache`, 5-port SDRAM arbiter), and add a compact
**per-lane peer-mask cohort layer** (~60 lines, **20 FFs** — **31 FFs total**
across arbiter + cohorts + flush fix) so lanes executing at the same PC stay
in cycle-lockstep across asymmetric LSU/SDRAM stalls without dynamic fetch
contexts, generation/epoch tags, or collective mask-splitting. This document
is self-contained.

## 1. Execution Model

- **Four independent cores, one shared I$.** Every core retains its own
  `fetch.sv`, architectural PC, `backend.sv`, `ctlpath.sv`, `lsu.sv`, `fpu.sv`,
  and private scratchpad. There is no lockstep stall-waiting between cores
  outside the cohort layer (§2).
- **Opportunistic sharing via broadcast.** On every cycle, a small arbiter
  drives one leader core's `imem_addr` to the single 1x `icache`. When `icache`
  returns a certified word (`ic_ready`), the arbiter broadcasts `ic_dout` and
  `imem_ready[c] = 1` to **every** non-halted core whose previous-cycle
  `imem_addr` matched the served address.
- **No new deadlock or compatibility restrictions.** Because cores never block
  waiting for peers to finish an instruction, all independent-lane interleavings
  and existing software remain valid.
- **Shared instruction image.** All cores fetch from one shared SDRAM image
  (§3). Different PCs are supported; different code at the same PC per core is
  not.
- **Free barrier reconvergence.** Existing `fetch.sv` parks `imem_addr_r` at
  `want` (`barrier_pc + 4`) while stalled on `coll_ready == 0`. When a barrier
  releases, all participants unstall on the same clock edge and immediately
  issue matching `imem_addr` requests, re-entering 4-wide broadcast lockstep
  without any coupling between `collective.sv` and fetch.
- **Peer-mask cohorts with identical fetch-state invariant.** Each lane `c`
  tracks a 4-bit `cohort_mask_q[c]` of peers locked with it (reset `4'b1111`).
  Every member of a cohort is maintained in **identical `fetch.sv` state**
  (`vld_r`, `pc_r`, `imem_addr_r`, `aligned_r`), so all members enter every
  instruction on the exact same cycle.
- **Stall-waiting on ordinary instructions.** Cohort members issue the same
  instruction on the same cycle. Branches/JAL/JALR/FENCE.I/halt complete in 1
  cycle, and `fpu.sv` has fixed per-op latency (mates run the same op, hence
  the same latency), so the only source of unequal completion is `is_mem`:
  the same instruction word can be a scratchpad access on one lane and an
  SDRAM/NET access on another. Therefore a lane can **only** wait
  (`lane_done_q[c] == 1`) on `is_mem` (where `br_taken == 0` and
  `next_pc == pc + 4` always, and `fetch_stall` holds `pc_r` stable while
  waiting). No per-lane `br_taken_q` or `next_pc_q` latch is required. A
  completed lane retires **once**, masks off its own execution valid
  (`inst_vld_exec[c] = 0`), and holds `fetch_stall[c] = 1` until every live
  peer in `cohort_mask_q[c]` completes.
- **Automatic split and fetch-aligned join on release.** On release, live
  releasing lanes compare `eff_next_pc` pairwise (6 comparators). Divergent
  branches/JALRs split cleanly. Cross-cohort joins (including staggered-arrival
  barriers) assert `fetch_br_taken = 1` to `eff_next_pc` on the join edge so
  all joining `fetch.sv` units realign to identical `(vld_r=0, imem_addr_r,
  aligned_r)` — also preventing the 1-cycle `aligned_r` tail desync when the
  last barrier arriver stalls for only 1 cycle.
- **Collectives bypass cohort waiting (bounded-latency rule).** Cohort waiting
  is safe only when a peer's completion latency is bounded by hardware (SDRAM
  arbiter, scratchpad, FPU, NET RX: finite — NET RX returns the current
  register content and software polls). A collective's `coll_ready` is not:
  its group in `collective.sv` completes only when every lane in its effective
  mask — possibly in other cohorts — reaches the matching collective, which can
  depend on arbitrary software progress (e.g., lane 2 spins polling `NET RX`
  for a packet that lane 0's post-barrier `NET TX` would send, while lane 0
  cohort-waits on lane 1's barrier group `{1,2}` containing lane 2 → circular
  wait). So a lane executing `is_coll` retires on its own
  `coll_ready` and leaves its cohort; it rejoins via the next-PC partition.
  No mask-splitting, no extra decode-latch cycles, zero changes to
  `collective.sv`. The general progress restriction below still applies to
  ordinary instructions.
- **Progress restriction (explicit caveat).** Because non-collective cohort
  peers wait for each other across stalls, software must not create a
  dependency within a cohort where one lane's outstanding LSU/NET operation
  requires another lane in the same cohort to execute a subsequent instruction.

## 2. Shared 1x I$, Broadcast Arbiter, and Peer-Mask Cohort Layer

### Single 1x `icache`

- Replace the two `TDM_DUAL=1` instruction caches in `src/datapath.sv` with one
  1x-clocked `icache` (`NUM_SETS=64`, `LINE_BYTES=16`, `ADDR_WIDTH=26`,
  `TDM_DUAL=0`). Keep the two 2x-clocked TDM scratchpads (`SMEM0`, `SMEM1`)
  unchanged; remove the now-unused `ic_clk_div_ff` and `ic_hold_clk_div_ff`
  phase FFs.
- Preserve `icache.sv`'s existing skew-1 certified-ready contract: `cpu_ready_o`
  certifies `cpu_dout_o` for the `cpu_addr_i` driven on the previous `clk` edge.
- **Fix flush-during-refill race in `src/icache.sv` (`TDM_DUAL=0`).** Today,
  `flush` clears `valid0 <= '0` immediately, but an already-running `S_MREQ`
  refill still sets `valid0[p0_saved_idx] <= 1'b1` (and bypasses `pend0_valid_q`)
  on `p0_last_beat`, repopulating the cache with pre-flush data. Add a 1-bit
  `fill_aborted_q` register:
  - Set `fill_aborted_q <= 1'b1` when `flush && (state == S_MREQ)`.
  - Clear `fill_aborted_q <= 1'b0` when `state != S_MREQ` or on `p0_last_beat && ram_ready_i`.
  - Gate both the `valid0[p0_saved_idx] <= 1'b1` write and the `pend0_valid_q`
    completion bypass with `!fill_aborted_q && !flush`.
  - Drive `ic_flush = |icache_flush` into the single `icache`. A core executing
    `FENCE.I` already redirects to `pc + 4` via `fetch.sv`, and `ic_ready` stays
    low while `S_MREQ` finishes, so post-fence fetches cannot bypass an aborted
    refill. Other cores whose lookups are interrupted rewind to `want` via
    `fetch.sv`'s existing `!imem_ready` park logic.

### Broadcast arbiter (`src/datapath.sv` or small `src/shared_ifetch_arb.sv`)

State (10 FFs total):
- `leader_q` (`[1:0]`): currently selected core.
- `rr_ptr_q` (`[1:0]`): round-robin scan start cursor.
- `quantum_q` (`[1:0]`): certified deliveries completed in current quantum (0..3).
- `addr_match_q` (`[3:0]`): per-core match latched before the clock edge
  (`addr_match_q[c] <= (imem_addr[c][25:0] == ic_addr)`), replacing five 26-bit
  previous-address registers (saves 126 FFs and shortens the `ic_ready` path).

Eligibility and selection:
- A lane is eligible if it is alive and can accept a fetched word:
  `req[c] = !cores_halted[c] && (!inst_vld[c] || !stall[c])`.
- Tie `ic_halted_i = &cores_halted` (keeping `leader_q` driving its parked
  `imem_addr` when all live lanes are stalled so the next word stays certified
  at `icache` for 0-cycle wakeup).
- **Skew-1 hold rule:** keep `leader_q` unchanged whenever `req[leader_q]` is
  high and `!ic_ready` (or `icache` is in `S_MREQ`). Holding the address across
  a non-sequential switch guarantees `icache.sv`'s `p0_cont` lineage check sees
  `(cpu0_addr == pend0_q)` on the second cycle and either delivers a certified
  hit or triggers a miss refill.
- **Quantum and fairness:** advance `quantum_q` only on cycles where `ic_ready`
  is asserted for `leader_q`. When `!req[leader_q]` or (`ic_ready && quantum_q == 2'd3`),
  pick the first eligible core scanning circularly from `rr_ptr_q`, set
  `leader_q <= next_leader`, `rr_ptr_q <= next_leader + 2'd1`, and reset
  `quantum_q <= 2'd0`.
  - When all eligible cores drive the same `imem_addr` (converged hit stream),
    rotating `leader_q` produces an identical `cpu_addr_i`, preserving
    `p0_cont` with zero bubble cycles (**1 inst/core/cycle**).
  - Under divergent PCs, a 4-delivery quantum amortizes the 1-cycle skew-1
    switch penalty while bounding wait time to at most 16 certified deliveries
    for any continuously eligible core.

Broadcast response:
- Drive `ic_addr = imem_addr[leader_q][25:0]`.
- Latch `addr_match_q[c] <= (imem_addr[c][25:0] == ic_addr)` on each `clk` edge.
- For each core `c`:
  ```systemverilog
  imem_rdata[c] = ic_dout;
  imem_ready[c] = ic_ready && !cores_halted[c] && addr_match_q[c];
  ```
- Existing `fetch.sv` already gates `inst_latch_en` with `aligned_r`,
  `can_accept`, and `!branch_taken`, and rewinds to `want` whenever
  `!imem_ready`. No changes to `fetch.sv` are required.

### Peer-mask cohort state (20 FFs in `src/datapath.sv`)

Per lane `c = 0..3`:
- `cohort_mask_q[c]` (`[3:0]`): peers currently locked with lane `c` (reset
  `4'b1111`; always includes bit `c` while live).
- `lane_done_q[c]` (`1` bit): lane `c` has already retired its current `is_mem`
  instruction and is waiting for peers (reset `1'b0`).

### Once-only execution gating, split, and aligned join

1. **Execution valid gating:**
   ```systemverilog
   inst_vld_exec[c] = inst_vld[c] && !lane_done_q[c] && !cores_halted[c];
   ```
   Feed `inst_vld_exec[c]` (instead of raw `inst_vld[c]`) into `u_ctlpath`,
   `u_backend` (which already gates `u_fpu.start`), and `u_collective`. While
   `lane_done_q[c] == 1`, `reg_wen`, `lsu_req_valid`, `fpu.start`,
   `icache_flush`, and `collective` requests are all `0` — guaranteeing
   exactly-once side effects.
   Define `core_stall[c]` as `u_ctlpath`'s `stall` output (computed from
   `inst_vld_exec[c]`): `inst_vld_exec & ((is_mem & ~lsu_resp_valid) | (is_coll & ~coll_ready) | (is_fpu & fpu_busy))`.
2. **Completion and collective bypass:**
   ```systemverilog
   lane_complete_now[c] = inst_vld_exec[c] && !core_stall[c];
   lane_done_any[c]     = lane_done_q[c] || lane_complete_now[c] || cores_halted[c];
   cohort_release[c]    = (inst_vld_exec[c] && is_coll[c])
                          ? lane_complete_now[c]
                          : ((cohort_mask_q[c] & lane_done_any) == cohort_mask_q[c]);
   ```
   - Rationale: ordinary-instruction completion latency is hardware-bounded
     (SDRAM arbiter, scratchpad, FPU, NET), so waiting on a peer's current
     instruction always terminates. A collective's `coll_ready` is not
     hardware-bounded: its group completes only when every lane in its
     effective mask — possibly in other cohorts — reaches the matching
     collective (software-controlled, potentially unbounded). Waiting on it
     can form a circular wait, so `is_coll` lanes retire on their own
     `coll_ready` and are stripped from peers' `cohort_mask_q`. Disjoint-mask
     collectives at the same PC (`{0}`/`{1}`) complete on the same cycle
     anyway, so the bypass costs nothing there.
3. **Wait-state update:**
   - When `lane_complete_now[c] && !cohort_release[c]`: set `lane_done_q[c] <= 1'b1`.
   - On `cohort_release[c]`: clear `lane_done_q[c] <= 1'b0`.
   - Invariant: `lane_done_q[c]` can only be set when `core_br_taken[c] == 0`
     (asserted in simulation/SVA).
4. **Halted lanes:**
   - Latch `cores_halted[c] <= 1'b1` when `lane_complete_now[c] && is_halt[c]`.
   - `halted_next[c] = cores_halted[c] || (lane_complete_now[c] && is_halt[c])`.
   - Because `cores_halted[c]` feeds `lane_done_any[c]`, a halted lane never
     blocks peers and is stripped from all `cohort_mask_q` entries.
5. **Next-PC partition and fetch-aligned cross-cohort join (6 comparators):**
   - Release is atomic per cohort: `cohort_release[c]` requires every live
     mask-mate to be in `lane_done_any`, so all mates release on the same edge
     and cohort membership changes only at release edges. The only partial
     release is a collective-bypass exit, handled by the strip rule below
     (halt is decode-based on the shared instruction, so a cohort halts
     all-together; the halted-strip term is defensive).
   - For any releasing live lane (`releasing_live[c] = cohort_release[c] && (lane_done_q[c] || lane_complete_now[c]) && !halted_next[c]`):
     ```systemverilog
     eff_br_taken[c] = !lane_done_q[c] && core_br_taken[c];
     eff_next_pc[c]  = eff_br_taken[c] ? core_br_target[c] : (pc[c] + 32'd4);
     ```
   - Two releasing live lanes `c, k` merge into the next cohort iff they have
     the same `eff_next_pc` and compatible fetch phase:
     - **Same prior cohort** (`cohort_mask_q[c][k]`): merge iff
       `eff_next_pc[c] == eff_next_pc[k]` and `eff_br_taken[c] == eff_br_taken[k]`
       (identical fetch state already holds; no forced redirect needed).
     - **Cross-cohort join** (`!cohort_mask_q[c][k]`): merge iff
       `eff_next_pc[c] == eff_next_pc[k]` AND
       `eff_br_taken[c] == eff_br_taken[k]` AND
       `(imem_addr[c] == eff_next_pc[c]) == (imem_addr[k] == eff_next_pc[k])`.
       This matches both same-PC barrier exits (all stalled lanes parked at
       `barrier_pc + 4`, `eff_br_taken == 0`) and synchronized branches to a
       common target `T` (`eff_br_taken == 1`), while declining premature
       merges between a prefetched fall-through (`eff_br_taken == 0`) and a
       branch redirect (`eff_br_taken == 1`).
   - Flag `cross_join[c] = |(next_mask[c] & ~cohort_mask_q[c])` (true only when
     lane `c` actually merges with a lane from another cohort).
   - For any live lane `c` *not* releasing on this edge, strip bypass-released
     (collective) and halted mates to preserve disjointness:
     `cohort_mask_q[c] <= cohort_mask_q[c] & ~releasing_any & ~halted_next`.
6. **Drive `fetch.sv`:**
   ```systemverilog
   fetch_stall[c]     = !cohort_release[c];
   fetch_br_taken[c]  = cohort_release[c] && (eff_br_taken[c] || cross_join[c]);
   fetch_br_target[c] = eff_next_pc[c];
   ```
   - On a normal sequential cohort release (`eff_br_taken == 0`, `cross_join == 0`),
     `fetch_br_taken = 0` — zero bubble cycles (full 1.0 inst/core/cycle).
   - `fetch_stall = !cohort_release` subsumes the lane's own LSU/FPU/collective
     stall: release requires self-completion (`lane_complete_now` is in
     `lane_done_any`), so `core_stall == 1` implies `!cohort_release`.
   - On a cross-cohort barrier join (`cross_join == 1`), driving
     `fetch_br_taken = 1` with `fetch_br_target = eff_next_pc` resets all
     joining `fetch.sv` units identically to `(vld_r=0, pc_r=target,
     imem_addr_r=target, aligned_r=1)`, eliminating the 1-cycle `aligned_r`
     tail desync of recently rewound buses so all joining lanes share the very
     first post-join fetch. Same-cohort barrier exits need no redirect: the
     group's `coll_ready` fires on the same edge for all participants
     (`coll_done_q` broadcast), so they release and merge with zero bubble.

### Required 2-line execution-side fix (`ctlpath.sv` + `lsu.sv`)

Currently, `src/lsu.sv:62` drives `sp_we` via `sp_store_1cyc = (state == S_IDLE) && req_scratchpad && req_store` without qualifying by `req_valid`. Under cohort-waiting, a completed lane holding a scratchpad store would repeat the write every wait cycle. Qualifying `sp_store_1cyc` directly with `req_valid` while `ctlpath.sv:64` has `lsu_req_valid = inst_vld & is_mem & ~lsu_resp_valid` would create a combinational loop (`req_valid → sp_store_1cyc → resp_valid → ~lsu_resp_valid → req_valid`).

Clean 2-line fix with zero combinational loop:
1. `src/ctlpath.sv`: change `lsu_req_valid = inst_vld & is_mem & ~lsu_resp_valid;`
   to `lsu_req_valid = inst_vld & is_mem;` (`lsu.sv` already ignores `req_valid`
   outside `S_IDLE`).
2. `src/lsu.sv`: change `sp_store_1cyc = (state == S_IDLE) && req_scratchpad && req_store;`
   to `sp_store_1cyc = req_valid && (state == S_IDLE) && req_scratchpad && req_store;`.

Verify `fpu.sv` and `collective.sv`:
- `u_fpu.start` is already `inst_vld_exec & is_fpu`, and `fpu.sv` has fixed
  opcode latency so cohort peers complete FPU ops together; even if waiting ever
  occurred, `inst_vld_exec == 0` keeps `fpu` idle.
- `u_collective` receives `inst_vld_exec`; collectives bypass cohort-waiting, so
  no extra buffering or mask-splitting is required.

## 3. SDRAM Mapping, 5-Port Arbiter, Quiescence, and Physical Budget

### Fixed code bank

- Keep LSU physical mapping unchanged:
  ```systemverilog
  lsu_phys_addr = {a[25:21], c[1:0], a[20:0]};
  ```
- Map the single I$ refill port to bank 0 of every chip:
  ```systemverilog
  imiss_phys_addr = {ic_ram_addr[25:21], 2'b00, ic_ram_addr[20:0]};
  ```
  All four words of a refill burst stay in one bank at consecutive columns.
- Rationale: the single IMiss port cannot insert a per-core bank ID, so
  striping (`bank = pc[5:4]`) would require a striped loader and give every
  core partial patch access to the code image. A fixed bank 0 keeps the loader
  unchanged (one copy at physical 0x0 per chip instead of 4x replication) and
  yields a simple coherence rule. Open-row behavior is equivalent: one row
  covers 8KB of sequential code, and the single IMiss port serializes
  transactions, so there is no cross-bank overlap to exploit.
- `icache` indexes `pc[25:0]` (addresses differing only above bit 25 alias).
  Code and per-core data share SDRAM without hardware coherence: a core `c`
  store to address `a` patches instruction word `a` iff `c == 0`; stores from
  cores 1-3 land in their own bank and never reach the code image.
  Self-modifying code must complete stores, synchronize across cores, and
  execute `FENCE.I` on each reader core.

### 5-port SDRAM arbiter (`src/datapath.sv`)

- Reduce `NUM_ARB_PORTS` from 8 to 5: ports 0..3 = `LSU[0..3]`, port 4 =
  `IMiss`.
- Replace 3-bit wraparound arithmetic (`rr_ptr + p[2:0]`, `arb_grant_q + 3'd1`)
  with explicit modulo-5 wrap:
  - Scan index: `(rr_ptr + p[2:0] >= 3'd5) ? (rr_ptr + p[2:0] - 3'd5) : (rr_ptr + p[2:0])`
  - Next pointer: `(arb_grant_q == 3'd4) ? 3'd0 : (arb_grant_q + 3'd1)`
- Preserve demand-over-prefetch priority and starvation escape:
  `esc_rank = {esc_wait[idx] >= ESC_THRESH, (idx != 3'd4)}`, and
  `sdram_burst4_q <= (pick_idx == 3'd4)`.

### Halt and quiescence

- Keep per-core `halted_q` in `src/datapath.sv` unchanged.
- Update `quiescent_next` for one `ic_ram_valid`:
  ```systemverilog
  quiescent_next = (&cores_halted) && !arb_busy && !net_busy && !ic_ram_valid &&
                   !(|lsu_sdram_valid_bus);
  ```
- Host `STATUS.DONE` / `HALT` / `NET` drain semantics remain unchanged.
- Update program loaders to write one copy at physical 0x0 (drop the per-bank
  replication). Keep mailbox `PROG_END` / 28-bit `ARG0` changes as a separate,
  optional follow-up if not needed immediately.

### Physical budget

- Replacing two 2x TDM I$ instances (12 `256x8` macros) with one 1x I$ (6
  `256x8` macros) reduces total SRAM macros from **20 → 14** (8 scratchpad
  `512x8` + 6 I$ `256x8`), and removes the 2x clock path from instruction
  caches.
- Update LibreLane macro placement, PDN straps, and timing constraints for the
  single 1x `u_icache` hierarchy.

## 4. Implementation Phases and Verification

1. **Foundation (shared I$ + broadcast arbiter)**
   - Land the 1x `icache` + `fill_aborted_q` fix, 10-FF broadcast arbiter,
     5-port SDRAM arbiter, fixed code bank, and single-copy loaders. Verify
     full existing test suite and 64-cycle converged hit gate before enabling
     cohort waiting.
2. **Peer-mask cohort layer and once-only verification**
   - Apply the 2-line `ctlpath.sv`/`lsu.sv` `sp_we` fix.
   - Add the 20-FF peer-mask cohort control block in `src/datapath.sv`.
   - **Required RTL assertions and directed tests:**
     - Disjoint cohort + identical fetch-state invariants:
       - `cohort_mask_q` forms an equivalence partition over all non-halted
         lanes every cycle; halted lanes appear in no mask.
       - Whenever `cohort_mask_q[c][k] == 1`, assert `inst_vld[c] == inst_vld[k]`,
         `pc[c] == pc[k]`, `imem_addr[c] == imem_addr[k]`, and
         `u_fetch.aligned_r` match.
       - Assert `lane_done_q[c]` is never set while `core_br_taken[c] == 1`.
     - Exactly-once retirement and side effects under asymmetric stalls:
       scratchpad stores, SDRAM loads/stores, NET MMIO accesses, single- and
       multi-cycle FPU ops, and register writes (including `JALR rd=rs1`).
     - Asymmetric stall lockstep test: all 4 lanes issue `LW` to SDRAM (and
       mixed scratchpad/SDRAM/NET accesses); assert all 4 release together with
       0-cycle wakeup and achieve 100% 4-wide broadcast hits on subsequent
       compute instructions.
     - Divergence and reconvergence: nested branches, JALR, unequal loop trips,
       staggered-arrival barriers (verify `cross_join` realigns the 1-cycle
       last-arriver `aligned_r` so all joining lanes share the first
       post-barrier fetch), partial-mask and different-PC barriers, differing
       per-lane collective masks (verify `is_coll` bypass prevents the
       circular-wait case), disjoint per-lane self-masks (`{0}`/`{1}`)
       completing on the same cycle with a 0-bubble cohort resume, and
       multi-group `coll.fadd` (single shared FP FSM serializes groups —
       cohort waits bounded, then releases together).
     - Staggered `halt` from within a shared cohort and from divergent cohorts;
       verify live peers continue and `DONE` waits for all lanes + drains.
     - `FENCE.I` during active `S_MREQ`, simultaneous `FENCE.I` across a cohort,
       and synchronized self-modifying code.
3. **Benchmarks, docs, and physical config**
   - Compare with vs without the cohort layer against the 2x-TDM baseline on
     SPMD (uniform and SDRAM-backed compute tiles) and divergent workloads;
     quantify lockstep benefit vs I$ port serialization.
   - Document the intra-cohort progress restriction, shared image contract, and
     code/data aliasing rules in `ISA.md` and `HOST_IF.md`.
   - Update `librelane/` placement, PDN, and timing constraints.

## 5. Expected Files

- `src/icache.sv`: `fill_aborted_q` flush-during-refill fix (1 FF).
- `src/ctlpath.sv`, `src/lsu.sv`: 2-line loop-free `sp_we` qualification.
- `src/datapath.sv`: single 1x `icache`, 10-FF broadcast arbiter, 20-FF
  peer-mask cohort control (~60 lines), 5-port modulo-5 SDRAM arbiter, fixed
  code bank, updated `quiescent`.
- `tb/`, `scripts/`, `Makefile`: single-copy image loader + once-only
  side-effect, asymmetric-stall lockstep, staggered-barrier `aligned_r` join,
  `JALR rd=rs1`, collective-bypass, staggered-halt, and throughput/fairness
  tests.
- `ISA.md`, `HOST_IF.md`, `librelane/`: architectural contract, cohort progress
  caveat, and physical hierarchy updates.
- **Unchanged:** `src/fetch.sv`, `src/decode.sv`, `src/backend.sv`,
  `src/fpu.sv`, `src/collective.sv`.
