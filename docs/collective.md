# `collective.sv` — Fast 4-Core Collective Interconnect

**Source file:** `src/collective.sv`
**Clock domain:** `clk` (`clk_cpu`, 1×)

---

## 1. The Big Idea

`collective.sv` executes hardware barriers, integer & FP reductions, ballots, broadcasts, and byte shuffles/scatters across any participating subset of the 4 cores in a **single instruction** (`OP_COLL = 7'h5B`).

To meet 40 MHz timing without a deep 2-level 32-bit comparator chain across all 4 cores in one cycle, it splits every collective into **2 pipeline stages**:
- **Stage 1 (combinational, before barrier commit):** Each core locally pre-transforms its own `rs1` (`coll_cmp_in[c]`), runs two pairwise 32-bit compares (`0 vs 1` and `2 vs 3`) *in parallel* with barrier mask matching, and latches the pair winners + all 4 operands into `*_q` registers on the cycle the group matches.
- **Stage 2 (combinational, 1 cycle later):** Runs only **one** final 32-bit compare (`coll_cmp01_q >= coll_cmp23_q`) or balanced 4-way ALU op, and asserts `coll_ready = coll_done_q`.
- *(Exceptions: `COLL_CORE_ID` returns `{30'd0, core_id}` locally in 1 cycle; `COLL_FADD` runs a 6-cycle sequential FP tree on one shared add-only `fpu` after Stage 1, totaling 8 cycles.)*

---

## 2. Parameters & Port Interface

| Parameter | Default | Constraint |
|---|---|---|
| `NUM_CORES` | `4` | Fixed at `4` (`$fatal` check in `initial`) |

| Port | Dir | Width | Domain | Reset | Description |
|---|---|---|---|---|---|
| `clk`, `rst_n` | in | 1 each | `clk_cpu` | — | Core clock & synchronous active-low reset |
| `inst_vld`, `is_coll` | in | 4 each | comb | — | Per-core `inst_vld_exec` and `OP_COLL` decode flag |
| `coll_op`, `coll_data`, `coll_meta` | in | 4×5 / 4×32 / 4×6 | comb | — | Per-core opcode, `rd1`, and `rd2[5:0]` (`[3:0]` mask, `[5:4]` root) |
| `coll_rdata`, `coll_ready` | out | 4×32 / 4 | comb/`clk_cpu` | `0` | Per-core result and 1-cycle retire handshake |

---

## 3. Block-by-Block Annotated RTL Walkthrough (`src/collective.sv`)

### 3.1 Per-Core Pre-Flip & Parallel Pairwise Compares (Stage 1)

```systemverilog
  for (c = 0; c < NUM_CORES; c++) begin : gen_coll_meta
    assign c_fp         = (coll_op[c] == `COLL_FMAX) || (coll_op[c] == `COLL_FMIN);
    assign c_signed_cmp = (coll_op[c] == `COLL_MAX)  || (coll_op[c] == `COLL_MIN);
    assign c_min_cmp    = (coll_op[c] == `COLL_MIN)  || (coll_op[c] == `COLL_MINU);
    assign c_flip_mask  = {c_signed_cmp ^ c_min_cmp, {31{c_min_cmp}}};
    assign coll_cmp_in[c] = c_fp ?
        ((coll_op[c] == `COLL_FMIN) ? ~fp_key(coll_data[c]) : fp_key(coll_data[c])) :
        (coll_data[c] ^ c_flip_mask);

    assign coll_eff_mask[c] = (coll_meta[c][3:0] == 4'b0000) ? 4'b1111 : coll_meta[c][3:0];
    assign coll_src_core[c] = coll_meta[c][5:4];
    assign coll_req[c]      = inst_vld[c] && is_coll[c] && (coll_op[c] != `COLL_CORE_ID) && !coll_done_q[c];
  end

  assign coll_ge_01 = (coll_cmp_in[0] >= coll_cmp_in[1]);
  assign coll_ge_23 = (coll_cmp_in[2] >= coll_cmp_in[3]);
```
- **Why this is fast:** `coll_cmp_in[c]` depends *only* on local `coll_op[c]` and `coll_data[c]` — NOT on `rd2`/`coll_meta` or barrier matching! So `coll_ge_01` and `coll_ge_23` compute **in parallel** with `coll_group_rdy` instead of serially after it.
- **Why `!coll_done_q[c]` is in `coll_req[c]`:** On the Stage-2 cycle when a core is retiring (`coll_done_q[c] == 1`), `inst_vld[c]` is still `1` — `!coll_done_q[c]` stops that core from immediately re-triggering Stage 1 for the same instruction!

### 3.2 Group Mask Matching, Lead Priority & Mismatched-Op Ready Gate

```systemverilog
  for (int i = 0; i < NUM_CORES; i++) begin
    if (coll_req[i] && coll_eff_mask[i][i]) begin
      coll_group_rdy[i] = 1'b1;
      for (int k = 0; k < NUM_CORES; k++) begin
        if (coll_eff_mask[i][k] && (!coll_req[k] || (coll_eff_mask[k] != coll_eff_mask[i])))
          coll_group_rdy[i] = 1'b0;
      end
    end else coll_group_rdy[i] = 1'b0;
  end
```
- Core `i`'s group fires iff `i` is in its own mask (`coll_eff_mask[i][i]`) AND every member `k` in its mask is requesting with the **exact same mask**.
- If two disjoint groups (e.g., `{0,1}` and `{2,3}`) are ready simultaneously, priority picks lowest core (`0 > 1 > 2 > 3`) when `fp_free == 1`, and the second group fires immediately on the next cycle.
- **Deadlock immunity on mismatched ops:** `coll_ready[i]` checks the **latched group op `coll_op_q`** (`(coll_op_q == COLL_FADD) ? (coll_done_q[i] && fp_state_q == FP_DONE) : coll_done_q[i]`), so a buggy member whose local op disagrees with the lead core never deadlocks waiting for an FP FSM that never started.

### 3.3 Stage-1 Latch & `COLL_FADD` Sequential FSM (`always_ff`)

```systemverilog
  assign fill_val = (coll_active_op == `COLL_AND) ? 32'hFFFFFFFF : fp_fill(coll_active_op);
  assign sel_c0   = coll_active_mask[0] && (!coll_active_mask[1] || coll_ge_01);
  assign sel_c2   = coll_active_mask[2] && (!coll_active_mask[3] || coll_ge_23);
```
- When `|coll_group_rdy && fp_free`:
  - Latches `coll_done_q <= coll_active_mask`, `coll_mask_q <= coll_active_mask`, `coll_op_q <= coll_active_op`.
  - Latches pair winners `coll_cmp01_q` / `coll_cmp23_q` (masking out non-members via `sel_c0` / `sel_c2`!).
  - Fills non-member `coll_data_q[k]` slots with the op's identity (`0xFFFF_FFFF` for `AND`, `-inf` for `FMAX`, `+inf` for `FMIN`, `0` for `ADD`/`XOR`/`OR`/`FADD`/`BALLOT`).
  - Sets `fp_state_q <= (coll_active_op == COLL_FADD) ? FP_W01 : FP_IDLE`.
- While `fp_busy` (`FP_W01 → FP_W23 → FP_WFIN → FP_DONE`), Stage-1 registers are held steady while one shared `fpu #(.ENABLE_MUL(0))` executes `(d0 + d1)`, then `(d2 + d3)`, then `(r01 + r23)` in **fixed deterministic order** (2 cycles each + 1 Stage-1 + 1 `FP_DONE` = **8 cycles total**).

### 3.4 Stage-2 Shared ALU & Per-Core Output Routing (`always_comb`)

```systemverilog
  ge_final = (coll_cmp01_q >= coll_cmp23_q);
  sel_01   = (|coll_mask_q[1:0]) && (!(|coll_mask_q[3:2]) || ge_final);
  k_best   = sel_01 ? coll_cmp01_q : coll_cmp23_q;
```
- Evaluates the single final compare (`k_best ^ flip_mask`, or `nan_any_q ? FP_CANON_NAN : fp_unkey(...)` for `FMAX`/`FMIN`) or balanced 4-way `ADD`/`XOR`/`OR`/`AND`/`BALLOT`/`ALLGATHER_B`.
- Per-core output mux routes `COLL_CORE_ID` (`{30'd0, i[1:0]}`), `COLL_SHUFFLE` (`coll_data_q[coll_src_q[i]]`), and `COLL_SCATTER_B` (`{24'd0, coll_data_q[coll_src_q[i]][i*8 +: 8]}`), falling back to `coll_shared_res` if a member's local op mismatched `coll_op_q`.

---

## 4. Deep Worked Example: Signed `COLL_MIN` on `(-5, +3, -10, +1)`

- `c_signed_cmp = 1, c_min_cmp = 1` → `flip_mask = 32'h7FFF_FFFF` (flips bits `[30:0]` while keeping sign bit `[31]`, mapping `-2^31 → 0xFFFF_FFFF` and `+2^31-1 → 0x0000_0000`).
- **Stage 1 pre-flip:** `-5 (0xFFFF_FFFB) → 0x8000_0004`; `+3 → 0x7FFF_FFFC`; `-10 (0xFFFF_FFF6) → 0x8000_0009` *(largest unsigned!)*; `+1 → 0x7FFF_FFFE`.
- **Stage 1 compares:** `coll_ge_01 = 1` → `coll_cmp01_q <= 0x8000_0004` (`-5`); `coll_ge_23 = 1` → `coll_cmp23_q <= 0x8000_0009` (`-10`).
- **Stage 2:** `ge_final = (0x8000_0004 >= 0x8000_0009) = 0` → `k_best = 0x8000_0009` → un-flip `0x8000_0009 ^ 0x7FFF_FFFF = 0xFFFF_FFF6 = -10`!

---

## 5. Verification & Waveform Tour

- **`tb/collective_tb.sv`**: All 17 ops, partial masks (`1010`, `0001`, `0101`, `0110`, `0011`), concurrent disjoint groups, staggered arrival, mask mismatch isolation, `inst_vld = 0` suppression, and non-associative `COLL_FADD` determinism `(1e7, -1e7, 1.0, 1.0) == 2.0`.
- **`formal/collective.sby`**: Unbounded proof of group-match safety, non-member isolation, and deadlock freedom.

### Waveform Tour (`tb/walkthrough.vcd`)
Inspect `chip_e2e_tb.dut.u_datapath.u_collective.*` (plus `u_coll_fpu.*`):
- **`coll.core_id` (`358.44 µs`):** Immediate `coll_ready = 4'b1111`.
- **Staggered `coll.barrier` (`360.59 – 362.09 µs`):** Fires at `362.09 µs`, re-merging `cohort_mask_q` to `0xFFFF`.
- **`coll.add` (`366.59 µs`), `coll.shuffle` (`367.54 µs`), `coll.fadd` (`369.34 – 369.99 µs`):** Fixed `(c0+c1)+(c2+c3)` returns exact `2.0f` (`0x4000_0000`).
