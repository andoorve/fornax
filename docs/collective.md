# `collective.sv` — Fast 4-Core Collective Interconnect

**Source file:** `src/collective.sv`
**Clock domain:** `clk` (`clk_cpu`, 1×)

---

## 1. Purpose

Provides single-instruction hardware barriers, integer & floating-point reductions, ballots, broadcasts, and byte shuffles/scatters across any participating subset of the 4 cores (`OP_COLL = 7'h5B`).

---

## 2. Schematic

```
  From 4 Cores: inst_vld[3:0], is_coll[3:0], coll_op[0:3], coll_data[0:3], coll_meta[0:3]
        │
        ├──► COLL_CORE_ID fast path ──────────────────────────────► {30'd0, core_id} (1 cyc)
        │
        ├──► Stage 1 (Combinational, parallel with regfile rd2):
        │      • Pre-flip operands -> coll_cmp_in[0..3] (int flip / fp_key)
        │      • Parallel pairwise compares: coll_ge_01, coll_ge_23
        │      • Group mask matching -> coll_group_rdy[3:0] -> lowest lead core wins
        │      • NaN detection (nan_0..3) & identity fill (0 / -1 / -inf / +inf)
        │                          │
        │                    (posedge clk — Stage 1 -> Stage 2 Regs)
        │                          ▼
        │      coll_done_q, coll_mask_q, coll_op_q, coll_data_q[0..3],
        │      coll_src_q[0..3], coll_cmp01_q, coll_cmp23_q, nan_any_q
        │                          │
        │         ┌────────────────┴──────────────────────┐
        │         ▼ (Int / FMAX / FMIN / Shuffle)         ▼ (COLL_FADD only)
        │   Stage 2 Shared ALU                      Shared fpu #(.ENABLE_MUL(0))
        │   • Final compare (cmp01 >= cmp23)        FP_W01: r01 = d0 + d1  (2 cyc)
        │   • Balanced 4-way ADD/XOR/OR/AND         FP_W23: r23 = d2 + d3  (2 cyc)
        │   • BALLOT, ALLGATHER_B, BARRIER          FP_WFIN: fin = r01+r23 (2 cyc)
        │   • Per-core SHUFFLE / SCATTER_B          FP_DONE -> coll_ready
        │         │                                       │
        └─────────┴───────────────────► coll_rdata[0:3], coll_ready[3:0]
```

---

## 3. Group Matching & Supported Operations

Each core encodes its metadata in `rs2[5:0]` (`coll_meta[c]`):
- `coll_meta[c][3:0]`: 4-bit participating core mask (`4'b0000` is shorthand for `4'b1111`, all 4 cores).
- `coll_meta[c][5:4]`: 2-bit source/root core index (for `SHUFFLE` and `SCATTER_B`).

**Barrier firing rule:** Core `i`'s group is ready (`coll_group_rdy[i] = 1`) iff core `i` is in its own mask (`coll_eff_mask[i][i] == 1`) and **every** core `k` in `coll_eff_mask[i]` is requesting (`coll_req[k] == 1`) with the **exact same mask** (`coll_eff_mask[k] == coll_eff_mask[i]`). When two disjoint subgroups (e.g., `{0,1}` and `{2,3}`) are ready simultaneously, the lowest-numbered core leads on cycle N and the second group fires immediately on cycle N+1 (as long as `fp_free == 1`).

| Op | Code | Latency | Result |
|---|---|---|---|
| `COLL_CORE_ID` | `5'h08` | **1 cyc** | `{30'd0, core_id}` (local; no barrier wait) |
| `COLL_BARRIER` | `5'h00` | **2 cyc** | `{28'd0, coll_mask_q}` |
| `COLL_ADD` | `5'h01` | **2 cyc** | `(d0 + d1) + (d2 + d3)` (non-members filled with `0`) |
| `COLL_MAX`/`MIN`/`MAXU`/`MINU` | `5'h02/03/0A/0B` | **2 cyc** | Signed or unsigned max/min over masked cores |
| `COLL_XOR`/`OR`/`AND` | `5'h04/05/06` | **2 cyc** | Bitwise reduction (`AND` fills non-members with `0xFFFFFFFF`) |
| `COLL_BALLOT` | `5'h09` | **2 cyc** | 4-bit mask where bit `c` = `(coll_data_q[c] != 0)` |
| `COLL_ALLGATHER_B` | `5'h0C` | **2 cyc** | `{d3[7:0], d2[7:0], d1[7:0], d0[7:0]}` |
| `COLL_SHUFFLE` | `5'h07` | **2 cyc** | Per-core: `coll_data_q[coll_src_q[c]]` |
| `COLL_SCATTER_B` | `5'h0D` | **2 cyc** | Per-core: `{24'd0, coll_data_q[coll_src_q[c]][c*8 +: 8]}` |
| `COLL_FMAX` / `COLL_FMIN` | `5'h12/13` | **2 cyc** | IEEE binary32 max/min (`nan_any_q` → `0x7FC00000`; non-members `±inf`) |
| `COLL_FADD` | `5'h10` | **8 cyc** | Deterministic `(d0 + d1) + (d2 + d3)` via shared `fpu` |

---

## 4. Key Implementation Tricks

### 4.1 Unified Pre-Flipped Compare Tree (Stage 1 + Stage 2)

To avoid a 2-level 32-bit comparator chain in one cycle, Stage 1 transforms each core's local operand so a **single unsigned `>=` tree** handles signed/unsigned max/min *and* `FMAX`/`FMIN`:

```systemverilog
assign c_flip_mask    = {c_signed_cmp ^ c_min_cmp, {31{c_min_cmp}}};
assign coll_cmp_in[c] = c_fp
    ? ((coll_op[c] == `COLL_FMIN) ? ~fp_key(coll_data[c]) : fp_key(coll_data[c]))
    : (coll_data[c] ^ c_flip_mask);

assign coll_ge_01 = (coll_cmp_in[0] >= coll_cmp_in[1]);
assign coll_ge_23 = (coll_cmp_in[2] >= coll_cmp_in[3]);
```

Because `coll_cmp_in[c]` depends only on local `coll_op[c]` and `coll_data[c]` (not on `rd2`/`coll_meta` or barrier matching), `coll_ge_01` and `coll_ge_23` compute **in parallel** with `coll_group_rdy`. Stage 2 only runs one final compare (`coll_cmp01_q >= coll_cmp23_q`) and un-flips the winner (`k_best ^ flip_mask` or `fp_unkey`).

### 4.2 Deterministic `COLL_FADD` Tree

Because floating-point addition is non-associative, `collective.sv` instantiates one add-only `fpu #(.ENABLE_MUL(0))` and always evaluates `(d0 + d1) + (d2 + d3)` in fixed order (`FP_W01 → FP_W23 → FP_WFIN → FP_DONE`). Regardless of which core arrives at the barrier first, every core receives the exact same bit pattern.

### 4.3 Mismatched-Op Safety

```systemverilog
if (coll_op[i] == `COLL_CORE_ID)    coll_ready[i] = 1'b1;
else if (coll_op_q == `COLL_FADD)   coll_ready[i] = coll_done_q[i] && (fp_state_q == FP_DONE);
else                                coll_ready[i] = coll_done_q[i];
```
Gating `coll_ready` (and `SHUFFLE`/`SCATTER_B` output routing) on the **latched group op** `coll_op_q` ensures a buggy program where one core disagrees on the collective op still retires without deadlocking.

---

## 5. Verification

- **`tb/collective_tb.sv`** exercises all 17 ops and edge cases:
  - `CORE_ID` single-core & all-4.
  - All-4 `ADD`, `MAX`, `MIN`, `MAXU`, `MINU`, `BARRIER`, `BALLOT`, `ALLGATHER_B`, `SHUFFLE`, `SCATTER_B`.
  - Partial masks (`1010`, `0001`, `0101`, `0110`, `0011`) proving non-members never leak into `MAX` (negative operands), `AND` (`0xFFFFFFFF` fill), `FMIN` (NaN on non-member ignored), or `FADD` (`+inf` on non-member ignored).
  - Two disjoint groups firing concurrently (`{0,1} ADD` + `{2,3} XOR`, and `{0,1} FADD` + `{2,3} ADD`).
  - Staggered barrier arrival, mask mismatch isolation, and `is_coll` without `inst_vld` ignored.
  - **Non-associative `COLL_FADD` determinism regression:** inputs `(1e7, -1e7, 1.0, 1.0)` must produce `2.0` (`(1e7 - 1e7) + (1 + 1)`) identically whether all 4 arrive together, Core 3 arrives first, or Cores 1–2 arrive first.
- **`tb/datapath_tb.sv` & `tb/chip_e2e_tb.sv`:** Full-cluster execution of integer and FP collectives across real cores and cohort lockstep.

---

## 6. Waveform Tour (`tb/walkthrough.vcd`)

Generate the shared E2E waveform via [walkthrough.md](walkthrough.md#1-generate-the-shared-e2e-waveform-tbwalkthroughvcd) and inspect `chip_e2e_tb.dut.u_datapath.u_collective.*` (plus `u_collective.u_coll_fpu.*`):

- **Non-blocking `coll.core_id` (`358.44 µs`):** Completes immediately (`coll_ready = 4'b1111`), loading `0, 1, 2, 3` into `x1`.
- **Staggered `coll.barrier` (`360.59 – 362.09 µs`):** Cores 0, 1, 2, 3 arrive on different cycles after `div_loop`; `coll_ready = 4'b1111` fires at `362.09 µs` once the 4th core arrives, writing `0xF` to `x7` and re-merging `cohort_mask_q` to `0xFFFF`.
- **Integer reduction & ring shuffle (`366.59`, `367.54 µs`):** `coll.add` (`366.59 µs`) sums `0+1+2+3 = 6` (`x21`); `coll.shuffle` (`367.54 µs`) rotates `x3` around the 4-core ring (`x23 = 0x1111, 0x1212, 0x1313, 0x1010`).
- **Deterministic `coll.fadd` tree (`369.34 – 369.99 µs`):** Watch `u_coll_fpu` step through the fixed `(c0 + c1) + (c2 + c3)` reduction on `(1e7, -1e7, 1.0, 1.0)`, releasing all 4 cores at `369.99 µs` with exact `2.0f` (`x26 = 0x4000_0000`).
