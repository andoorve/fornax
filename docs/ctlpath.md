# `ctlpath.sv` — Core Control Path

**Source file:** `src/ctlpath.sv`
**Clock domain:** Purely combinational

---

## 1. Purpose

`ctlpath.sv` is the central combinational control-flow and commit gate for one core. It combines `inst_vld` (actually `inst_vld_exec` from `datapath.sv`'s cohort layer), decoded instruction flags, and multi-cycle completion handshakes (`lsu_resp_valid`, `coll_ready`, `fpu_busy`, `fpu_done`, `alu_zero`) into the 6 core control outputs: `stall`, `branch_taken`, `icache_flush`, `reg_wen`, `wb_sel`, and `lsu_req_valid`.

---

## 2. Port Interface

| Port | Dir | Width | Source / Destination | Description |
|---|---|---|---|---|
| `inst_vld` | in | 1 | `datapath` (`inst_vld_exec`) | `1` when core has a valid, unretired instruction in EX (dropped to `0` while waiting on cohort peers) |
| `funct3` | in | 3 | `backend` | Unused (`_unused_ok`); kept for interface symmetry |
| `reg_wen_dec` | in | 1 | `backend` (`decode.reg_wen`) | Decoded register-write intent |
| `is_branch` | in | 1 | `backend` | `OP_BRANCH` |
| `is_jal`, `is_jalr` | in | 1 each | `backend` | Unconditional jumps |
| `is_load`, `is_store` | in | 1 each | `backend` | Memory ops (SDRAM, NET MMIO, or scratchpad) |
| `is_fence_i` | in | 1 | `backend` | `FENCE.I` |
| `is_coll` | in | 1 | `backend` | `OP_COLL` |
| `coll_ready` | in | 1 | `collective` | `1` on the cycle the collective completes for this core |
| `is_fpu` | in | 1 | `backend` | Whitelisted `OP_FP` |
| `fpu_busy` | in | 1 | `backend` (`fpu.busy`) | `1` while multi-cycle FP op is in flight (not yet on final cycle) |
| `fpu_done` | in | 1 | `backend` (`fpu.done`) | `1` on the retiring cycle of any FP op (combinational on 1-cycle ops) |
| `alu_zero` | in | 1 | `backend` | `!br_cond_true` (`0` = branch condition met) |
| `is_halt` | in | 1 | `backend` | Exact `32'h0000_007B` |
| `lsu_req_ready`, `lsu_busy` | in | 1 each | `lsu` | Unused (`_unused_ok`); completion is tracked solely via `lsu_resp_valid` |
| `lsu_resp_valid` | in | 1 | `lsu` | `1` on the retiring cycle of a load or store (combinational on 1-cycle scratchpad store) |
| `stall` | out | 1 | `datapath` cohort → `fetch` | Holds `fetch` while waiting for LSU, collective, or FPU |
| `branch_taken` | out | 1 | `datapath` cohort → `fetch` | Redirects `fetch` to `backend.branch_target` |
| `icache_flush` | out | 1 | `datapath` → `icache` | Invalidates all 256 I$ valid bits on `FENCE.I` |
| `reg_wen` | out | 1 | `backend` → `register_file` | Commits `wb_data` into `registers[reg_d]` on `posedge clk_cpu` |
| `wb_sel` | out | 3 | `backend` | Selects `WB_SEL_ALU / MEM / PC4 / COLL / FPU` |
| `lsu_req_valid` | out | 1 | `lsu` | Launches memory request (`inst_vld & is_mem`) |

---

## 3. Schematic & Exact Equations

```
  inst_vld (inst_vld_exec) ──┐
  is_branch, alu_zero     ───┼──► branch_taken  ──► datapath cohort -> fetch
  is_jal, is_jalr         ───┤
  is_fence_i              ───┼──► icache_flush  ──► datapath -> icache
  is_halt                 ───┤
                             │
  is_load, is_store       ───┼──► lsu_req_valid ──► lsu
  lsu_resp_valid          ───┼──► stall         ──► datapath cohort
  is_coll, coll_ready     ───┤
  is_fpu, fpu_busy/done   ───┼──► reg_wen       ──► backend -> register_file
  reg_wen_dec             ───┴──► wb_sel[2:0]   ──► backend WB mux
```

```systemverilog
assign is_mem        = is_load | is_store;
assign take_branch   = is_branch & ~alu_zero;

assign stall         = inst_vld & ((is_mem & ~lsu_resp_valid) |
                                   (is_coll & ~coll_ready)    |
                                   (is_fpu & fpu_busy));

assign branch_taken  = inst_vld & (take_branch | is_jal | is_jalr | is_fence_i | is_halt);
assign icache_flush  = inst_vld & is_fence_i;
assign lsu_req_valid = inst_vld & is_mem;

assign reg_wen       = inst_vld & reg_wen_dec &
                       (is_mem  ? lsu_resp_valid :
                        is_coll ? coll_ready     :
                        is_fpu  ? fpu_done       : 1'b1);
```

### Truth Table by Instruction Class (when `inst_vld = 1`)

| Class | `stall` | `branch_taken` | `icache_flush` | `lsu_req_valid` | `reg_wen` | `wb_sel` |
|---|---|---|---|---|---|---|
| Bubble (`inst_vld = 0`) | `0` | `0` | `0` | `0` | `0` | *(don't care)* |
| ALU / `LUI` / `AUIPC` | `0` | `0` | `0` | `0` | `reg_wen_dec` | `WB_SEL_ALU` |
| `BRANCH` | `0` | `~alu_zero` | `0` | `0` | `0` | `WB_SEL_ALU` |
| `JAL` / `JALR` | `0` | `1` | `0` | `0` | `1` | `WB_SEL_PC4` |
| `LOAD` / `LOAD_S` | `~lsu_resp_valid` | `0` | `0` | `1` | `lsu_resp_valid` | `WB_SEL_MEM` |
| `STORE` / `STORE_S` | `~lsu_resp_valid` | `0` | `0` | `1` | `0` | `WB_SEL_ALU` |
| `FENCE.I` | `0` | `1` | `1` | `0` | `0` | `WB_SEL_ALU` |
| `HALT` | `0` | `1` | `0` | `0` | `0` | `WB_SEL_ALU` |
| `OP_COLL` | `~coll_ready` | `0` | `0` | `0` | `reg_wen_dec & coll_ready` | `WB_SEL_COLL` |
| `OP_FP` | `fpu_busy` | `0` | `0` | `0` | `reg_wen_dec & fpu_done` | `WB_SEL_FPU` |

---

## 4. Deep RTL & Corner-Case Analysis

### 4.1 Why `lsu_req_valid` Is Intentionally NOT Gated by `~lsu_resp_valid`
For a 1-cycle scratchpad store (`SBS`/`SHS`/`SWS`), `lsu.sv` drives `resp_valid` combinationally in the very same cycle:
```
sp_store_1cyc = req_valid && (state == S_IDLE) && req_scratchpad && req_store
resp_valid    = ... | sp_store_1cyc
```
If `ctlpath.sv` wrote `lsu_req_valid = inst_vld & is_mem & ~lsu_resp_valid`, that would form a zero-delay **combinational oscillation loop**:
`lsu_req_valid (1) → sp_store_1cyc (1) → lsu_resp_valid (1) → lsu_req_valid (0) → ...`

Instead, `lsu_req_valid = inst_vld & is_mem` stays loop-free, and two invariants prevent double-firing:
1. For multi-cycle ops (SDRAM, NET, scratchpad loads), `lsu.sv` only samples `req_valid` in `S_IDLE`, ignoring it while in `S_SP_LOAD`/`S_SDRAM_WAIT`/`S_NET_WAIT`/`S_SP_RESP`.
2. For 1-cycle scratchpad stores, if this core finishes ahead of cohort peers and must wait on them, `datapath.sv` sets `cohort_done[c] <= 1` on the retiring edge, which drops `inst_vld_exec = inst_vld & ~cohort_done[c]` to `0` on the next cycle — so `lsu_req_valid` drops to `0` and the store never replays.

### 4.2 Multi-Cycle Retire Timing Diagram (e.g., 2-Cycle `FADD.S` or Multi-Cycle `LW`)

```
  clk_cpu        : ───┐   ┌───┐   ┌───┐   ┌───┐
                      └───┘   └───┘   └───┘   └───
  inst_r         :    │     FADD.S x3,x1,x2   │ next inst │
  inst_vld       :    │ 1             │ 1     │ 1         │
  fpu_busy       :    │ 1 (cycle 1)   │ 0     │ 0         │
  fpu_done       :    │ 0             │ 1     │ 0         │
  stall          :    │ 1 (hold IF)   │ 0     │ 0         │
  reg_wen        :    │ 0             │ 1     │ ...       │
                                      ▲
                      retiring edge: write x3 & advance fetch
```

### 4.3 `wb_sel` Priority Order
`is_coll`, `is_fpu`, `is_load`, and `is_jal | is_jalr` are mutually exclusive in `decode.sv`, so the `if / else if` chain in `wb_sel` is strictly a 1-hot priority encoder with `WB_SEL_ALU` as default.

### 4.4 `FENCE.I` & `HALT` Both Assert `branch_taken = 1`
Neither `FENCE.I` nor `HALT` stalls; both pulse `branch_taken = 1` for one cycle:
- On `FENCE.I`, `icache_flush = 1` clears all 256 I$ tag valid bits and `branch_target = pc + 4` discards the speculatively fetched instruction behind `FENCE.I` so it is refetched from SDRAM.
- On `HALT`, `branch_target = pc` parks `fetch` at the halt PC while `datapath.sv` latches `core_halted[c] <= 1` (preventing any further fetch or cohort participation).

---

## 5. Verification

- **`tb/ctlpath_tb.sv`**: Exhaustively tests all 10 instruction classes and bubble suppression (`inst_vld = 0`):
  1. Bubble kills all side effects even with `reg_wen_dec`, `is_jal`, `is_load` high.
  2. ALU op, branch taken vs not-taken, `JAL`, `JALR`.
  3. Load wait (`lsu_resp_valid = 0`) vs load done (`lsu_resp_valid = 1`, verifying `lsu_req_valid` remains `1` loop-free).
  4. Store wait vs store done.
  5. `FENCE.I` (`branch_taken = 1`, `icache_flush = 1`) and `FENCE.I` bubble.
  6. Collective bubble, wait (`coll_ready = 0`), ready (`coll_ready = 1`), and `reg_wen_dec = 0`.
  7. FPU wait (`busy=1, done=0`), done (`busy=0, done=1`), simultaneous `busy=1, done=1`, and bubble.
  8. `HALT` (`branch_taken = 1, stall = 0, reg_wen = 0`) and `HALT` bubble.
