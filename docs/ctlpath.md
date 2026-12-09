# `ctlpath.sv` — Core Control Path

**Source file:** `src/ctlpath.sv`
**Clock domain:** Purely combinational

---

## 1. Purpose

`ctlpath.sv` translates decoded flags and completion handshakes (`lsu_resp_valid`, `coll_ready`, `fpu_busy`, `fpu_done`, `alu_zero`) into the 6 core control outputs: `stall`, `branch_taken`, `icache_flush`, `reg_wen`, `wb_sel`, and `lsu_req_valid`.

---

## 2. Schematic & Control Equations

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

### Exact Equations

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
| Bubble (`inst_vld = 0`) | `0` | `0` | `0` | `0` | `0` | — |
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

## 3. Subtle Design Invariant: Why `lsu_req_valid` Is Unqualified

Notice `lsu_req_valid = inst_vld & is_mem` is **intentionally not gated by `~lsu_resp_valid`**:
- For a 1-cycle scratchpad store (`SBS`/`SHS`/`SWS`), `lsu.sv` drives `resp_valid` combinationally from `sp_store_1cyc = req_valid && (state == S_IDLE) && req_scratchpad && req_store`.
- Adding `& ~lsu_resp_valid` in `ctlpath.sv` would create a zero-delay **combinational oscillation loop**: `lsu_req_valid → sp_store_1cyc → lsu_resp_valid → ~lsu_req_valid`.
- Instead, `lsu.sv` only accepts new requests in `S_IDLE`, and `datapath.sv` drops `inst_vld_exec` (`inst_vld` into `ctlpath`) on the very next cycle if the lane retires early and waits on cohort peers — so scratchpad stores never double-fire.

---

## 4. Verification

- **`tb/ctlpath_tb.sv`** checks all 10 instruction classes and bubble suppression:
  1. Bubble (`inst_vld = 0`) kills all side effects even with `reg_wen_dec`, `is_jal`, `is_load` high.
  2. ALU op, branch taken vs not-taken, `JAL`, `JALR`.
  3. Load wait (`lsu_resp_valid = 0`) vs load done (`lsu_resp_valid = 1`, verifying `lsu_req_valid` remains `1` loop-free).
  4. Store wait vs store done.
  5. `FENCE.I` (`branch_taken = 1`, `icache_flush = 1`) and `FENCE.I` bubble.
  6. Collective bubble, wait (`coll_ready = 0`), ready (`coll_ready = 1`), and `reg_wen_dec = 0`.
  7. FPU wait (`busy=1, done=0`), done (`busy=0, done=1`), simultaneous `busy=1, done=1`, and bubble.
  8. `HALT` (`branch_taken = 1, stall = 0, reg_wen = 0`) and `HALT` bubble.
