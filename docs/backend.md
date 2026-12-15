# `backend.sv` — Decode, Execute & Writeback Stage

**Source file:** `src/backend.sv`
**Clock domain:** `clk` (`clk_cpu`, 1×)

---

## 1. Purpose

`backend.sv` integrates the complete execute/writeback datapath of a single compute core:
- `decode` (and embedded `extend`)
- `register_file` (4-slice replicated read ports)
- `alu` (32-bit integer)
- `fpu` (`#(.ENABLE_MUL(`FPU_ENABLE_MUL))`, Zfinx single-precision FP)
- Branch condition evaluator (`BEQ`/`BNE` fast path + `BLT`/`BGE`/`BLTU`/`BGEU` via ALU)
- Dedicated `pc + imm` / `pc + 4` target address generator
- Collective operand isolation gate (`coll_data`, `coll_meta`)
- 5-way writeback mux (`ALU`, `MEM`, `PC4`, `COLL`, `FPU`)

---

## 2. Port Interface

| Port | Dir | Width | Domain | Description |
|---|---|---|---|---|
| `clk`, `rst_n` | in | 1 each | `clk_cpu` | Core clock & active-low reset (passed to `u_fpu`; `u_regfile` has no reset) |
| `inst` | in | 32 | `clk_cpu` | Instruction word from `fetch.inst` (`inst_r`) |
| `rf_rs1_rep`, `rf_rs2_rep` | in | 20 each | `clk_cpu` | 4× replicated 5-bit `rs1`/`rs2` selects from `fetch.sv` |
| `pc` | in | 32 | `clk_cpu` | PC of `inst` from `fetch.pc` (`pc_r`) |
| `reg_wen` | in | 1 | comb | Final writeback enable from `ctlpath.reg_wen` |
| `wb_sel` | in | 3 | comb | Writeback mux select from `ctlpath.wb_sel` |
| `inst_vld` | in | 1 | comb | `inst_vld_exec` from `datapath.sv`; gates `u_fpu.start` |
| `lsu_resp_data` | in | 32 | comb | Load return word from `lsu.resp_data` |
| `coll_rdata` | in | 32 | comb | Collective return word from `collective.rdata[c]` |
| `funct3`, `reg_wen_dec`, `is_*`, `coll_op`, `is_fpu`, `is_halt` | out | various | comb | Decoded control flags to `ctlpath`, `lsu`, `collective`, `datapath` |
| `coll_data` | out | 32 | comb | `is_coll ? rd1 : 32'd0` → `collective.data[c]` |
| `coll_meta` | out | 6 | comb | `is_coll ? rd2[5:0] : 6'd0` → `collective.meta[c]` (`[3:0]` mask, `[5:4]` root) |
| `fpu_busy`, `fpu_done` | out | 1 each | comb/`clk_cpu` | FPU stall & retire handshake to `ctlpath` |
| `alu_zero` | out | 1 | comb | `!br_cond_true` to `ctlpath` |
| `branch_target` | out | 32 | comb | Redirect PC to `fetch.branch_target` |
| `lsu_addr`, `lsu_wdata` | out | 32 each | comb | Effective address (`alu_result`) and store data (`rd2`) to `lsu` |

---

## 3. Schematic

```
  inst ──► [ decode + extend ] ──► reg_d, imm, alu_ctrl, fpu_op, coll_op, is_*
  rf_rs1_rep, rf_rs2_rep ──┐
                           ▼
                   ┌───────────────┐
  wb_data ────────►│ register_file │──► rd1, rd2
  reg_wen ────────►└───────┬───────┘
                           │
     ┌─────────────────────┼──────────────────┬────────────────────────┬──────────────────┐
     ▼ (rd1/pc, rd2/imm)   ▼ (rd1 == rd2)     ▼ (rd2)                  ▼ (rd1, rd2)       ▼ (is_coll?)
  ┌─────┐              ┌────────┐         lsu_wdata                ┌───────┐         ┌───────────┐
  │ alu │              │ br_eq  │                                  │  fpu  │         │ coll gate │
  └──┬──┘              └───┬────┘                                  │(Zfinx)│         │ coll_data │
     │ alu_result          │                                       └───┬───┘         │ coll_meta │
     ├──► BLT/BGE/U ([0]) ─┼──► br_cond_true ──► alu_zero = !cond      │             └───────────┘
     ├──► lsu_addr         │                                           │ fpu_result
     ├──► JALR {res[31:1],0}                                           │
     │    (with pc+imm, pc+4, pc) ──► branch_target                    │
     ▼                                                                 ▼
   ┌────────────────────────────────────────────────────────────────────────┐
   │  5-Way Writeback Mux (wb_sel):                                         │
   │    ALU (default) | MEM (lsu_resp_data) | PC4 | COLL (coll_rdata) | FPU │──► wb_data
   └────────────────────────────────────────────────────────────────────────┘
```

---

## 4. Deep RTL & Corner-Case Analysis

### 4.1 `BEQ`/`BNE` Fast-Path Comparator vs Shared `BLT`/`BGE` Comparator

```systemverilog
logic br_eq;
assign br_eq = (rd1 == rd2);

always_comb begin
  case (funct3)
    `F3_BRANCH_BEQ:  br_cond_true = br_eq;
    `F3_BRANCH_BNE:  br_cond_true = !br_eq;
    `F3_BRANCH_BLT:  br_cond_true = alu_result[0];
    `F3_BRANCH_BGE:  br_cond_true = !alu_result[0];
    `F3_BRANCH_BLTU: br_cond_true = alu_result[0];
    `F3_BRANCH_BGEU: br_cond_true = !alu_result[0];
    default:         br_cond_true = 1'b0;
  endcase
end

assign alu_zero = !br_cond_true;
```

- **Why `BEQ`/`BNE` bypass the ALU:** Originally `BEQ`/`BNE` checked `alu_result == 32'd0` after `ALU_CTRL_SUB`. That put a 32-bit carry-propagate subtractor + 12:1 ALU mux + 32-input NOR on the branch-redirect critical path (`rf → alu → ctlpath → cohort → fetch`). Replacing it with a direct XNOR+AND tree `rd1 == rd2` shaves ~2.5 ns off the 40 MHz critical path.
- **Why `BLT`/`BGE`/`BLTU`/`BGEU` still share the ALU:** `decode.sv` sets `alu_ctrl = SLT` or `SLTU` for magnitude branches, so `alu_result[0]` already holds the exact comparison bit without duplicating a 32-bit magnitude comparator.
- **Formal proof:** `formal/opt_equiv.sby` proves bit-exact equivalence between `br_eq` and `(alu_result == 0)` under `decode.sv` + `alu.sv`.
- **Reserved `funct3` (`3'h2`, `3'h3`):** `default: br_cond_true = 1'b0` ensures reserved branch encodings are never taken.

### 4.2 Redirect Target Mux (`branch_target`)

```systemverilog
assign pc_plus_imm   = pc + imm;
assign pc_plus_4     = pc + 32'd4;
assign branch_target = is_halt    ? pc :
                       is_fence_i ? pc_plus_4 :
                       is_jalr    ? {alu_result[31:1], 1'b0} : pc_plus_imm;
```

| Instruction | `branch_target` | Why |
|---|---|---|
| `HALT` | `pc` | Parks fetch bus at halt PC; stops speculative prefetch past end of code |
| `FENCE.I` | `pc + 4` | Flushes the speculatively fetched instruction behind `FENCE.I` so it refetches post-invalidation |
| `JALR` | `{alu_result[31:1], 1'b0}` | Clears bit 0 per RV32I spec (`(rs1 + imm) & ~1`) |
| `BRANCH` (taken) / `JAL` | `pc + imm` | Dedicated adder in parallel with `alu` |

### 4.3 Collective Operand Isolation Gate
```systemverilog
assign coll_data = is_coll ? rd1 : 32'd0;
assign coll_meta = is_coll ? rd2[5:0] : 6'd0;
```
Without this gate, every non-collective instruction's `rd1`/`rd2` toggles would propagate into the chip-wide 4-core `collective.sv` reduction tree (wasting dynamic power and creating false multi-core timing paths from `register_file` into `collective`).

### 4.4 Zfinx FPU Start Qualification
`u_fpu.start` is driven by `inst_vld & is_fpu` (where `inst_vld` is `datapath.sv`'s `inst_vld_exec`). If a core finishes a multi-cycle FP op ahead of cohort peers, `datapath.sv` drops `inst_vld_exec` to `0` on the next cycle so `u_fpu` never spuriously restarts the same FP instruction while waiting on the cohort.

---

## 5. Verification

- **`tb/backend_tb.sv`**: End-to-end tests of `backend` (`decode` + `extend` + `register_file` + `alu` + `fpu`):
  1. Integer ops (`ADDI`, `LUI`, `ADD`, `AUIPC`) and register readback.
  2. Memory address/data generation (`SW`, `LW` via `WB_SEL_MEM`).
  3. Jump targets (`JAL`, `JALR` bit-0 clearing + `PC+4` link writeback), `FENCE.I` (`pc+4`), and `HALT` (`pc`).
  4. `OP_COLL` (`COLL_ADD`, `COLL_SCATTER_B`), verifying `coll_data`, `coll_meta`, `WB_SEL_COLL`, and `x0` write protection.
  5. All 6 branch conditions (`BEQ`, `BNE`, `BLT`, `BGE`, `BLTU`, `BGEU`) plus reserved `funct3 = 3'h2` not-taken check using negative (`0xDEAD_BEEF`) vs positive (`100`) operands.
  6. Zfinx FP execution through real `u_fpu`: 1-cycle (`fsgnj`, `fmin`, `fmax`, `feq`, `flt`, `fle`, NaN propagation), 2-cycle (`fadd`, `fsub`, `fcvt.s.w`, `fcvt.w.s`), 5-cycle (`fmul` under `FPU_HW_MUL`), and back-to-back dependent `fadd` chains verifying the no-forwarding contract.
- **`formal/opt_equiv.sby`**: Proves `BEQ`/`BNE` `br_eq` bypass equivalence.

---

## 6. Waveform Tour (`tb/walkthrough.vcd`)

Generate the shared E2E waveform via [walkthrough.md](walkthrough.md#1-generate-the-shared-e2e-waveform-tbwalkthroughvcd) and inspect `chip_e2e_tb.dut.u_datapath.gen_core[0].u_backend.*` alongside the mirrored register wires `chip_e2e_tb.g_vcd_core[0..3].g_vcd_reg[1..31].x`:

- **1-cycle decode + execute + writeback (`358.44 – 358.69 µs`):** Watch `x1` (`coll.core_id` = `0..3`), `x2` (`addi` = `0x10..0x13`), and `x3` (`slli` + `or` = `0x1010..0x1313`) update on consecutive `clk_cpu` edges with no forwarding stalls.
- **Branch/jump link writeback (`358.69 – 360.14 µs`):** `jal x4, sub_fn` latches return address `0x0000_0014` into `x4` on all 4 cores; `sub_fn` computes `x5 = 0x11..0x14` and returns via `jalr`.
