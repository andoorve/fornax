# `backend.sv` — Decode, Execute & Writeback Stage

**Source file:** `src/backend.sv`
**Clock domain:** `clk` (`clk_cpu`, 1×)

---

## 1. Purpose

`backend.sv` wires together the datapath of a single compute core:
- `decode` (and its embedded `extend`)
- `register_file`
- `alu`
- `fpu` (`#(.ENABLE_MUL(`FPU_ENABLE_MUL))`)
- Branch condition decode (off `alu_result`) & target address generator
- Collective operand isolation gate
- 5-way writeback mux

---

## 2. Schematic

```
  inst ──► [ decode ] ──► reg_s1, reg_s2, reg_d, imm, alu_ctrl, fpu_op, is_*
                                 │
                                 ▼
                         ┌───────────────┐
  wb_data ──────────────►│ register_file │──► rd1, rd2
  reg_wen ──────────────►└───────┬───────┘
                                 │
        ┌────────────────────────┼────────────────────────────┬──────────────────┐
        ▼ (rd1/pc, rd2/imm)      │                            ▼ (rd1, rd2)       ▼ (is_coll?)
  ┌───────────┐                  │                    ┌───────────────┐   ┌─────────────┐
  │    alu    │                  │                    │  fpu (Zfinx)  │   │ coll gate   │
  └─────┬─────┘                  │                    │ start=vld&fpu │   │ coll_data   │
        │ alu_result             ▼                    └───────┬───────┘   │ coll_meta   │
        ├──► Branch Cond (==0 / [0]) ──► alu_zero             │           └─────────────┘
        ├──► lsu_addr                                         │ fpu_result
        ├──► JALR target                                      │
        │    (with pc+imm, pc+4, pc) ──► branch_target        │
        ▼                                                     ▼
   ┌──────────────────────────────────────────────────────────────┐
   │  5-Way Writeback Mux (wb_sel):                               │
   │    ALU | MEM (lsu_resp_data) | PC4 | COLL (coll_rdata) | FPU │──► wb_data
   └──────────────────────────────────────────────────────────────┘
```

---

## 3. Notable Implementation Details

### 3.1 Branch Condition Resolution via the ALU

Branches already drive `rd1` and `rd2` directly into the ALU (`rs1_pc_sel = 0`, `rs2_imm_sel = 0`), and `decode.sv` selects `SUB` (`BEQ`/`BNE`), `SLT` (`BLT`/`BGE`), or `SLTU` (`BLTU`/`BGEU`). `backend.sv` reads the branch outcome off `alu_result`, avoiding a duplicate 32-bit magnitude comparator:

```systemverilog
logic br_eq;
assign br_eq = (alu_result == 32'b0);  // only meaningful when ctrl == SUB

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

Notice the polarity: `alu_zero = !br_cond_true` (so `ctlpath` simply checks `take_branch = is_branch & ~alu_zero`).

### 3.2 Branch / Redirect Target Mux

```systemverilog
assign pc_plus_imm   = pc + imm;
assign pc_plus_4     = pc + 32'd4;
assign branch_target = is_halt    ? pc :
                       is_fence_i ? pc_plus_4 :
                       is_jalr    ? {alu_result[31:1], 1'b0} : pc_plus_imm;
```

- **`HALT`:** Redirects `fetch` back to `pc` itself so the bus parks cleanly at the halt instruction (stopping speculative prefetching past the end of the program).
- **`FENCE.I`:** Redirects to `pc + 4` so the prefetched instruction behind `FENCE.I` is discarded and refetched after the I$ flush.
- **`JALR`:** Clears bit 0 (`{alu_result[31:1], 1'b0}`) per the RISC-V spec.
- **`BRANCH` / `JAL`:** Uses dedicated `pc + imm` adder.

### 3.3 Collective Bus Isolation & Zfinx Hookup

```systemverilog
// Gate collective inputs so normal instructions don't toggle the global 4-core crossbar
assign coll_data = is_coll ? rd1 : 32'd0;
assign coll_meta = is_coll ? rd2[5:0] : 6'd0;

// Zfinx FPU shares integer rd1/rd2; gated by inst_vld_exec from datapath
fpu #(.ENABLE_MUL(`FPU_ENABLE_MUL)) u_fpu (
    .start (inst_vld & is_fpu),
    .fpu_op(fpu_op),
    .a     (rd1),
    .b     (rd2),
    ...
);
```

---

## 4. Verification

- **`tb/backend_tb.sv`** exercises `backend` end-to-end (with `decode`, `extend`, `register_file`, `alu`, `fpu`):
  1. Integer arithmetic (`ADDI`, `LUI`, `ADD`, `AUIPC`) and register readback.
  2. Memory address/data generation (`SW`, `LW` via `WB_SEL_MEM`).
  3. Jump targets (`JAL`, `JALR` verifying bit-0 clearing and `PC+4` link writeback via `WB_SEL_PC4`), `FENCE.I` target (`pc+4`), and `HALT` target (`pc`).
  4. `OP_COLL` (`COLL_ADD`, `COLL_SCATTER_B`), verifying `coll_data`, `coll_meta`, `WB_SEL_COLL`, and `x0` write protection.
  5. All 6 branch conditions (`BEQ`, `BNE`, `BLT`, `BGE`, `BLTU`, `BGEU`) plus reserved `funct3 = 3'h2` not-taken check using negative (`0xDEAD_BEEF`) vs positive (`100`) operands.
  6. Zfinx FP execution through the real `u_fpu`: 1-cycle (`fsgnj`, `fmin`, `fmax`, `feq`, `flt`, `fle`, NaN propagation), 2-cycle (`fadd`, `fsub`, `fcvt.s.w`, `fcvt.w.s`), 5-cycle (`fmul` under `FPU_HW_MUL`), and back-to-back dependent `fadd` chains verifying the no-forwarding contract.
