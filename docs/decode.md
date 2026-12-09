# `decode.sv` & `extend.sv` — Instruction Decoder & Immediate Extender

**Source files:** `src/decode.sv`, `src/extend.sv`
**Clock domain:** Purely combinational

---

## 1. Purpose

- **`decode.sv`**: Combinational decoder translating 32-bit RV32I + custom-0/1/2/3 + Zfinx FP instructions into register addresses, ALU/FPU/collective opcodes, immediate format selector, and instruction-class flags.
- **`extend.sv`**: Extracts and sign-extends RISC-V I-, S-, B-, J-, and U-type immediates from `instr[31:7]`.

---

## 2. Schematic

```
                          instr[31:0]
                               │
       ┌───────────────────────┼───────────────────────┐
       │ [19:15],[24:20],[11:7]│ [6:0],[14:12],[31:25] │ [31:7]
       ▼                       ▼                       ▼
  reg_s1, reg_s2,         case (opcode)         ┌─────────────┐
  reg_d, funct3          decode control         │  extend.sv  │
                         + imm_src[2:0] ───────►│ I/S/B/J/U   │──► imm[31:0]
                               │                └─────────────┘
                               ▼
       alu_ctrl, reg_wen, rs1_pc_sel, rs2_imm_sel,
       is_branch, is_jal, is_jalr, is_load, is_store, is_scratchpad,
       is_fence_i, is_coll, coll_op[4:0], is_fpu, fpu_op[10:0], is_halt
```

---

## 3. Decode Details & Legality Guards

### Standard RV32I & Scratchpad Ops
- `OP_OP` (`7'h33`) & `OP_OPIMM` (`7'h13`): Decode all 10 R-type and 9 I-type ALU operations (`funct7 == 7'h20` distinguishes `SUB` from `ADD` and `SRA/SRAI` from `SRL/SRLI`).
- `OP_LOAD` (`7'h03`) / `OP_LOAD_S` (`7'h0B`): Both set `is_load = 1`, `rs2_imm_sel = 1`, `alu_ctrl = ADD`; `OP_LOAD_S` additionally asserts `is_scratchpad = 1`.
- `OP_STORE` (`7'h23`) / `OP_STORE_S` (`7'h2B`): Both set `is_store = 1`, `reg_wen = 0`, `imm_src = STYPE`; `OP_STORE_S` additionally asserts `is_scratchpad = 1`.
- `OP_BRANCH` (`7'h63`): Sets `is_branch = 1`, `reg_wen = 0`, `imm_src = BTYPE`, and maps `funct3` onto `alu_ctrl` so the ALU resolves branch conditions (`BEQ`/`BNE` → `ALU_CTRL_SUB`, `BLT`/`BGE` → `ALU_CTRL_SLT_SLTI`, `BLTU`/`BGEU` → `ALU_CTRL_SLTU_SLTIU`).
- `OP_FENCE` (`7'h0F`): `reg_wen = 0`; `is_fence_i = (funct3 == 3'h1)`.
- Unknown / unimplemented opcodes (`default`, including `OP_SYSTEM`): force `reg_wen = 0` so they execute as safe no-ops.

### Zfinx Floating-Point Validation (`OP_FP = 7'h53`)

```systemverilog
`OP_FP: begin
  fpu_op = {funct7, funct3, 1'b0};
  if ((funct7 == `F7_FP_F2I) || (funct7 == `F7_FP_I2F)) begin
    if (instr[24:21] == 4'b0000) fpu_op[0] = instr[20];
    else                         fpu_op = 11'h602;  // illegal fcvt alias -> no-op
  end
  case (fpu_op)
    `FP_ADD, `FP_SUB, `ifdef FPU_HW_MUL `FP_MUL, `endif `FP_SGNJ, `FP_SGNJN, `FP_SGNJX,
    `FP_MIN, `FP_MAX, `FP_FLE, `FP_FLT, `FP_FEQ,
    `FP_F2IW, `FP_F2IWU, `FP_I2FW, `FP_I2FWU: begin
      is_fpu  = 1'b1;
      reg_wen = 1'b1;
    end
    default: reg_wen = 1'b0;  // illegal FP encoding -> no-op
  endcase
end
```

Why the `rs2` masking matters:
- For `FCVT`, `rs2[0]` (`instr[20]`) selects signed `.W` (`0`) vs unsigned `.WU` (`1`), and `rs2[4:1]` (`instr[24:21]`) must be `4'b0000`. Non-zero `rs2[4:1]` is rejected as an illegal no-op.
- For all other FP ops (`FADD`, `FMUL`, etc.), `instr[20]` is the LSB of source register `rs2` (e.g., `x9` has bit 0 = 1), so `fpu_op[0]` **must** stay `0` to match the `FP_*` whitelist.
- If `FPU_HW_MUL` is undefined, `FP_MUL` falls into `default` and safely becomes a no-op.

### Collectives (`OP_COLL = 7'h5B`) & Strict Halt (`OP_HALT = 7'h7B`)
- `OP_COLL`: sets `is_coll = 1`, `reg_wen = 1`, `coll_op = {funct7[1:0], funct3}` (5 bits).
- `OP_HALT`: **only** exact `32'h0000_007B` sets `is_halt = 1` (`reg_wen = 0`); any other word with opcode `7'h7B` (e.g., non-zero `rd`) becomes a no-op.

### Immediate Extraction (`extend.sv`)

```systemverilog
case (immsrc)
  `IMMSRC_ITYPE: immext = {{20{instr[31]}}, instr[31:20]};
  `IMMSRC_STYPE: immext = {{20{instr[31]}}, instr[31:25], instr[11:7]};
  `IMMSRC_BTYPE: immext = {{20{instr[31]}}, instr[7], instr[30:25], instr[11:8], 1'b0};
  `IMMSRC_JTYPE: immext = {{12{instr[31]}}, instr[19:12], instr[20], instr[30:21], 1'b0};
  `IMMSRC_UTYPE: immext = {instr[31:12], 12'b0};
  default:       immext = 32'b0;
endcase
```

---

## 4. Verification

- **`tb/decode_tb.sv`** (compiles `decode.sv` + `extend.sv` together) exhaustively checks:
  - All 10 R-type `OP_OP` and 9 I-type `OP_OPIMM` encodings + negative sign-extension.
  - All `OP_LOAD`, `OP_LOAD_S`, `OP_STORE`, `OP_STORE_S` width encodings.
  - All 6 `OP_BRANCH` encodings + B-type negative offset, `JAL`, `JALR`, `LUI`, `AUIPC`, `FENCE`, `FENCE.I`, and illegal default opcode (`7'h7F`).
  - All 17 `OP_COLL` opcodes (14 integer + 3 FP).
  - All 15 valid `OP_FP` encodings, conditional `FMUL.S` under `FPU_HW_MUL`, illegal `FDIV` / bad `funct3` / bad `rm` / non-zero `fcvt` `rs2[4:1]`, and `fadd` with odd `rs2 = x9` (verifying `fpu_op[0]` is masked to `0`).
  - Exact `32'h0000_007B` HALT vs illegal `32'h0000_00FB` (`rd=1`).
