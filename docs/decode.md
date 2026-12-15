# `decode.sv` & `extend.sv` — Instruction Decoder & Immediate Extender

**Source files:** `src/decode.sv`, `src/extend.sv`
**Clock domain:** Purely combinational

---

## 1. Purpose

- **`decode.sv`**: Purely combinational decoder translating 32-bit RV32I + custom-0/1/2/3 + Zfinx FP instructions into register indices, ALU/FPU/collective opcodes, immediate format select, and instruction-class flags.
- **`extend.sv`**: Extracts and sign-extends RISC-V I-, S-, B-, J-, and U-type immediates from `instr[31:7]`.

---

## 2. Port Interfaces

### `decode.sv`

| Port | Dir | Width | Description |
|---|---|---|---|
| `instr` | in | 32 | Instruction word from `fetch.inst` (`inst_r`) |
| `alu_ctrl` | out | 4 | ALU operation select (`ALU_CTRL_*`; defaults to `ALU_CTRL_ADD_ADDI`) |
| `imm` | out | 32 | Sign-extended immediate from embedded `extend` instance |
| `reg_s1` | out | 5 | `instr[19:15]` (informational; `register_file` uses replicated `fetch.rf_rs1_rep`) |
| `reg_s2` | out | 5 | `instr[24:20]` (informational; `register_file` uses replicated `fetch.rf_rs2_rep`) |
| `reg_d` | out | 5 | `instr[11:7]` → `register_file.A3` |
| `funct3` | out | 3 | `instr[14:12]` → `backend` branch cond & `lsu.req_funct3` |
| `reg_wen` | out | 1 | Decoded writeback intent (before `inst_vld`/completion gating in `ctlpath`) |
| `rs2_imm_sel` | out | 1 | `1`: ALU operand B = `imm`; `0`: operand B = `rd2` |
| `rs1_pc_sel` | out | 1 | `1`: ALU operand A = `pc`; `0`: operand A = `rd1` |
| `is_branch` | out | 1 | `OP_BRANCH` (`7'h63`) |
| `is_jalr` | out | 1 | `OP_JALR` (`7'h67`) |
| `is_jal` | out | 1 | `OP_JAL` (`7'h6F`) |
| `is_load` | out | 1 | `OP_LOAD` (`7'h03`) or `OP_LOAD_S` (`7'h0B`) |
| `is_store` | out | 1 | `OP_STORE` (`7'h23`) or `OP_STORE_S` (`7'h2B`) |
| `is_scratchpad` | out | 1 | `OP_LOAD_S` (`7'h0B`) or `OP_STORE_S` (`7'h2B`) |
| `is_fence_i` | out | 1 | `OP_FENCE` with `funct3 == 3'h1` |
| `is_coll` | out | 1 | `OP_COLL` (`7'h5B`) |
| `coll_op` | out | 5 | `{funct7[1:0], funct3}` when `is_coll`, else `COLL_BARRIER` |
| `is_fpu` | out | 1 | Legal whitelisted `OP_FP` (`7'h53`) instruction |
| `fpu_op` | out | 11 | `{funct7, funct3, fcvt_rs2_0}` for `fpu.sv` |
| `is_halt` | out | 1 | Exact `instr == 32'h0000_007B` |

### `extend.sv`

| Port | Dir | Width | Description |
|---|---|---|---|
| `instr` | in | 25 (`[31:7]`) | Upper 25 bits of instruction word |
| `immsrc` | in | 3 | `IMMSRC_ITYPE..UTYPE` |
| `immext` | out | 32 | Sign-extended immediate (`0` on default) |

---

## 3. Schematic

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

## 4. Full Decode Matrix

| Opcode | `reg_wen` | `imm_src` | `rs1_pc` | `rs2_imm` | `alu_ctrl` | Class Flags Asserted |
|---|---|---|---|---|---|---|
| `OP_OP` (`7'h33`) | `1` | `I` | `0` | `0` | Per `f3` + `f7[5]` (`SUB`/`SRA`) | *(none)* |
| `OP_OPIMM` (`7'h13`) | `1` | `I` | `0` | `1` | Per `f3` + `f7[5]` (`SRAI`) | *(none)* |
| `OP_LOAD` (`7'h03`) | `1` | `I` | `0` | `1` | `ADD_ADDI` | `is_load` |
| `OP_LOAD_S` (`7'h0B`) | `1` | `I` | `0` | `1` | `ADD_ADDI` | `is_load`, `is_scratchpad` |
| `OP_STORE` (`7'h23`) | `0` | `S` | `0` | `1` | `ADD_ADDI` | `is_store` |
| `OP_STORE_S` (`7'h2B`) | `0` | `S` | `0` | `1` | `ADD_ADDI` | `is_store`, `is_scratchpad` |
| `OP_BRANCH` (`7'h63`) | `0` | `B` | `0` | `0` | `BEQ/BNE→SUB`, `BLT/BGE→SLT`, `BLTU/BGEU→SLTU` | `is_branch` |
| `OP_JAL` (`7'h6F`) | `1` | `J` | `1` | `1` | `ADD_ADDI` | `is_jal` |
| `OP_JALR` (`7'h67`) | `1` | `I` | `0` | `1` | `ADD_ADDI` | `is_jalr` |
| `OP_LUI` (`7'h37`) | `1` | `U` | `0` | `1` | `LUI` | *(none)* |
| `OP_AUIPC` (`7'h17`) | `1` | `U` | `1` | `1` | `AUIPC` | *(none)* |
| `OP_FENCE` (`7'h0F`) | `0` | `I` | `0` | `0` | `ADD_ADDI` | `is_fence_i = (f3 == 1)` |
| `OP_COLL` (`7'h5B`) | `1` | `I` | `0` | `0` | `ADD_ADDI` | `is_coll`, `coll_op = {f7[1:0], f3}` |
| `OP_FP` (`7'h53`) | `1` if legal, else `0` | `I` | `0` | `0` | `ADD_ADDI` | `is_fpu` (whitelisted only), `fpu_op` |
| `OP_HALT` (`7'h7B`) | `0` | `I` | `0` | `0` | `ADD_ADDI` | `is_halt` iff `instr == 32'h0000_007B` |
| `default` (incl. `OP_SYSTEM`) | `0` | `I` | `0` | `0` | `ADD_ADDI` | *(safe no-op)* |

---

## 5. Deep RTL & Corner-Case Analysis

### 5.1 Zfinx Floating-Point Whitelist & `rs2` Masking (`OP_FP = 7'h53`)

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

Three subtle bugs prevented by this block:
1. **Odd `rs2` register numbers on two-operand FP ops:** For `FADD.S x3, x1, x9`, `instr[20]` (`rs2[0]`) is `1`. Because `fpu_op[0]` is initialized to `1'b0` and only copied from `instr[20]` for `F2I`/`I2F`, `FADD` always decodes as `11'h000`, never `11'h001`.
2. **Illegal `FCVT` `rs2[4:1]` aliases:** In RV32F/Zfinx, `rs2 = 5'b00010` (`FCVT.L.S` in RV64) has `rs2[0] = 0`. Without checking `instr[24:21] == 4'b0000`, it would silently alias onto `FCVT.W.S`. Forcing `fpu_op = 11'h602` guarantees it misses the whitelist and retires as a no-op.
3. **Rounding mode (`funct3` / `rm`) enforcement:** For `FADD`/`FSUB`/`FMUL`/`FCVT`, only `funct3 == 3'b000` (RNE) is in the whitelist; any other rounding mode (`RTZ`, `RDN`, `RUP`, `RMM`, `DYN`) misses the `case` and becomes a safe no-op rather than silently executing with RNE.
4. **Compile-time `FPU_HW_MUL` stripping:** When `FPU_HW_MUL` is undefined, `FP_MUL` is omitted from the whitelist, so `FMUL.S` safely becomes a no-op instead of hanging waiting on a non-existent multiplier.

### 5.2 Strict `HALT` Decoding (`OP_HALT = 7'h7B`)
Only the exact 32-bit word `32'h0000_007B` asserts `is_halt = 1`. Any other word with opcode `7'h7B` (e.g., corrupted instruction with non-zero `rd`/`rs1`/`funct3`) sets `reg_wen = 0` and `is_halt = 0` (safe no-op).

### 5.3 Immediate Bit-Packing (`extend.sv`)

| `immsrc` | `immext[31:0]` Bit Construction | Range |
|---|---|---|
| `IMMSRC_ITYPE` (`0`) | `{{20{instr[31]}}, instr[31:20]}` | `[-2048, +2047]` |
| `IMMSRC_STYPE` (`1`) | `{{20{instr[31]}}, instr[31:25], instr[11:7]}` | `[-2048, +2047]` |
| `IMMSRC_BTYPE` (`2`) | `{{20{instr[31]}}, instr[7], instr[30:25], instr[11:8], 1'b0}` | `[-4096, +4094]` (2B aligned) |
| `IMMSRC_JTYPE` (`3`) | `{{12{instr[31]}}, instr[19:12], instr[20], instr[30:21], 1'b0}` | `[-1 MiB, +1 MiB - 2]` (2B aligned) |
| `IMMSRC_UTYPE` (`4`) | `{instr[31:12], 12'b0}` | Upper 20 bits, low 12 bits zero |

Note: For `OP_JAL`, `decode.sv` sets `rs1_pc_sel = 1, rs2_imm_sel = 1, alu_ctrl = ADD_ADDI` even though `backend.sv` computes `pc_plus_imm = pc + imm` on a dedicated adder — `alu_result` is simply unused for `JAL` (`WB_SEL_PC4` selects `pc + 4`).

---

## 6. Verification

- **`tb/decode_tb.sv`** (compiles `decode.sv` + `extend.sv` together) exhaustively tests:
  - All 10 R-type `OP_OP` and 9 I-type `OP_OPIMM` encodings + negative sign-extension.
  - All `OP_LOAD`, `OP_LOAD_S`, `OP_STORE`, `OP_STORE_S` width encodings.
  - All 6 `OP_BRANCH` encodings + B-type negative offset, `JAL`, `JALR`, `LUI`, `AUIPC`, `FENCE`, `FENCE.I`, and illegal default opcode (`7'h7F`).
  - All 17 `OP_COLL` opcodes (14 integer + 3 FP).
  - All 15 valid `OP_FP` encodings, conditional `FMUL.S` under `FPU_HW_MUL`, illegal `FDIV` / bad `funct3` / bad `rm` / non-zero `fcvt` `rs2[4:1]`, and `fadd` with odd `rs2 = x9`.
  - Exact `32'h0000_007B` HALT vs illegal `32'h0000_00FB` (`rd=1`).
