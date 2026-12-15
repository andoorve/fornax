# `alu.sv` — 32-Bit Integer ALU

**Source file:** `src/alu.sv`
**Clock domain:** Purely combinational

---

## 1. Purpose

Performs all 32-bit integer arithmetic, bitwise, shift, compare, branch-compare (`BLT`/`BGE`/`BLTU`/`BGEU`), and address-generation (`LOAD`/`STORE`/`JAL`/`JALR`/`AUIPC`) operations for a single RV32I core.

---

## 2. Port Interface

| Port | Dir | Width | Domain | Description |
|---|---|---|---|---|
| `a` | in | 32 | comb | Operand A: `rs1_pc_sel ? pc : rd1` (from `backend.sv`) |
| `b` | in | 32 | comb | Operand B: `rs2_imm_sel ? imm : rd2` (from `backend.sv`) |
| `alucontrol` | in | 4 (`ALU_CTRL_WIDTH`) | comb | Operation select (`ALU_CTRL_*` in `core_defines.svh`) |
| `result` | out | 32 | comb | 32-bit result → writeback mux, `lsu_addr`, `JALR` target, and `BLT`/`BGE` comparator |

---

## 3. Schematic

```
  a[31:0] (rd1 or pc) ──┬──► [a + b] / [a - b] / [a ^ b] / [a | b] / [a & b]
                        ├──► [5-stage barrel SLL (sll1..sll_res)]
                        ├──► [a >> b[4:0]] / [$signed(a) >>> b[4:0]]
                        ├──► [a < b] ──► lt_u ──┬──► {31'b0, lt_u}  (SLTU)
                        │                       └──► (a[31]!=b[31]) ? a[31] : lt_u ──► lt_s (SLT)
  b[31:0] (rd2 or imm) ─┴──► [pass-through b] (LUI)
                                      │
                        alucontrol[3:0] ──► [ 12:1 mux (default 0) ] ──► result[31:0]
```

---

## 4. Operation Table

| `alucontrol` | Constant | Expression | Used By |
|---|---|---|---|
| `4'h0` | `ALU_CTRL_AUIPC` | `a + b` | `AUIPC` (`a = pc`, `b = imm_u`) |
| `4'h1` | `ALU_CTRL_ADD_ADDI` | `a + b` | `ADD`, `ADDI`, `JAL`, `JALR`, all `LOAD`/`STORE` & `LOAD_S`/`STORE_S` |
| `4'h2` | `ALU_CTRL_SUB` | `a - b` | `SUB` (note: `BEQ`/`BNE` also decode `SUB`, though `backend.sv` now compares `rd1 == rd2` directly) |
| `4'h3` | `ALU_CTRL_XOR_XORI` | `a ^ b` | `XOR`, `XORI` |
| `4'h4` | `ALU_CTRL_OR_ORI` | `a \| b` | `OR`, `ORI` |
| `4'h5` | `ALU_CTRL_AND_ANDI` | `a & b` | `AND`, `ANDI` |
| `4'h6` | `ALU_CTRL_SLL_SLLI` | `sll_res` (`a << b[4:0]`) | `SLL`, `SLLI` |
| `4'h7` | `ALU_CTRL_SRL_SRLI` | `a >> b[4:0]` | `SRL`, `SRLI` |
| `4'h8` | `ALU_CTRL_SRA_SRAI` | `$signed(a) >>> b[4:0]` | `SRA`, `SRAI` |
| `4'h9` | `ALU_CTRL_SLT_SLTI` | `{31'b0, lt_s}` | `SLT`, `SLTI`, `BLT`, `BGE` (`alu_result[0]`) |
| `4'hA` | `ALU_CTRL_SLTU_SLTIU` | `{31'b0, lt_u}` | `SLTU`, `SLTIU`, `BLTU`, `BGEU` (`alu_result[0]`) |
| `4'hB` | `ALU_CTRL_LUI` | `b` | `LUI` |
| `4'hC..F` | *(unused)* | `32'b0` | Safe default |

---

## 5. Deep RTL & Synthesis-Trick Analysis

### 5.1 Single-Comparator Signed/Unsigned Less-Than (`lt_u` / `lt_s`)

```systemverilog
assign lt_u = (a < b);
assign lt_s = (a[31] != b[31]) ? a[31] : lt_u;
```

Why this is bit-exact for two's complement:
- When `a` and `b` have **different signs** (`a[31] != b[31]`), the negative number (`sign == 1`) is always strictly smaller — so `a < b` signed is simply `a[31]`.
- When `a` and `b` have the **same sign** (`a[31] == b[31]`), two's-complement ordering is identical to unsigned ordering — so `lt_s == lt_u`.
- This saves a second 32-bit magnitude comparator per core while keeping the `SLT`/`BLT` path identical in depth to `SLTU`/`BLTU` plus a single 2:1 mux.

### 5.2 Why `SLL` Uses an Explicit 5-Stage Barrel Shifter

```systemverilog
logic [31:0] sll1, sll2, sll4, sll8, sll_res;
assign sll1    = b[0] ? {a[30:0],    1'b0}  : a;
assign sll2    = b[1] ? {sll1[29:0], 2'b0}  : sll1;
assign sll4    = b[2] ? {sll2[27:0], 4'b0}  : sll2;
assign sll8    = b[3] ? {sll4[23:0], 8'b0}  : sll4;
assign sll_res = b[4] ? {sll8[15:0], 16'b0} : sll8;
```

In LibreLane's Yosys synthesis flow, the unconditional `share` pass merges `$shl` cells across `u_alu` and `u_fpu` (specifically `u_fpu`'s normalization/conversion left-shifters) into a single cross-unit supercell with extra operand muxes on the 1-cycle ALU critical path. Writing `SLL` as 5 explicit 2:1 mux layers emits pure `$mux` cells instead of `$shl`, completely preventing `share` from coupling the ALU and FPU timing cones.

### 5.3 Shift-Amount Masking (`b[4:0]`)
All three shift ops (`SLL`, `SRL`, `SRA`) use only `b[4:0]`. This is essential for `SRAI`, where the I-type immediate carries `funct7 = 7'h20` in `imm[11:5]` (i.e., `b[10] = 1`); ignoring `b[31:5]` implements the RV32I spec with zero extra masking logic in `decode.sv`.

---

## 6. Verification

- **`tb/alu_tb.sv`**: Directed coverage of all 12 `ALU_CTRL_*` encodings (15 cases), including:
  - `SRL` vs `SRA` on negative (`MSB=1`) and positive (`MSB=0`) operands.
  - `SLT` vs `SLTU` on `0xFFFF_FFFF` vs `0x0000_0001`.
  - `LUI` ignoring `a = 0xDEAD_BEEF` and passing `b = 0x1234_5000`.
- **`formal/opt_equiv.sby`**: Proves bit-exact combinational equivalence between the optimized `alu.sv` (`lt_s` sharing + 5-stage barrel `SLL`) and a naive reference ALU over all `2^64` operand pairs and all `alucontrol` values.
