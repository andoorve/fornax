# `alu.sv` — 32-Bit Integer ALU

**Source file:** `src/alu.sv`
**Clock domain:** Purely combinational

---

## 1. Purpose

Performs all 32-bit integer arithmetic, bitwise, shift, compare, branch-condition evaluation, and address-generation operations for a single RV32I core. Branches drive `rd1`/`rd2` straight into the ALU (`SUB` for `BEQ`/`BNE`, `SLT` for `BLT`/`BGE`, `SLTU` for `BLTU`/`BGEU`), and `backend.sv` reads `alu_result` directly — reusing the ALU's 32-bit subtractor/comparator instead of duplicating it.

---

## 2. Schematic

```
  a[31:0] (rd1 or pc) ──┬──► [+] / [-] / [&|^] / [<<, >>, >>>]
                        ├──► (< unsigned) -> lt_u
                        ├──► (< signed)   -> lt_s
  b[31:0] (rd2 or imm) ─┴──► [pass-through (LUI)]
                                      │
                        alucontrol[3:0] ──► [ 12:1 mux ] ──► result[31:0]
```

---

## 3. Operation Table

| `alucontrol` | Constant | Expression | Used By |
|---|---|---|---|
| `4'h0`, `4'h1` | `ALU_CTRL_AUIPC`, `ALU_CTRL_ADD_ADDI` | `a + b` | `ADD`, `ADDI`, `AUIPC`, `JAL`, `JALR`, all loads & stores |
| `4'h2` | `ALU_CTRL_SUB` | `a - b` | `SUB`, `BEQ`, `BNE` (`eq = alu_result == 0`) |
| `4'h3` | `ALU_CTRL_XOR_XORI` | `a ^ b` | `XOR`, `XORI` |
| `4'h4` | `ALU_CTRL_OR_ORI` | `a \| b` | `OR`, `ORI` |
| `4'h5` | `ALU_CTRL_AND_ANDI` | `a & b` | `AND`, `ANDI` |
| `4'h6` | `ALU_CTRL_SLL_SLLI` | `a << b[4:0]` | `SLL`, `SLLI` |
| `4'h7` | `ALU_CTRL_SRL_SRLI` | `a >> b[4:0]` | `SRL`, `SRLI` |
| `4'h8` | `ALU_CTRL_SRA_SRAI` | `$signed(a) >>> b[4:0]` | `SRA`, `SRAI` |
| `4'h9` | `ALU_CTRL_SLT_SLTI` | `{31'b0, $signed(a) < $signed(b)}` | `SLT`, `SLTI`, `BLT`, `BGE` (`alu_result[0]`) |
| `4'hA` | `ALU_CTRL_SLTU_SLTIU` | `{31'b0, a < b}` | `SLTU`, `SLTIU`, `BLTU`, `BGEU` (`alu_result[0]`) |
| `4'hB` | `ALU_CTRL_LUI` | `b` | `LUI` |

Notice all shift ops mask the shift amount to `b[4:0]` per RV32I (ignoring `b[31:5]`, which for `SRAI` holds `funct7 = 7'h20` inside the I-type immediate). `SLT` shares `lt_u` via `(a[31] != b[31]) ? a[31] : lt_u`, and `SLL`/`SLLI` uses an explicit 5-stage barrel shifter so Yosys's `share` pass cannot merge `u_alu.$shl` with `u_fpu.$shl` into a cross-op supercell (`formal/opt_equiv.sby` proves bit-exact equivalence over all operands and opcodes).

---

## 4. Verification

- **`tb/alu_tb.sv`** tests every single `ALU_CTRL_*` encoding (15 directed test cases), specifically checking:
  - Signed vs unsigned right shift (`SRL` vs `SRA_neg` with MSB=1 vs `SRA_pos` with MSB=0).
  - Signed vs unsigned less-than (`SLT` vs `SLTU` with `0xFFFF_FFFF` vs `0x0000_0001`).
  - `LUI` ignoring `a` (`0xDEAD_BEEF`) and passing `b` (`0x1234_5000`).
  - `AUIPC`, `ADD`, `SUB`, `XOR`, `OR`, `AND`, `SLL`.
