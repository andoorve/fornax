# `fpu.sv` — Per-Core Zfinx Binary32 Floating-Point Unit

**Source file:** `src/fpu.sv`
**Clock domain:** `clk` (`clk_cpu`, 1×)

---

## 1. Purpose

Implements IEEE-754 single-precision (`binary32`) floating-point operations under the **Zfinx** ISA convention (operands and results live in integer registers `x0–x31`). Also instantiated with `ENABLE_MUL = 0` inside `collective.sv` as a shared adder for `COLL_FADD`.

### Numeric Policy
- **Rounding:** Round-to-nearest-even (**RNE**) only; no `fflags`/`fcsr`.
- **Subnormals:** Flushed to signed zero (**FTZ**) on both inputs and outputs (`exp == 0` treated as zero).
- **NaNs:** Any NaN output returns canonical quiet NaN `32'h7FC00000`.
- **Accuracy:** **0-ULP bit-exact** IEEE-754 RNE+FTZ across all operations.

---

## 2. Schematic & FSM

```
  a[31:0], b[31:0], fpu_op[10:0]
        │
        ├──► Operand Decode (ea/eb, nan/inf/z, m1/m2, FTZ, fp_key compare)
        │         │
        │         ├──► Single-cycle ops (FSGNJ*, FMIN/MAX, FEQ/FLT/FLE) ──────┐
        │         │                                                           │
        │         ├──► fadd/fsub Issue: align + 27b GRS add/sub ──► [Regs] ─► S_A: CLZ + round_pack ──┐
        │         │                                                                                   │
        │         ├──► fcvt Issue: i2f CLZ / f2i classify+shift ──► [Regs] ─► S_A: round/clamp ───────┼─► result
        │         │                                                                                   │
        │         └──► fmul (ENABLE_MUL=1): 24x8 Horner mult                                          │
        │                Issue(d2) -> S_M1(d1) -> S_M2(d0) -> S_A(extract) -> S_B(round_pack) ────────┘
        │
        └──► FSM: S_IDLE(0) ──► S_M1(1) ──► S_M2(2) ──► S_A(3) ──► S_B(4) ──► S_IDLE
                            └──(add/sub/fcvt)──────────► S_A(3) ────────────► S_IDLE
```

### Operation Latencies

| Operations | Cycles | `done` Asserted In |
|---|---|---|
| `FSGNJ.S`, `FSGNJN.S`, `FSGNJX.S`, `FMIN.S`, `FMAX.S`, `FEQ.S`, `FLT.S`, `FLE.S` | **1** | `S_IDLE` (same cycle as `start`) |
| `FADD.S`, `FSUB.S`, `FCVT.W.S`, `FCVT.WU.S`, `FCVT.S.W`, `FCVT.S.WU` | **2** | `S_A` |
| `FMUL.S` (`ENABLE_MUL = 1`) | **5** | `S_B` |

---

## 3. Key Algorithms & RTL Snippets

### 3.1 Sign-Magnitude Total Ordering (`a_key` / `b_key`)

IEEE-754 binary32 floats are sign-magnitude, so standard integer `<` reverses negative numbers. After flushing subnormals to signed zero (`a_ftz`/`b_ftz`), inverting negative bit patterns and setting bit 31 on positives creates a monotone unsigned key:

```systemverilog
assign a_ftz     = a_z ? {a[31], 31'b0} : a;
assign b_ftz     = b_z ? {b[31], 31'b0} : b;
assign a_key     = a_ftz[31] ? ~a_ftz : (a_ftz | 32'h8000_0000);
assign b_key     = b_ftz[31] ? ~b_ftz : (b_ftz | 32'h8000_0000);
assign both_zero = a_z && b_z;
assign cmp_eq    = !a_nan && !b_nan && (both_zero || (a_ftz == b_ftz));
assign cmp_lt    = !a_nan && !b_nan && !both_zero && (a_key < b_key);
```

- `±0.0` compare equal for `FEQ`/`FLT`/`FLE`.
- For `FMIN`/`FMAX`, if one operand is NaN the non-NaN operand wins (per RISC-V); if both are zero, `+0.0` wins.

### 3.2 Exact 27-Bit `FADD`/`FSUB` Subtraction with G, R, S

`FSUB` simply flips `b[31]` (`sb = b[31] ^ (fpu_op == FP_SUB)`). `s_ge` sorts operands so `big27 >= ali27` always (eliminating negative differences). Each mantissa is extended with 3 guard bits `{m, 3'b000}`:

```systemverilog
assign ali27      = small27_raw >> shift;
assign ali_sticky = (ediff >= 9'd27) ? (|small27_raw)
                  : (shift == 5'd0)  ? 1'b0
                  : |(small27_raw & ((27'd1 << shift) - 27'd1));
assign add_same   = {1'b0, big27} + {1'b0, ali27};
// Exact borrow for big27 - (ali27 + eps) = (big27 - ali27 - 1) + (1 - eps):
assign add_diff   = {1'b0, big27} - {1'b0, ali27} - {27'b0, ali_sticky};
```

In `S_A`, if `add_sum_q[27]` (carry out), `mant27` shifts right by 1 (`exp + 1`) and folds `add_sum_q[0]` into sticky; otherwise `clz27` normalizes left (`exp - add_lzc`) via an explicit 5-stage 27-bit barrel shifter (preventing Yosys `share` from merging `fadd` `S_A` with issue-stage `i2f` `$shl`; proven equivalent to `<<` in `formal/opt_equiv.sby`). Exact cancellation (`add_sum_q == 0`) outputs `+0.0`.

### 3.3 Area-Efficient 3-Cycle 24×8 Horner Multiplier (`g_mul`)

A full 24×24 combinational multiplier is huge in 180 nm. `g_mul` reuses **one** 24×8 multiplier over 3 cycles (MSB chunk first):

```systemverilog
assign mul_a   = (state_q == S_IDLE) ? m1        : m1_q;
assign mul_dig = (state_q == S_IDLE) ? m2[23:16]
               : (state_q == S_M1)   ? m2_q[15:8] : m2_q[7:0];
assign ppi     = mul_a * mul_dig;
// S_IDLE: mul_acc_q <= {16'b0, ppi};
// S_M1 / S_M2:
mul_acc_q <= {mul_acc_q[39:0], 8'b0} + {{16{1'b0}}, ppi};
```

- `S_A` extracts `{mul_frac, mul_g, mul_r, mul_s, mul_exp}` from bit 47 or 46 of `mul_acc_q` into the shared normalization registers (`n_*_q`).
- `S_B` feeds `n_*_q` into `round_pack()` (shared with `FCVT.S.W/WU`).
- When `ENABLE_MUL == 0` (used in `collective.sv`), `g_no_mul` omits `m1_q`, `m2_q`, `mul_acc_q`, and the 24×8 multiplier completely.

### 3.4 Conversions (`FCVT`) & Shared `round_pack`

- **`i2f` (`FCVT.S.W/WU`):** Issue takes magnitude, counts leading zeros (`clz32`), shifts MSB to bit 31, and latches `n_exp_q = 158 - lzc` + `G/R/S` bits `[7]`, `[6]`, `|[5:0]`; `S_A` runs `round_pack`.
- **`f2i` (`FCVT.W/WU.S`):** Issue handles special cases directly (`NaN`/`0`/negative-unsigned → `0`; `Inf`/overflow → `0xFFFFFFFF` or `±INT_MAX/MIN`), or shifts `{1'b1, a[22:0]}` left (`ea > 150`) / right (`ea <= 150`, extracting `G/R/S` from `f2i_m` so `shr == 24` reads the hidden bit rather than exponent bit `a[23]`). `S_A` applies RNE increment and two's-complement sign.

---

## 4. Verification

- **`tb/fpu_tb.sv`** runs a **0-ULP bit-exact golden vector sweep** loaded from `tb/fpu_vecs.hex` (auto-generated by `scripts/gen_fpu_vecs.py` using Python's exact `fractions.Fraction` arithmetic + IEEE-754 FTZ+RNE):
  - Checks exact latency (`1`, `2`, or `5` cycles), exact `done`/`busy` handshake on issue and completion cycles, and exact 32-bit `result === exp_res` across thousands of normal, subnormal, zero, `±Inf`, NaN, cancellation, tie-to-even, and overflow vectors.
  - Also tests back-to-back dependent multi-cycle `FP_ADD` chains (`1.0 + 2.0 = 3.0`, then `3.0 + 3.0 = 6.0`).
- **`tb/backend_tb.sv`:** Verifies FPU integration through `decode` + `register_file` + `WB_SEL_FPU`.
- **`tb/collective_tb.sv`:** Exercises the `ENABLE_MUL = 0` instance inside `collective.sv`.
- **`tb/chip_e2e_tb.sv` (`tb/e2e_prog.s`):** Runs `fsub.s`, `fmin.s`, `flt.s`, `fcvt.w.s`, `fcvt.s.w`, `fmul.s`, and `fadd.s` on all 4 cores end-to-end.

---

## 5. Waveform Tour (`tb/walkthrough.vcd`)

Generate the shared E2E waveform via [walkthrough.md](walkthrough.md#1-generate-the-shared-e2e-waveform-tbwalkthroughvcd) and inspect `chip_e2e_tb.dut.u_datapath.gen_core[0].u_backend.u_fpu.*` alongside `gen_core[0].u_fetch.pc`:

- **Single-cycle FP (`364.49 – 364.54 µs`):** At `pc = 0x05C` (`fmin.s`) and `0x060` (`flt.s`), `busy` stays `0` and results (`x15 = 0xC000_0000`, `x16 = 1`) write back in 1 `clk_cpu` cycle.
- **Multi-cycle FP stalls (`365.19 – 366.54 µs`):** Watch `busy` assert and hold `ctlpath.stall` until `done` pulses for `fsub.s` (`365.24 µs`, 2 cyc → `x17 = 0xBF00_0000`), `fcvt.s.w` (`365.39 µs`, 2 cyc), `fmul.s` (`365.54 µs`, 5 cyc), `fadd.s` (`366.34 µs`, 2 cyc → `x19 = -0.5, 1.0, 2.5, 4.0`), and `fcvt.w.s` (`366.44 µs`, 2 cyc → `x20 = 0, 1, 2, 4`).
