# `fpu.sv` — Per-Core Zfinx Binary32 Floating-Point Unit

**Source file:** `src/fpu.sv`
**Clock domain:** `clk` (`clk_cpu`, 1×)

---

## 1. The Big Idea

`fpu.sv` implements IEEE-754 single-precision (`binary32`) floating-point arithmetic under the **Zfinx** ISA convention (operands and results live in integer registers `x0–x31`, saving ~4,000 FFs chip-wide). It is also instantiated with `ENABLE_MUL = 0` inside `collective.sv` as a shared adder for `COLL_FADD`.

### Numeric Policy
- **Rounding:** Round-to-nearest-even (**RNE**) only; no `fflags`/`fcsr`.
- **Subnormals:** Flushed to signed zero (**FTZ**) on both inputs and outputs (`exp == 0` treated as zero).
- **NaNs:** Any NaN output returns canonical quiet NaN `32'h7FC00000` (`FP_CANON_NAN`).
- **Accuracy:** **0-ULP bit-exact** IEEE-754 RNE+FTZ across all 15 supported operations.

---

## 2. Parameters & Port Interface

| Parameter | Default | Values | Notes |
|---|---|---|---|
| `ENABLE_MUL` | `1` | `1` (core `backend.sv` when `FPU_HW_MUL`), `0` (`collective.sv`) | `0` strips `g_mul` (24×8 multiplier + `m1_q`/`m2_q`/`mul_acc_q` FFs, ~50k µm²/core). |

| Port | Dir | Width | Domain | Reset | Description |
|---|---|---|---|---|---|
| `clk`, `rst_n` | in | 1 each | `clk_cpu` | — | Core clock & synchronous active-low reset |
| `start`, `fpu_op` | in | 1 / 11 | comb | — | `inst_vld & is_fpu` and `{funct7, funct3, fcvt_rs2_0}` |
| `a`, `b` | in | 32 each | comb | — | Raw IEEE-754 bit patterns from `register_file` (`rd1`, `rd2`) |
| `result`, `done`, `busy` | out | 32 / 1 / 1 | comb/`clk_cpu` | `0` | Result on `done == 1`; `done` pulses 1 cycle on retire; `busy` stalls `ctlpath` |

---

## 3. Block-by-Block Annotated RTL Walkthrough (`src/fpu.sv`)

### 3.1 Helper Functions: `round_pack`, `clz27`, `clz32`

```systemverilog
  function automatic logic [31:0] round_pack(input logic sign, input logic signed [9:0] exp,
                                             input logic [23:0] frac, input logic g,
                                             input logic r, input logic s);
    logic [24:0] m;
    logic signed [9:0] e;
    begin
      m = {1'b0, frac} + {24'b0, g & (r | s | frac[0])};  // RNE increment
      e = exp;
      if (m[24]) begin
        m = {1'b1, 24'b0};
        e = e + 10'sd1;
      end
      if (e >= 10'sd255) round_pack = {sign, 8'hFF, 23'b0};  // overflow -> inf
      else if (e <= 10'sd0) round_pack = {sign, 31'b0};      // underflow -> FTZ
      else round_pack = {sign, e[7:0], m[22:0]};
    end
  endfunction
```
- **RNE rule `g & (r | s | frac[0])`:** Round up iff guard bit `g == 1` AND either we are strictly above halfway (`r | s == 1`) OR we are exactly halfway and the LSB `frac[0]` is odd (tie-to-even).
- **Mantissa carry-out (`m[24] == 1`):** If `0xFF_FFFF + 1 = 0x100_0000`, the mantissa becomes `1.000...0` (`{1'b1, 24'b0}`) and exponent increments by 1.
- **Overflow / Underflow (FTZ):** Signed 10-bit `e` catches both positive overflow (`e >= 255` → `±Inf`) and negative/zero underflow (`e <= 0` → signed zero `{sign, 31'b0}`).
- `clz27` / `clz32`: Scan from LSB to MSB overwriting `n`, so the highest set bit wins — producing the exact leading-zero count for `fadd` normalization and `i2f`.

### 3.2 Operand Decode & Sign-Magnitude Key Comparison (`a_key` / `b_key`)

```systemverilog
  assign sb      = b[31] ^ ((fpu_op == `FP_SUB) ? 1'b1 : 1'b0);  // fsub = a + (-b)
  assign a_nan   = (&ea) & |a[22:0];   assign b_nan = (&eb) & |b[22:0];
  assign a_inf   = (&ea) & ~|a[22:0];  assign b_inf = (&eb) & ~|b[22:0];
  assign a_z     = (ea == 8'd0);       assign b_z   = (eb == 8'd0);  // FTZ!
  assign m1      = a_z ? 24'b0 : {1'b1, a[22:0]};
  assign m2      = b_z ? 24'b0 : {1'b1, b[22:0]};
  assign a_ftz   = a_z ? {a[31], 31'b0} : a;
  assign b_ftz   = b_z ? {b[31], 31'b0} : b;
  assign a_key   = a_ftz[31] ? ~a_ftz : (a_ftz | 32'h8000_0000);
  assign b_key   = b_ftz[31] ? ~b_ftz : (b_ftz | 32'h8000_0000);
  assign cmp_eq  = !a_nan && !b_nan && (both_zero || (a_ftz == b_ftz));
  assign cmp_lt  = !a_nan && !b_nan && !both_zero && (a_key < b_key);
```
- **Why `a_z = (ea == 8'd0)` flushes subnormals:** Both true zeros and subnormals have `exp == 0`; treating `ea == 0` as signed zero `{a[31], 31'b0}` implements FTZ uniformly across comparisons, min/max, add/sub, mul, and f2i.
- **Why `a_key` works:** Inverting negative floats (`-Inf → 0x007FFFFF`, `-0.0 → 0x7FFFFFFF`) and setting bit 31 on positives (`+0.0 → 0x80000000`, `+Inf → 0xFF800000`) maps sign-magnitude IEEE floats into monotone unsigned order so a single `<` handles `FLT`/`FLE`/`FMIN`/`FMAX`!

### 3.3 `FADD`/`FSUB` Issue Stage — 27-Bit Alignment & Exact Borrow

```systemverilog
  assign s_ge        = (e1 > e2) || ((e1 == e2) && (m1 >= m2));
  assign ediff       = s_ge ? ({1'b0, e1} - {1'b0, e2}) : ({1'b0, e2} - {1'b0, e1});
  assign shift       = (ediff > 9'd27) ? 5'd27 : ediff[4:0];
  assign big27       = s_ge ? {m1, 3'b000} : {m2, 3'b000};
  assign small27_raw = s_ge ? {m2, 3'b000} : {m1, 3'b000};
  assign ali27       = small27_raw >> shift;
  assign ali_sticky  = (ediff >= 9'd27) ? (|small27_raw)
                     : (shift == 5'd0)  ? 1'b0
                     : |(small27_raw & ((27'd1 << shift) - 27'd1));
  assign add_same    = {1'b0, big27} + {1'b0, ali27};
  assign add_diff    = {1'b0, big27} - {1'b0, ali27} - {27'b0, ali_sticky};
  assign add_sum     = diff_sign ? add_diff : add_same;
```
- **Why `s_ge` sorts operands:** Guarantees `big27 >= ali27` always, so `add_diff` is never negative and the result sign is simply `s_ge ? s1 : sb`.
- **Why `add_diff` subtracts `ali_sticky`:** When `small27_raw` shifts right and loses non-zero bits (`0 < eps < 1 ULP` of `ali27`), the exact difference `big27 - (ali27 + eps)` equals `(big27 - ali27 - 1) + (1 - eps)`. Subtracting `ali_sticky` produces the exact integer part, and `(1 - eps) ∈ (0, 1)` is still strictly non-zero, so `add_sticky_q <= ali_sticky` stays exact! (See Trace 1 below for a concrete 1-ULP example.)

### 3.4 `FMUL` 3-Cycle 24×8 Horner Multiplier (`g_mul`)

```systemverilog
  generate if (ENABLE_MUL) begin : g_mul
    assign mul_a   = (state_q == S_IDLE) ? m1        : m1_q;
    assign mul_dig = (state_q == S_IDLE) ? m2[23:16]
                   : (state_q == S_M1)   ? m2_q[15:8] : m2_q[7:0];
    assign ppi     = mul_a * mul_dig;
    assign prod    = mul_acc_q;
    assign mul_frac = prod[47] ? prod[47:24] : prod[46:23];
    assign mul_g    = prod[47] ? prod[23] : prod[22];
    assign mul_r    = prod[47] ? prod[22] : prod[21];
    assign mul_s    = prod[47] ? |prod[21:0] : |prod[20:0];
    assign mul_exp  = $signed({1'b0, f_exp_q}) - (prod[47] ? 10'sd126 : 10'sd127);
    always_ff @(posedge clk) begin
      if (!rst_n) ...
      else if (state_q == S_IDLE && start && is_mul) begin
        m1_q <= m1; m2_q <= m2[15:0];
        mul_acc_q <= {{16{1'b0}}, ppi};
      end else if (state_q == S_M1 || state_q == S_M2) begin
        mul_acc_q <= {mul_acc_q[39:0], 8'b0} + {{16{1'b0}}, ppi};
      end
    end
  end else begin : g_no_mul ... end endgenerate
```
- **How Horner's method saves area:** Instead of a 24×24 multiplier, **one** 24×8 multiplier runs across 3 cycles: `S_IDLE` computes `m1 * d2`, `S_M1` shifts left 8 and adds `m1 * d1`, `S_M2` shifts left 8 and adds `m1 * d0`.
- **Why `prod[47]` chooses `exp - 126` vs `exp - 127`:** Since `1.0 ≤ m1, m2 < 2.0`, `prod ∈ [1.0, 4.0)`. If `prod >= 2.0`, bit 47 is `1` (exponent increases by 1 → `-126`); else bit 46 is `1` (`-127`). `S_A` latches `{mul_frac, mul_g, mul_r, mul_s, mul_exp}` into shared `n_*_q`; `S_B` runs `round_pack`.

### 3.5 `FCVT` Issue Stage (`i2f` & `f2i`)

- **`i2f` (`FCVT.S.W/WU`):** Takes magnitude `i2f_mag = i2f_sgn ? (~a + 1) : a` (note: `INT_MIN = 0x8000_0000` negates to `0x8000_0000` with `lzc = 0` → `exp = 158`, exact `-2^31`!), shifts MSB to bit 31 (`i2f_sh = i2f_mag << i2f_lzc`), and latches `n_frac_q = i2f_sh[31:8]`, `n_g_q = i2f_sh[7]`, `n_r_q = i2f_sh[6]`, `n_s_q = |i2f_sh[5:0]` for `round_pack` in `S_A`.
- **`f2i` (`FCVT.W/WU.S`):**
  - Special cases (`f2i_dir_q = 1`): `NaN`/zero/negative-unsigned → `0`; `±Inf` or `ea >= 159` → saturates to `0xFFFFFFFF` (`WU`), `0x80000000` (neg `W`), or `0x7FFFFFFF` (pos `W`); signed `ea ∈ [151..158]` with `f2i_lsl_prod >= 2^31` → clamps to `±INT_MAX/MIN`.
  - Right-shift (`ea <= 150`, `f2i_shr = 150 - ea`):
    ```systemverilog
    f2i_mag_q <= f2i_m >> f2i_shr[4:0];
    f2i_g_q   <= f2i_m[f2i_shr[4:0] - 5'd1];
    f2i_r_q   <= (f2i_shr >= 8'd2) && a[f2i_shr[4:0] - 5'd2];
    ```
    **Why `f2i_g_q` indexes `f2i_m` (not `a`)**: When `ea = 126` (`0.5 ≤ |x| < 1.0`), `f2i_shr = 24`, so the guard bit is bit 23 — which in `f2i_m` is the **hidden `1` bit**, whereas in raw `a` bit 23 is the exponent LSB (`0`)!

### 3.6 FSM Handshake & `S_A` Explicit Barrel Normalizer

```systemverilog
  assign done = (state_q == S_IDLE)                  ? (start && !is_multi)
              : (state_q == S_M1 || state_q == S_M2) ? 1'b0
              : (state_q == S_A)                     ? (!is_mul_q)
                                                     : 1'b1;
  assign busy = ((state_q != S_IDLE) && !done) || (state_q == S_IDLE && start && is_multi);
```
- `done` is `1` for **exactly 1 cycle** (same cycle as `start` for 1-cyc ops; `S_A` for 2-cyc ops; `S_B` for 5-cyc `fmul`).
- In `S_A` for `fadd`/`fsub`, `add_sh1..add_sh16` normalizes `add_sum_q[26:0]` left by `add_lzc` using an **explicit 5-stage barrel shifter** (preventing Yosys's `share` pass from merging `S_A`'s `fadd` normalizer with issue-stage `i2f`'s `$shl`; proven equivalent in `formal/opt_equiv.sby`). If `add_sum_q == 0` (exact cancellation), outputs `+0.0`.

---

## 4. Deep Worked Examples

### Example 1: Why `add_diff` Subtracts `ali_sticky` (`1.0 - (2^-25 + 2^-30)`)
- True value is strictly *more* than half a ULP below `1.0`, so IEEE-754 RNE **must round down** to `0x3F7F_FFFF`.
- `big27 = 27'h400_0000`, `ali27 = 27'h000_0002` (the `2^-25` bit), **`ali_sticky = 1`** (the `2^-30` bit shifted off the bottom).
- With `- ali_sticky`: `add_diff = 27'h400_0000 - 2 - 1 = 27'h3FF_FFFD`. Normalizing left by 1 (`exp = 126`) gives `mant27 = 27'h7FF_FFFA` → `frac = 0xFFFFFF, g = 0, r = 1, s = 1` → **`g == 0`**, rounds **down** to `0x3F7F_FFFF` (0 ULP exact!).
- Without `- ali_sticky`: `mant27` would have had `g = 1, s = 1` and wrongly rounded **up** to `1.0` (1-ULP error!).

### Example 2: `FCVT.W.S` on `0.5` (`0x3F00_0000`) vs `0.75` (`0x3F40_0000`)
- Both have `ea = 126`, `f2i_shr = 150 - 126 = 24`, `f2i_mag_q = 0`, and `f2i_g_q = f2i_m[23] = 1` (the hidden bit!).
- For `0.5`: `f2i_r_q = a[22] = 0, f2i_st_q = 0, f2i_mag_q[0] = 0` → `f2i_inc = 0` → rounds to even **`0`**.
- For `0.75`: `f2i_r_q = a[22] = 1` → `f2i_inc = 1` → rounds up to **`1`**.

---

## 5. Verification & Waveform Tour

- **`tb/fpu_tb.sv`**: 0-ULP bit-exact golden vector sweep (`tb/fpu_vecs.hex` from `scripts/gen_fpu_vecs.py` using Python `fractions.Fraction`) verifying exact latency (`1`/`2`/`5`), `done`/`busy` handshake, and 32-bit `result === exp_res`.
- **`formal/opt_equiv.sby`**: Proves `add_sh1..add_sh16` barrel normalizer bit-exact equivalent to `<<`.

### Waveform Tour (`tb/walkthrough.vcd`)
Inspect `chip_e2e_tb.dut.u_datapath.gen_core[0].u_backend.u_fpu.*` alongside `gen_core[0].u_fetch.pc`:
- **1-cycle FP (`364.49 – 364.54 µs`):** `fmin.s` (`0x05C`) and `flt.s` (`0x060`) finish with `busy = 0`.
- **Multi-cycle FP stalls (`365.19 – 366.54 µs`):** `fsub.s` (2 cyc), `fcvt.s.w` (2 cyc), `fmul.s` (5 cyc), `fadd.s` (2 cyc), `fcvt.w.s` (2 cyc).
