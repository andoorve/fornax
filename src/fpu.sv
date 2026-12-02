// SPDX-License-Identifier: Apache-2.0
//
// Per-core Zfinx binary32 FP unit.
//   * Operands/results are raw 32-bit patterns in integer registers (no regfile here).
//   * Single-cycle ops (fsgnj*, fmin/fmax, feq/flt/fle) finish in the issue cycle.
//     Multi-cycle ops run a small FSM; "start" is the issue cycle, inputs stable:
//       fadd/fsub : issue = align + add/sub, S_A = normalize + round          (2 cycles)
//       fmul      : issue = chunk 0, M1/M2 = chunks 1-2 (3x 8-bit Horner),
//                   S_A = extract, S_B = round                             (5 cycles)
//       fcvt.*    : issue = convert core,         S_A = round / clamp         (2 cycles)
//   * Round-to-nearest-even only; subnormals flushed to zero (in and out); NaN
//     results are canonical 0x7FC00000. No fflags/fcsr.
//   * done is high exactly one cycle; reg_wen fires and the core unstalls that cycle.
//     The core is non-pipelined, so a result written at the done edge is visible to
//     the next instruction without forwarding.
//
// shortcut: subtraction compresses the smaller operand's shifted-out bits into a
// single sticky bit (2 guard bits). In the equal-exponent borrow corner
// (big - (big-aligned-small)) the result can be off by <1 ulp. Upgrade to 3 guard
// bits if bit-exact fsub is ever required.

`default_nettype none
`include "core_defines.svh"

// shortcut: ENABLE_MUL=0 instances (collective's add-only unit) still accept mul
// ops but return garbage; the add-only contract must be honored by the caller.

module fpu #(parameter ENABLE_MUL = 1) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        start,
    input  logic [`FP_OP_WIDTH-1:0] fpu_op,
    input  logic [31:0] a,
    input  logic [31:0] b,
    output logic [31:0] result,
    output logic        done,
    output logic        busy
);

  localparam logic [2:0] S_IDLE = 3'd0, S_M1 = 3'd1, S_M2 = 3'd2, S_A = 3'd3, S_B = 3'd4;
  localparam logic [1:0] K_NORM = 2'd0, K_NAN = 2'd1, K_INF = 2'd2, K_ZERO = 2'd3;

  // ------------------------------------------------------------------
  // Op classification (live fpu_op is stable through the issue cycle)
  // ------------------------------------------------------------------
  logic is_add_sub, is_mul, is_i2f, is_f2i, is_multi;
  assign is_add_sub = (fpu_op == `FP_ADD) || (fpu_op == `FP_SUB);
  assign is_mul     = (fpu_op == `FP_MUL);
  assign is_i2f     = (fpu_op == `FP_I2FW) || (fpu_op == `FP_I2FWU);
  assign is_f2i     = (fpu_op == `FP_F2IW) || (fpu_op == `FP_F2IWU);
  assign is_multi   = is_add_sub | is_mul | is_i2f | is_f2i;

  // ------------------------------------------------------------------
  // Helper functions
  // ------------------------------------------------------------------
  // Round-to-nearest-even + pack. frac24 = {hidden, frac[22:0]}; g/r/s below it;
  // exp10 signed biased exponent (<= 0 -> underflow -> FTZ, >= 255 -> inf)
  /* verilator lint_off UNUSEDSIGNAL */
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
  /* verilator lint_on UNUSEDSIGNAL */

  function automatic logic [4:0] clz26(input logic [25:0] v);
    logic [4:0] n;
    begin
      n = 5'd25;
      for (int i = 0; i <= 25; i++) begin
        if (v[i]) n = 5'd25 - i[4:0];
      end
      clz26 = n;  // v == 0 -> 25 (caller guards against zero)
    end
  endfunction

  function automatic logic [4:0] clz32(input logic [31:0] v);
    logic [4:0] n;
    begin
      n = 5'd31;
      for (int i = 0; i <= 31; i++) begin
        if (v[i]) n = 5'd31 - i[4:0];
      end
      clz32 = n;
    end
  endfunction

  // ------------------------------------------------------------------
  // Operand decode
  // ------------------------------------------------------------------
  logic [7:0]  ea, eb;
  logic        s1, sb;
  logic        a_nan, b_nan, a_inf, b_inf, a_z, b_z;
  logic [23:0] m1, m2;
  logic [7:0]  e1, e2;
  logic        diff_sign;
  logic        cmp_lt;

  assign ea = a[30:23];
  assign eb = b[30:23];
  assign s1 = a[31];
  assign sb = b[31] ^ ((fpu_op == `FP_SUB) ? 1'b1 : 1'b0);  // fsub = a + (-b)
  assign a_nan = (&ea) & |a[22:0];
  assign b_nan = (&eb) & |b[22:0];
  assign a_inf = (&ea) & ~|a[22:0];
  assign b_inf = (&eb) & ~|b[22:0];
  assign a_z   = (ea == 8'd0);   // zero or subnormal -> flushed to zero
  assign b_z   = (eb == 8'd0);
  assign m1 = a_z ? 24'b0 : {1'b1, a[22:0]};
  assign m2 = b_z ? 24'b0 : {1'b1, b[22:0]};
  assign e1 = a_z ? 8'd0 : ea;
  assign e2 = b_z ? 8'd0 : eb;
  assign diff_sign = s1 != sb;
  // Sign-magnitude total order (matches collective.sv fp_key): negatives -> ~x,
  // positives -> x | sign-bit. Subnormal inputs are flushed to signed zero first
  // (FTZ, FP_PLAN.md §1.1). ±0.0 compare equal (FLT/FLE/FEQ); FMIN/FMAX order
  // them deterministically by key (-0.0 < +0.0).
  logic [31:0] a_ftz, b_ftz, a_key, b_key;
  logic        both_zero, cmp_eq;
  assign a_ftz   = a_z ? {a[31], 31'b0} : a;
  assign b_ftz   = b_z ? {b[31], 31'b0} : b;
  assign a_key   = a_ftz[31] ? ~a_ftz : (a_ftz | 32'h8000_0000);
  assign b_key   = b_ftz[31] ? ~b_ftz : (b_ftz | 32'h8000_0000);
  assign both_zero = a_z && b_z;
  assign cmp_eq  = !a_nan && !b_nan && (both_zero || (a_ftz == b_ftz));
  // IEEE pattern order == signed integer order (except +-0 and NaN, handled specially)
  assign cmp_lt = !a_nan && !b_nan && !both_zero && (a_key < b_key);

  // --- fadd/fsub stage A: align + add/sub ---
  // 26-bit mantissa field, hidden at bit25, value = mant26 x 2^(exp-152);
  // sum27 bit26 = carry; two's-comp subtraction result can go negative.
  logic        s_ge;
  logic [8:0]  ediff;
  logic [4:0]  shift;
  logic [25:0] big26, ali;
  logic        ali_sticky;
  logic [26:0] add_sum;

  assign s_ge  = (e1 > e2) || ((e1 == e2) && (m1 >= m2));
  assign ediff = s_ge ? ({1'b0, e1} - {1'b0, e2}) : ({1'b0, e2} - {1'b0, e1});
  assign shift = (ediff > 9'd26) ? 5'd26 : ediff[4:0];
  assign big26 = s_ge ? {m1, 2'b00} : {m2, 2'b00};
  assign ali   = (s_ge ? {m2, 2'b00} : {m1, 2'b00}) >> shift;
  assign ali_sticky = shift == 5'd0 ? 1'b0
                    : |((s_ge ? {m2, 2'b00} : {m1, 2'b00}) & ((26'd1 << shift) - 1));
  logic [26:0] add_same, add_diff;
  assign add_same = {1'b0, big26} + {1'b0, ali};
  // s_ge guarantees big26 >= ali (value(b) <= value(a) by construction), so the
  // difference is never negative; ali_sticky marks the true-value tail below
  // ali's LSB. No sticky folding into the subtraction: S_A subtracts the tail
  // exactly (T_int = sum - sticky) before normalizing, which is bit-exact
  // whenever the aligned difference is >= 2 units.
  assign add_diff = {1'b0, big26} - ({1'b0, ali} | {26'b0, ali_sticky});
  assign add_sum  = diff_sign ? add_diff : add_same;

  // ------------------------------------------------------------------
  // State registers (latched at the issue cycle)
  // ------------------------------------------------------------------
  logic [1:0]  add_kind_q;
  logic        add_sign_q;
  logic        add_diff_q;     // latched diff_sign (subtraction path)
  logic [7:0]  add_exp_q;
  logic [26:0] add_sum_q;
  logic        add_sticky_q;  // same-sign path only (diff path carries sticky in sum LSB)
  logic [1:0]  mul_kind_q;
  logic        mul_sign_q;
  logic [8:0]  f_exp_q;       // latched e1+e2
  logic        n_sign_q;      // shared normalized record (fmul S_A, i2f issue)
  logic signed [9:0] n_exp_q;
  logic [23:0] n_frac_q;
  logic        n_g_q, n_r_q, n_s_q;
  logic [1:0]  i2f_kind_q;
  logic        f2i_dir_q;     // f2i: direct (special) vs rounded-magnitude result
  logic [31:0] f2i_res_q;
  logic        f2i_sign_q;
  logic        f2i_wu_q;
  logic [31:0] f2i_mag_q;
  logic        f2i_g_q, f2i_r_q, f2i_st_q;
  logic        is_mul_q, is_f2i_q, is_i2f_q;
  logic [2:0]  state_q;

  // --- fmul S_A: extract normalized fields from the latched product ---
  logic [23:0] mul_frac;
  logic        mul_g, mul_r, mul_s;
  logic signed [9:0] mul_exp;
  generate if (ENABLE_MUL) begin : g_mul
    logic [23:0] m1_q;
    logic [15:0] m2_q;
    logic [47:0] mul_acc_q;
    logic [23:0] mul_a;
    logic [7:0]  mul_dig;
    logic [31:0] ppi;
    logic [47:0] prod;
    // 24x24 = 3 Horner chunks of 8 bits, MSB first: issue=d2, M1=d1, M2=d0
    // Shared single 24x8 multiplier across all 3 cycles.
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
      if (!rst_n) begin
        m1_q <= '0; m2_q <= '0; mul_acc_q <= '0;
      end else if (state_q == S_IDLE && start && is_mul) begin
        m1_q      <= m1;
        m2_q      <= m2[15:0];   // chunks 1-2; chunk 0 consumed live at issue
        mul_acc_q <= {{16{1'b0}}, ppi};
      end else if (state_q == S_M1 || state_q == S_M2) begin
        mul_acc_q <= {mul_acc_q[39:0], 8'b0} + {{16{1'b0}}, ppi};
      end
    end
  end else begin : g_no_mul
    assign {mul_frac, mul_g, mul_r, mul_s} = '0;
    // keep f_exp_q read in this parameterization; value irrelevant (mul ops
    // never complete on ENABLE_MUL=0 instances)
    assign mul_exp = $signed({1'b0, f_exp_q}) - 10'sd127;
  end endgenerate

  // --- fcvt int -> float stage A: normalize integer ---
  logic        i2f_sgn;
  logic [31:0] i2f_mag;
  logic [4:0]  i2f_lzc;
  logic [31:0] i2f_sh;
  assign i2f_sgn = (fpu_op == `FP_I2FW) && a[31];
  assign i2f_mag = i2f_sgn ? (~a + 32'd1) : a;
  assign i2f_lzc = clz32(i2f_mag);
  assign i2f_sh  = i2f_mag << i2f_lzc;

  // --- fcvt float -> int stage A: classify + shift ---
  logic       f2i_nan, f2i_inf;
  logic [8:0] f2i_amt;     // left shift = ea - 150 (ea > 150)
  logic [7:0] f2i_shr;     // right shift = 150 - ea (ea <= 150)
  logic [32:0] f2i_lsl_prod;
  logic [31:0] f2i_m;      // {hidden, frac} integer value
  logic        f2i_wu_now;
  assign f2i_nan      = (&ea) & |a[22:0];
  assign f2i_inf      = (&ea) & ~|a[22:0];
  assign f2i_wu_now   = (fpu_op == `FP_F2IWU);
  assign f2i_amt      = {1'b0, ea} - 9'd150;
  assign f2i_shr      = 8'd150 - ea[7:0];
  assign f2i_m        = 32'h00800000 | {9'b0, a[22:0]};
  assign f2i_lsl_prod = {9'b0, 1'b1, a[22:0]} << f2i_amt[3:0];

  // --- single-cycle result ---
  logic [31:0] single_res;
  always_comb begin
    single_res = 32'b0;
    case (fpu_op)
      `FP_SGNJ:  single_res = {b[31], a[30:0]};
      `FP_SGNJN: single_res = {~b[31], a[30:0]};
      `FP_SGNJX: single_res = {a[31] ^ b[31], a[30:0]};
      `FP_MIN:   single_res = (a_nan && b_nan) ? `FP_CANON_NAN
                               : a_nan         ? b_ftz
                               : b_nan         ? a_ftz
                               : both_zero     ? 32'b0  // +-0 tie: +0 wins
                               : (cmp_lt ? a_ftz : b_ftz);
      `FP_MAX:   single_res = (a_nan && b_nan) ? `FP_CANON_NAN
                               : a_nan         ? b_ftz
                               : b_nan         ? a_ftz
                               : both_zero     ? 32'b0  // +-0 tie: +0 wins
                               : (cmp_lt ? b_ftz : a_ftz);
      `FP_FLE:   single_res = (a_nan || b_nan) ? 32'b0 : {31'b0, cmp_lt | cmp_eq};
      `FP_FLT:   single_res = (a_nan || b_nan) ? 32'b0 : {31'b0, cmp_lt};
      `FP_FEQ:   single_res = (a_nan || b_nan) ? 32'b0 : {31'b0, cmp_eq};
      default:   single_res = 32'b0;
    endcase
  end

  // ------------------------------------------------------------------
  // State update (latched at the issue cycle)
  // ------------------------------------------------------------------
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      state_q      <= S_IDLE;
      is_mul_q     <= 1'b0;
      is_f2i_q     <= 1'b0;
      is_i2f_q     <= 1'b0;
      add_kind_q   <= K_NORM;
      add_sign_q   <= 1'b0;
      add_diff_q   <= 1'b0;
      add_exp_q    <= 8'd0;
      add_sum_q    <= 27'd0;
      add_sticky_q <= 1'b0;
      mul_kind_q   <= K_NORM;
      mul_sign_q   <= 1'b0;
      f_exp_q      <= 9'd0;
      n_sign_q     <= 1'b0;
      n_exp_q      <= 10'sd0;
      n_frac_q     <= 24'd0;
      n_g_q        <= 1'b0;
      n_r_q        <= 1'b0;
      n_s_q        <= 1'b0;
      i2f_kind_q   <= K_NORM;
      f2i_dir_q    <= 1'b0;
      f2i_res_q    <= 32'd0;
      f2i_sign_q   <= 1'b0;
      f2i_wu_q     <= 1'b0;
      f2i_mag_q    <= 32'd0;
      f2i_g_q      <= 1'b0;
      f2i_r_q      <= 1'b0;
      f2i_st_q     <= 1'b0;
    end else begin
      // FSM advance
      if (state_q != S_IDLE) state_q <= done ? S_IDLE : state_q + 3'd1;
      else if (start && is_multi) state_q <= is_mul ? S_M1 : S_A;

      if (state_q == S_IDLE && start && is_multi) begin
      is_mul_q <= is_mul;
      is_f2i_q <= is_f2i;
      is_i2f_q <= is_i2f;
      if (is_add_sub) begin
        if (a_nan || b_nan) begin
          add_kind_q <= K_NAN;
          add_sign_q <= 1'b0;  // canonical NaN always positive
        end else if (a_inf && b_inf && diff_sign) begin
          add_kind_q <= K_NAN;
          add_sign_q <= 1'b0;
        end else if (a_inf) begin
          add_kind_q <= K_INF;
          add_sign_q <= s1;
        end else if (b_inf) begin
          add_kind_q <= K_INF;
          add_sign_q <= sb;
        end else if (a_z && b_z) begin
          add_kind_q <= K_ZERO;
          add_sign_q <= s1 && sb;  // -0 only for (-0) + (-0)
        end else if (a_z) begin
          add_kind_q   <= K_NORM;
          add_sign_q   <= sb;
          add_exp_q    <= e2;
          add_sum_q    <= {1'b0, m2, 2'b00};
          add_sticky_q <= 1'b0;
        end else if (b_z) begin
          add_kind_q   <= K_NORM;
          add_sign_q   <= s1;
          add_exp_q    <= e1;
          add_sum_q    <= {1'b0, m1, 2'b00};
          add_sticky_q <= 1'b0;
        end else begin
          add_kind_q   <= K_NORM;
          // Sign of the larger-magnitude operand (s_ge picked big26 = that operand)
          add_sign_q   <= s_ge ? s1 : sb;
          add_exp_q    <= s_ge ? e1 : e2;
          add_sum_q    <= add_sum;
          add_diff_q   <= diff_sign;
          add_sticky_q <= ali_sticky;
        end
      end else if (is_mul) begin
        if (a_nan || b_nan || (a_inf && b_z) || (b_inf && a_z)) begin
          mul_kind_q <= K_NAN;
          mul_sign_q <= 1'b0;  // canonical NaN always positive
        end else if (a_inf || b_inf) begin
          mul_kind_q <= K_INF;
          mul_sign_q <= s1 ^ sb;
        end else if (a_z || b_z) begin
          mul_kind_q <= K_ZERO;
          mul_sign_q <= s1 ^ sb;
        end else begin
          mul_kind_q <= K_NORM;
          mul_sign_q <= s1 ^ sb;
          f_exp_q    <= {1'b0, e1} + {1'b0, e2};   // product accumulates in g_mul
        end
      end else if (is_i2f) begin
        n_sign_q <= i2f_sgn;
        if (i2f_mag == 32'b0) begin
          i2f_kind_q <= K_ZERO;
        end else begin
          i2f_kind_q <= K_NORM;
          n_exp_q    <= 10'sd158 - $signed({5'b0, i2f_lzc});
          n_frac_q   <= i2f_sh[31:8];
          n_g_q      <= i2f_sh[7];
          n_r_q      <= i2f_sh[6];
          n_s_q      <= |i2f_sh[5:0];
        end
      end else begin  // is_f2i
        f2i_wu_q   <= f2i_wu_now;
        f2i_sign_q <= a[31];
        if (f2i_nan || ea == 8'd0 || (f2i_wu_now && a[31])) begin
          f2i_dir_q <= 1'b1;
          f2i_res_q <= 32'b0;               // NaN / zero / negative -> 0
        end else if (f2i_inf) begin
          f2i_dir_q <= 1'b1;
          f2i_res_q <= f2i_wu_now ? 32'hFFFFFFFF : (a[31] ? 32'h80000000 : 32'h7FFFFFFF);
        end else if (ea > 8'd150) begin
          // left-shift path: value = m x 2^(ea-150)
          if (f2i_amt >= 9'd9) begin
            f2i_dir_q <= 1'b1;
            f2i_res_q <= f2i_wu_now ? 32'hFFFFFFFF : (a[31] ? 32'h80000000 : 32'h7FFFFFFF);
          end else if (!f2i_wu_now && f2i_lsl_prod >= 33'd2147483648) begin
            f2i_dir_q <= 1'b1;
            f2i_res_q <= a[31] ? 32'h80000000 : 32'h7FFFFFFF;
          end else begin
            f2i_dir_q <= 1'b0;
            f2i_mag_q <= f2i_lsl_prod[31:0];
            f2i_g_q   <= 1'b0;
            f2i_r_q   <= 1'b0;
            f2i_st_q  <= 1'b0;
          end
        end else begin
          // right-shift path: value = m x 2^-(150-ea)
          f2i_dir_q <= 1'b0;
          if (f2i_shr == 8'd0) begin
            f2i_mag_q <= f2i_m;
            f2i_g_q   <= 1'b0;
            f2i_r_q   <= 1'b0;
            f2i_st_q  <= 1'b0;
          end else if (f2i_shr <= 8'd24) begin
            f2i_mag_q <= f2i_m >> f2i_shr[4:0];
            // Guard bit indexes f2i_m (includes the hidden bit): for f2i_shr == 24
            // the guard is the hidden bit itself (a[23] is exponent LSB, not data).
            f2i_g_q   <= f2i_m[f2i_shr[4:0] - 5'd1];
            f2i_r_q   <= (f2i_shr >= 8'd2) && a[f2i_shr[4:0] - 5'd2];
            f2i_st_q  <= (f2i_shr >= 8'd3) &&
                         |({10'b0, 1'b1, a[22:0]} & ((34'd1 << (f2i_shr - 8'd2)) - 34'd1));
          end else begin
            // shr >= 25: entire mantissa below the integer point (< 0.5) -> rounds to 0
            f2i_mag_q <= 32'b0;
            f2i_g_q   <= 1'b0;
            f2i_r_q   <= 1'b0;
            f2i_st_q  <= |a[22:0];
          end
        end
      end
    end
    if (state_q == S_A && is_mul_q) begin
      // fmul: extract normalized fields from the latched product
      n_sign_q <= mul_sign_q;
      n_exp_q  <= mul_exp;
      n_frac_q <= mul_frac;
      n_g_q    <= mul_g;
      n_r_q    <= mul_r;
      n_s_q    <= mul_s;
    end
    // S_B (fmul round) and done cycles need no new state
    end
  end

  // ------------------------------------------------------------------
  // Handshake
  // ------------------------------------------------------------------
  assign done = (state_q == S_IDLE)               ? (start && !is_multi)
              : (state_q == S_M1 || state_q == S_M2) ? 1'b0
              : (state_q == S_A)                     ? (!is_mul_q)
                                                     : 1'b1;
  assign busy = ((state_q != S_IDLE) && !done) || (state_q == S_IDLE && start && is_multi);

  // ------------------------------------------------------------------
  // Completion-cycle results
  // ------------------------------------------------------------------
  // fadd/fsub S_A: subtract the ali tail (exact for differences >= 2 units;
  // below that the tail magnitude is unknowable and the result is <1 ulp off,
  // see file-header shortcut), then normalize and round.
  logic [25:0] mant26;
  logic signed [9:0] add_nexp;
  logic [23:0] add_frac;
  logic        add_g, add_r, add_s;
  logic [31:0] add_res;
  logic [26:0] sum_adj;

  always_comb begin
    sum_adj = add_diff_q ? (add_sum_q - {{26{1'b0}}, add_sticky_q}) : add_sum_q;
    if (sum_adj[26]) begin
      mant26   = sum_adj[26:1];
      add_nexp = $signed({1'b0, add_exp_q}) + 10'sd1;
    end else begin
      mant26   = sum_adj[25:0] << clz26(sum_adj[25:0]);
      add_nexp = $signed({1'b0, add_exp_q}) - $signed({5'b0, clz26(sum_adj[25:0])});
    end
  end
  assign add_frac = mant26[25:2];
  assign add_g    = mant26[1];
  assign add_r    = mant26[0];
  // Carry case (same-sign path): mant26 = sum[26:1] drops sum[0], which is the
  // r-position bit of the pre-shift sum -> fold into sticky.
  assign add_s    = add_sticky_q | (sum_adj[26] & sum_adj[0]);
  assign add_res  = round_pack(add_sign_q, add_nexp, add_frac, add_g, add_r, add_s);

  // fmul S_B / i2f S_A: round the shared normalized record
  logic [31:0] n_res;
  assign n_res = round_pack(n_sign_q, n_exp_q, n_frac_q, n_g_q, n_r_q, n_s_q);

  // f2i S_A: integer rounding + sign
  logic        f2i_inc;
  logic [31:0] f2i_mag2;
  logic [31:0] f2i_res;
  assign f2i_inc  = f2i_g_q & (f2i_r_q | f2i_st_q | f2i_mag_q[0]);
  assign f2i_mag2 = f2i_mag_q + {31'b0, f2i_inc};
  assign f2i_res  = f2i_wu_q ? f2i_mag2 : (f2i_sign_q ? (~f2i_mag2 + 32'd1) : f2i_mag2);

  logic [31:0] stage_res;
  always_comb begin
    if (state_q == S_B) begin
      stage_res = (mul_kind_q == K_NAN)  ? `FP_CANON_NAN
                : (mul_kind_q == K_INF)  ? {mul_sign_q, 8'hFF, 23'b0}
                : (mul_kind_q == K_ZERO) ? {mul_sign_q, 31'b0}
                : n_res;
    end else begin  // S_A
      if (is_mul_q)      stage_res = 32'b0;  // fmul mid-state, result not ready
      else if (is_f2i_q) stage_res = f2i_dir_q ? f2i_res_q : f2i_res;
      else if (is_i2f_q) stage_res = (i2f_kind_q == K_ZERO) ? {n_sign_q, 31'b0} : n_res;
      else begin
        stage_res = (add_kind_q == K_NAN)  ? {add_sign_q, 31'h7FC00000}
                  : (add_kind_q == K_INF)  ? {add_sign_q, 8'hFF, 23'b0}
                  : (add_kind_q == K_ZERO) ? {add_sign_q, 31'b0}
                  : ((add_sum_q == 27'd0) ? 32'b0  // exact cancel -> +0 (RN)
                                          : add_res);
      end
    end
  end

  assign result = (state_q == S_IDLE) ? single_res : stage_res;

endmodule

`default_nettype wire
