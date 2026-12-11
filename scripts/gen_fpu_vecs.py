#!/usr/bin/env python3
# SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
# SPDX-License-Identifier: Apache-2.0
"""Generate tb/fpu_vecs.hex: truly independent IEEE-754 binary32 FTZ+RNE golden
vectors for tb/fpu_tb.sv using exact rational arithmetic (fractions.Fraction).

Zero RTL-mirroring heuristics: every arithmetic op is computed in exact Q and
rounded to IEEE-754 binary32 with RNE + FTZ (matching FP_PLAN.md §1.1-1.2).
Output format: 4 hex words per line: op a b exp_res
"""
from fractions import Fraction
import random

OP_ADD   = 0x000
OP_SUB   = 0x040
OP_MUL   = 0x080
OP_SGNJ  = 0x100
OP_SGNJN = 0x102
OP_SGNJX = 0x104
OP_MIN   = 0x140
OP_MAX   = 0x142
OP_FLE   = 0x500
OP_FLT   = 0x502
OP_FEQ   = 0x504
OP_F2IW  = 0x600
OP_F2IWU = 0x601
OP_I2FW  = 0x680
OP_I2FWU = 0x681

CANON_NAN = 0x7FC00000

CORNERS = [
    0x00000000,  # +0.0
    0x80000000,  # -0.0
    0x00000001,  # +subnormal
    0x80000001,  # -subnormal
    0x00800000,  # +tiny normal (2^-126)
    0x80800000,  # -tiny normal
    0x3F000000,  # +0.5
    0xBF000000,  # -0.5
    0x3F400000,  # +0.75
    0xBF400000,  # -0.75
    0x3F800000,  # +1.0
    0xBF800000,  # -1.0
    0x3FC00000,  # +1.5
    0xBFC00000,  # -1.5
    0x40000000,  # +2.0
    0xC0000000,  # -2.0
    0x7F7FFFFF,  # +FLT_MAX
    0xFF7FFFFF,  # -FLT_MAX
    0x7F800000,  # +inf
    0xFF800000,  # -inf
    CANON_NAN,   # +qNaN
    0xFFC00000,  # -qNaN
]


def is_nan(x: int) -> bool:
    return ((x >> 23) & 0xFF) == 0xFF and (x & 0x7FFFFF) != 0


def is_inf(x: int) -> bool:
    return ((x >> 23) & 0xFF) == 0xFF and (x & 0x7FFFFF) == 0


def is_zero_ftz(x: int) -> bool:
    return ((x >> 23) & 0xFF) == 0


def ftz_bits(x: int) -> int:
    return (x & 0x80000000) if is_zero_ftz(x) else x


def to_fraction(x: int) -> Fraction:
    """Exact rational value of finite binary32 with FTZ on subnormals."""
    sign = (x >> 31) & 1
    e = (x >> 23) & 0xFF
    if e == 0:
        return Fraction(0)
    m = (1 << 23) | (x & 0x7FFFFF)
    shift = e - 127 - 23
    val = Fraction(m << shift, 1) if shift >= 0 else Fraction(m, 1 << (-shift))
    return -val if sign else val


def rne_div(num: int, den: int) -> int:
    """Round non-negative rational num/den to nearest integer, ties to even."""
    q, r = divmod(num, den)
    twice_r = r << 1
    if twice_r > den or (twice_r == den and (q & 1)):
        q += 1
    return q


def from_fraction_ftz_rne(val: Fraction, zero_sign: int = 0) -> int:
    """Round exact rational val to binary32 (RNE, FTZ underflow, inf overflow)."""
    if val == 0:
        return (zero_sign & 1) << 31
    sign = 1 if val < 0 else 0
    aval = -val if sign else val
    # Find integer exponent e_unbiased such that 2^e <= aval < 2^(e+1)
    p, q = aval.numerator, aval.denominator
    e = p.bit_length() - q.bit_length()
    # Adjust e by +/-1 so 2^e <= p/q < 2^(e+1)
    if e >= 0:
        if p < (q << e):
            e -= 1
    else:
        if (p << (-e)) < q:
            e -= 1
    # Check underflow before rounding: binary32 min normal is 2^-126.
    # Matches RTL FTZ: round_pack flushes biased exp <= 0 (e <= -127) to signed 0.
    e_biased = e + 127
    if e_biased <= 0:
        return sign << 31
    # Scale aval by 2^(23 - e) so mantissa is in [2^23, 2^24)
    scale = 23 - e
    if scale >= 0:
        mant = rne_div(p << scale, q)
    else:
        mant = rne_div(p, q << (-scale))
    if mant == (1 << 24):
        mant >>= 1
        e_biased += 1
    if e_biased >= 255:
        return (sign << 31) | 0x7F800000
    return (sign << 31) | (e_biased << 23) | (mant & 0x7FFFFF)


def golden(op: int, a: int, b: int) -> int:
    sa, sb_raw = (a >> 31) & 1, (b >> 31) & 1

    if op in (OP_ADD, OP_SUB):
        sb = sb_raw ^ (1 if op == OP_SUB else 0)
        if is_nan(a) or is_nan(b):
            return CANON_NAN
        if is_inf(a) and is_inf(b):
            return CANON_NAN if sa != sb else ((sa << 31) | 0x7F800000)
        if is_inf(a):
            return (sa << 31) | 0x7F800000
        if is_inf(b):
            return (sb << 31) | 0x7F800000
        if is_zero_ftz(a) and is_zero_ftz(b):
            return (sa & sb) << 31
        fa = to_fraction(a)
        fb = to_fraction(b)
        res = fa - fb if op == OP_SUB else fa + fb
        return from_fraction_ftz_rne(res, zero_sign=0)

    if op == OP_MUL:
        s = sa ^ sb_raw
        if is_nan(a) or is_nan(b):
            return CANON_NAN
        if (is_inf(a) and is_zero_ftz(b)) or (is_inf(b) and is_zero_ftz(a)):
            return CANON_NAN
        if is_inf(a) or is_inf(b):
            return (s << 31) | 0x7F800000
        if is_zero_ftz(a) or is_zero_ftz(b):
            return s << 31
        return from_fraction_ftz_rne(to_fraction(a) * to_fraction(b), zero_sign=s)

    if op == OP_SGNJ:
        return (sb_raw << 31) | (a & 0x7FFFFFFF)
    if op == OP_SGNJN:
        return ((1 - sb_raw) << 31) | (a & 0x7FFFFFFF)
    if op == OP_SGNJX:
        return ((sa ^ sb_raw) << 31) | (a & 0x7FFFFFFF)

    if op in (OP_MIN, OP_MAX):
        if is_nan(a) and is_nan(b):
            return CANON_NAN
        if is_nan(a):
            return ftz_bits(b)
        if is_nan(b):
            return ftz_bits(a)
        if is_zero_ftz(a) and is_zero_ftz(b):
            return 0x00000000  # FP_PLAN §2.2: +0.0 wins deterministically
        fa, fb = to_fraction(a) if not is_inf(a) else (Fraction(-1, 1) * (1 << 1000) if sa else Fraction(1 << 1000)), \
                 to_fraction(b) if not is_inf(b) else (Fraction(-1, 1) * (1 << 1000) if sb_raw else Fraction(1 << 1000))
        if op == OP_MIN:
            return ftz_bits(a) if fa < fb else ftz_bits(b)
        return ftz_bits(b) if fa < fb else ftz_bits(a)

    if op in (OP_FLE, OP_FLT, OP_FEQ):
        if is_nan(a) or is_nan(b):
            return 0
        fa = to_fraction(a) if not is_inf(a) else (Fraction(-1, 1) * (1 << 1000) if sa else Fraction(1 << 1000))
        fb = to_fraction(b) if not is_inf(b) else (Fraction(-1, 1) * (1 << 1000) if sb_raw else Fraction(1 << 1000))
        if op == OP_FEQ:
            return 1 if fa == fb else 0
        if op == OP_FLT:
            return 1 if fa < fb else 0
        return 1 if fa <= fb else 0

    if op in (OP_F2IW, OP_F2IWU):
        unsigned = (op == OP_F2IWU)
        if is_nan(a) or is_zero_ftz(a):
            return 0
        if unsigned and sa:
            return 0
        if is_inf(a):
            return 0xFFFFFFFF if unsigned else (0x80000000 if sa else 0x7FFFFFFF)
        fa = to_fraction(a)
        aval = -fa if fa < 0 else fa
        mag = rne_div(aval.numerator, aval.denominator)
        if unsigned:
            return min(mag, 0xFFFFFFFF)
        signed_val = -mag if sa else mag
        if signed_val > 0x7FFFFFFF:
            return 0x7FFFFFFF
        if signed_val < -0x80000000:
            return 0x80000000
        return signed_val & 0xFFFFFFFF

    if op in (OP_I2FW, OP_I2FWU):
        if op == OP_I2FWU:
            val = Fraction(a & 0xFFFFFFFF, 1)
        else:
            sval = a - (1 << 32) if (a & 0x80000000) else a
            val = Fraction(sval, 1)
        return from_fraction_ftz_rne(val, zero_sign=0)

    raise ValueError(f"unknown op {op:#x}")


def gen():
    rng = random.Random(20261201)
    vecs = []
    seen = set()

    def add(op, a, b):
        key = (op, a, b)
        if key in seen:
            return
        seen.add(key)
        vecs.append((op, a, b, golden(op, a, b)))

    two_ops = [OP_ADD, OP_SUB, OP_MUL, OP_SGNJ, OP_SGNJN, OP_SGNJX,
               OP_MIN, OP_MAX, OP_FLE, OP_FLT, OP_FEQ]
    unary_ops = [OP_F2IW, OP_F2IWU, OP_I2FW, OP_I2FWU]
    all_ops = two_ops + unary_ops

    # 1. Exhaustive corner Cartesian product
    for op in two_ops:
        for a in CORNERS:
            for b in CORNERS:
                add(op, a, b)
    for op in unary_ops:
        for a in CORNERS:
            add(op, a, 0)

    # 2. Targeted regression corners (all 5 historical bugs + borrow/tie corners)
    targeted = [
        (OP_SUB, 0x3F800000, 0x3FC00000),  # 1.0 - 1.5 = -0.5
        (OP_ADD, 0x3F800000, 0xBFC00000),
        (OP_SUB, 0xC0200000, 0xC0000000),  # -2.5 - -2.0 = -0.5
        (OP_ADD, 0x00800000, 0xBF800000),  # TINY + (-1.0) = -1.0 (must be exact!)
        (OP_ADD, 0x3FE00001, 0x3E800001),  # carry-out sticky RNE
        (OP_ADD, 0x3F800000, 0x33800000),  # RNE tie down
        (OP_ADD, 0x3F800001, 0x33800000),  # RNE tie up
        (OP_SUB, 0x3F800000, 0x33000000),  # 1.0 - 2^-25 (exact tie -> 1.0)
        (OP_SUB, 0x3F800000, 0x33000001),  # 1.0 - (2^-25 + eps) -> 0x3F7FFFFF
        (OP_SUB, 0x3F800000, 0x32FFFFFF),  # 1.0 - (2^-25 - eps) -> 1.0
        (OP_SUB, 0x3F800000, 0x32C00000),  # 1.0 - 1.5*2^-26 -> 1.0
        (OP_SUB, 0x3F800000, 0x33400000),  # 1.0 - 1.5*2^-25 -> 0x3F7FFFFF
        (OP_F2IW, 0x3F400000, 0),          # 0.75 -> 1
        (OP_F2IW, 0xBF400000, 0),          # -0.75 -> -1
        (OP_F2IW, 0x3F000000, 0),          # 0.5 -> 0 (RNE even)
        (OP_F2IW, 0xBF000000, 0),          # -0.5 -> 0
        (OP_F2IW, 0x3F000001, 0),          # 0.5+ -> 1
        (OP_F2IW, 0xBF000001, 0),          # -(0.5+) -> -1
        (OP_F2IW, 0x3EFFFFFF, 0),          # 0.49999 -> 0
        (OP_F2IW, 0xBF7FFFFF, 0),          # -(1-ulp) -> -1
        (OP_F2IW, 0x4F000000, 0),          # +2^31 -> sat max
        (OP_F2IW, 0xCF000000, 0),          # -2^31
        (OP_F2IW, 0xCF000001, 0),          # < -2^31 -> sat min
        (OP_F2IWU, 0x4F800000, 0),         # 2^32 -> sat max
        (OP_F2IWU, 0xBF400000, 0),         # -0.75 -> 0
        (OP_I2FW, 0x7FFFFFFF, 0),
        (OP_I2FW, 0x80000000, 0),
        (OP_I2FWU, 0xFFFFFFFF, 0),
        (OP_MIN, 0x3FC00000, 0x7FA00000),  # one NaN -> other operand
        (OP_MAX, 0x7FA00000, 0x3FC00000),
        (OP_FLT, 0xC0000000, 0xBF800000),  # -2.0 < -1.0 -> 1
        (OP_FLE, 0xBF800000, 0xC0000000),  # -1.0 <= -2.0 -> 0
        (OP_MIN, 0xC0000000, 0xBF800000),  # min(-2,-1) = -2
        (OP_MAX, 0xC0000000, 0xBF800000),  # max(-2,-1) = -1
    ]
    for op, a, b in targeted:
        add(op, a, b)

    # 3. 5,000 randomized stress vectors (near-equal exp, borrow corners, random)
    for _ in range(5000):
        op = rng.choice(all_ops)
        kind = rng.random()
        if kind < 0.30:
            # Near-equal exponents (cancellation / borrow stress)
            e = rng.randint(100, 150)
            ea = e + rng.randint(0, 3)
            eb = e + rng.randint(0, 3)
            a = (rng.getrandbits(1) << 31) | (ea << 23) | rng.getrandbits(23)
            b = (rng.getrandbits(1) << 31) | (eb << 23) | rng.getrandbits(23)
        elif kind < 0.55:
            # Exact borrow-rounding boundary: ediff in 22..28, a = 1.0 or near power of 2
            ea = rng.randint(120, 140)
            eb = ea - rng.randint(22, 28)
            a = (rng.getrandbits(1) << 31) | (ea << 23) | (0 if rng.random() < 0.5 else rng.getrandbits(3))
            b = (rng.getrandbits(1) << 31) | (eb << 23) | rng.getrandbits(23)
        elif kind < 0.75:
            a = rng.getrandbits(32)
            b = rng.getrandbits(32)
        else:
            op = rng.choice(unary_ops)
            if op in (OP_F2IW, OP_F2IWU) and rng.random() < 0.6:
                e = rng.randint(124, 160)
                a = (rng.getrandbits(1) << 31) | (e << 23) | rng.getrandbits(23)
            else:
                a = rng.getrandbits(32)
            b = 0
        add(op, a, 0 if op in unary_ops else b)

    return vecs


def main():
    vecs = gen()
    with open("tb/fpu_vecs.hex", "w") as f:
        for op, a, b, r in vecs:
            f.write(f"{op:03x} {a:08x} {b:08x} {r:08x}\n")
    print(f"wrote {len(vecs)} vectors to tb/fpu_vecs.hex")


if __name__ == "__main__":
    main()
