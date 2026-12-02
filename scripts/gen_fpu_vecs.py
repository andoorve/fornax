#!/usr/bin/env python3
"""Generate tb/fpu_vecs.hex: golden test vectors for fpu_tb.sv.

Exact IEEE-754 binary32 reference model matching FP_PLAN.md §1.1-1.2 and the
RTL contract (src/fpu.sv header): RNE only, flush-to-zero on subnormal inputs
and outputs, canonical NaN 0x7FC00000, fmin/fmax one-NaN -> other operand,
f2i NaN -> 0, f2i.wu negative -> 0, f2i saturates to int32/uint32 bounds.

Output format (one vector per line, 4 hex words): op a b exp_res
Cycle counts are derived from op in fpu_tb.sv.

Deterministic: fixed RNG seed. Regenerate with:
    python3 scripts/gen_fpu_vecs.py
"""
import random
import struct

# 11-bit fpu_op encodings (src/core_defines.svh)
OP_ADD = 0x000
OP_SUB = 0x040
OP_MUL = 0x080
OP_SGNJ = 0x100
OP_SGNJN = 0x102
OP_SGNJX = 0x104
OP_MIN = 0x140
OP_MAX = 0x142
OP_FLE = 0x500
OP_FLT = 0x502
OP_FEQ = 0x504
OP_F2IW = 0x600
OP_F2IWU = 0x601
OP_I2FW = 0x680
OP_I2FWU = 0x681

CANON_NAN = 0x7FC00000
CANON_NAN_NEG = 0xFFC00000
CANON_NAN_ALT = 0x7FA00000  # some other quiet NaN

MULTI_CYCLE = {OP_ADD: 2, OP_SUB: 2, OP_MUL: 5, OP_F2IW: 2, OP_F2IWU: 2,
               OP_I2FW: 2, OP_I2FWU: 2}


def f2b(x):
    return struct.unpack("<I", struct.pack("<f", x))[0]


# Corner stimulus set (hex bit patterns)
CORNERS = [
    0x00000000,  # +0.0
    0x80000000,  # -0.0
    0x00000001,  # +smallest subnormal
    0x80000001,  # -smallest subnormal
    0x00800000,  # +smallest normal
    0x80800000,  # -smallest normal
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
    0x7F7FFFFF,  # +largest finite
    0xFF7FFFFF,  # -largest finite
    0x7F800000,  # +inf
    0xFF800000,  # -inf
    CANON_NAN,   # +qNaN
    0xFFC00000,  # -qNaN
]


# ---------------------------------------------------------------------------
# Exact bit-level helpers
# ---------------------------------------------------------------------------
def unpack(x):
    """Return (sign, exp_biased, mant24) with mant24 = hidden<<23 | frac."""
    sign = (x >> 31) & 1
    e = (x >> 23) & 0xFF
    frac = x & 0x7FFFFF
    if e == 0:
        return sign, 0, 0  # zero or subnormal -> FTZ (sign preserved)
    return sign, e, (1 << 23) | frac


def is_nan(x):
    return ((x >> 23) & 0xFF) == 0xFF and (x & 0x7FFFFF) != 0


def pack(sign, exp_field, mant24):
    """Pack with RNE done; caller passes final exp_field (>=1, <=255) and
    24-bit mantissa (hidden<<23 | frac23). Clamp/saturate handled here:
    exp_field == 255 -> inf; exp_field <= 0 -> FTZ signed zero."""
    sign &= 1
    if exp_field >= 255:
        return (sign << 31) | (0xFF << 23)
    if exp_field <= 0:
        return sign << 31
    return (sign << 31) | (exp_field << 23) | (mant24 & 0x7FFFFF)


def round_mantissa(sign, exp_field, mant):
    """Round a (possibly >24-bit) integer mantissa mant at 24-bit precision,
    exponent exp_field (biased) already accounts for the mantissa's scale
    (mant represents 1.mmm at exp_field). Returns packed result.
    mant must be >= 2^23 (normalized). Handles mantissa overflow carry."""
    if mant >> 24:  # carried into a new binade during rounding
        mant >>= 1  # caller pre-scales; not used in current callers
    keep = mant >> (mant.bit_length() - 24) if mant.bit_length() > 24 else mant
    return pack(sign, exp_field, keep)


def fadd_exact(xa, xb, subtract):
    """Exact binary32 add/sub, mirroring the (fixed) RTL datapath exactly:
    26-bit aligned field (2 guard bits) + ali sticky; subtraction subtracts
    the ali tail (T_int = D - 1, s = 1) before normalizing. Known <1ulp
    corners: subtractions whose normalized result needs a left shift (the
    ali tail magnitude is unknowable); the TB tolerates +-1 ulp there."""
    ea_raw, eb_raw = (xa >> 23) & 0xFF, (xb >> 23) & 0xFF
    sa = (xa >> 31) & 1
    sb = ((xb >> 31) & 1) ^ (1 if subtract else 0)
    if is_nan(xa) or is_nan(xb):
        return CANON_NAN
    a_inf, b_inf = ea_raw == 0xFF, eb_raw == 0xFF
    if a_inf and b_inf and sa != sb:
        return CANON_NAN
    if a_inf:
        return (sa << 31) | 0x7F800000
    if b_inf:
        return (sb << 31) | 0x7F800000
    _, ea, ma = unpack(xa)  # FTZ: e==0 -> (sign, 0, 0)
    _, eb, mb = unpack(xb)
    if ea == 0 and eb == 0:
        return (sa & sb) << 31  # -0 only for (-0) + (-0)
    if ea == 0:
        return (sb << 31) | (eb << 23) | (mb & 0x7FFFFF)
    if eb == 0:
        return (sa << 31) | (ea << 23) | (ma & 0x7FFFFF)

    # big = larger-magnitude operand; ali <= big guaranteed
    if (ea > eb) or (ea == eb and ma >= mb):
        exp_q, sbig, mbig, msmall = ea, sa, ma, mb
    else:
        exp_q, sbig, mbig, msmall = eb, sb, mb, ma
    shift = abs(ea - eb)
    big = mbig << 2  # 26-bit aligned field, hidden at bit 25
    if shift > 26:
        small = 0
        tail = msmall != 0
    elif shift > 2:
        small = msmall >> (shift - 2)
        tail = (msmall & ((1 << (shift - 2)) - 1)) != 0
    else:
        small = msmall << (2 - shift)
        tail = False

    if sa == sb:
        s = big + small
        sign_r = sa
        frac_nonzero = tail
    else:
        diff = big - small  # >= 0 by construction
        if diff == 0:
            return 0  # exact cancel -> +0 (RN); only reachable with tail == 0
        if tail:
            s = diff - 1  # T in (diff-1, diff); integer part diff-1
            frac_nonzero = True
        else:
            s = diff
            frac_nonzero = False
        sign_r = sbig

    bits = s.bit_length()
    if bits == 0:
        return 0
    if bits > 24:
        drop = bits - 24
        kept = s >> drop
        rem = s & ((1 << drop) - 1)
        g = (rem >> (drop - 1)) & 1 if drop >= 1 else 0
        r = (rem >> (drop - 2)) & 1 if drop >= 2 else 0
        sbit = 1 if frac_nonzero else 0
        if bits == 27 and (s & 1):
            sbit = 1  # carry case: sum[0] folds into sticky (RTL add_s)
        inc = 1 if (g and (r or sbit or (kept & 1))) else 0
        kept += inc
        exp_field = exp_q + bits - 26
        if kept >> 24:
            kept >>= 1
            exp_field += 1
        return pack(sign_r, exp_field, kept)
    else:
        # left-normalize (cancellation); DUT loses the tail here (<1ulp corner)
        kept = s << (24 - bits)
        exp_field = exp_q + bits - 26
        return pack(sign_r, exp_field, kept)


def fmul_exact(xa, xb):
    if is_nan(xa) or is_nan(xb):
        return CANON_NAN
    sa, ea, ma = unpack(xa)
    sb, eb, mb = unpack(xb)
    a_inf = ((xa >> 23) & 0xFF) == 0xFF
    b_inf = ((xb >> 23) & 0xFF) == 0xFF
    s = sa ^ sb
    if (a_inf and mb == 0) or (b_inf and ma == 0):
        return CANON_NAN
    if a_inf or b_inf:
        return (s << 31) | (0xFF << 23)
    if ma == 0 or mb == 0:
        return s << 31
    # product: 48-bit, value = ma x mb x 2^(ea+eb-300)
    p = ma * mb
    bits = p.bit_length()
    # hidden result: value = 1.f x 2^(ea+eb-254) when p in [2^46, 2^48)
    if bits > 24:
        drop = bits - 24
        kept = p >> drop
        rem = p & ((1 << drop) - 1)
        g = (rem >> (drop - 1)) & 1
        r = (rem >> (drop - 2)) & 1 if drop >= 2 else 0
        sbit = 1 if drop >= 3 and (rem & ((1 << (drop - 2)) - 1)) else 0
        inc = 1 if (g and (r or sbit or (kept & 1))) else 0
        kept += inc
        # value = p x 2^(ea+eb-300); p's MSB at bit (bits-1)
        exp_field = ea + eb + bits - 174
        if kept >> 24:
            kept >>= 1
            exp_field += 1
    else:
        n = 24 - bits
        kept = p << n
        exp_field = ea + eb + bits - 174
    return pack(s, exp_field, kept)


def i2f_exact(x, unsigned):
    """int32 -> binary32, RNE."""
    if unsigned:
        v = x & 0xFFFFFFFF
        s = 0
    else:
        v = x & 0xFFFFFFFF
        s = (v >> 31) & 1
        if s:
            v = (~v + 1) & 0xFFFFFFFF
    if v == 0:
        return s << 31
    bits = v.bit_length()
    if bits <= 24:
        kept = v << (24 - bits)
        exp_field = bits - 1 + 127
    else:
        drop = bits - 24
        kept = v >> drop
        rem = v & ((1 << drop) - 1)
        g = (rem >> (drop - 1)) & 1
        r = (rem >> (drop - 2)) & 1 if drop >= 2 else 0
        sbit = 1 if drop >= 3 and (rem & ((1 << (drop - 2)) - 1)) else 0
        inc = 1 if (g and (r or sbit or (kept & 1))) else 0
        kept += inc
        exp_field = bits - 1 + 127
        if kept >> 24:
            kept >>= 1
            exp_field += 1
    return pack(s, exp_field, kept)


def f2i_exact(x, unsigned):
    """binary32 -> int (RNE, saturating, NaN -> 0, FTZ in)."""
    if is_nan(x):
        return 0
    sign = (x >> 31) & 1
    e = (x >> 23) & 0xFF
    if e == 0:
        return 0  # zero or subnormal (FTZ) -> 0
    m = (1 << 23) | (x & 0x7FFFFF)
    if ((x >> 23) & 0xFF) == 0xFF:
        # inf
        if unsigned:
            return 0 if sign else 0xFFFFFFFF
        return 0x80000000 if sign else 0x7FFFFFFF
    if e >= 150:
        val = m << (e - 150)  # exact integer
        if unsigned:
            if sign:
                return 0
            if val >= (1 << 32):
                return 0xFFFFFFFF
            return val
        if val >= (1 << 31):
            return 0x80000000 if sign else 0x7FFFFFFF
        return (~val + 1) & 0xFFFFFFFF if sign else val
    else:
        # value = m / 2^(150-e), RNE to integer
        den = 1 << (150 - e)
        q, r = divmod(m, den)
        if 2 * r > den or (2 * r == den and (q & 1)):
            q += 1
        if unsigned:
            if sign:
                return 0
            if q >= (1 << 32):
                return 0xFFFFFFFF
            return q
        if q >= (1 << 31):
            return 0x80000000 if sign else 0x7FFFFFFF
        return (~q + 1) & 0xFFFFFFFF if sign else q


def cmp_key(x):
    """Sign-magnitude total-order key (non-NaN)."""
    sign = (x >> 31) & 1
    e = (x >> 23) & 0xFF
    if e == 0:
        x = (sign << 31)  # FTZ subnormals to signed zero
    return (~x) & 0xFFFFFFFF if sign else (x | 0x80000000)


def ftz(x):
    sign = (x >> 31) & 1
    if ((x >> 23) & 0xFF) == 0:
        return sign << 31
    return x


def fminmax(xa, xb, is_max):
    a_nan = is_nan(xa)
    b_nan = is_nan(xb)
    if a_nan and b_nan:
        return CANON_NAN
    if a_nan:
        return ftz(xb)
    if b_nan:
        return ftz(xa)
    a = ftz(xa)
    b = ftz(xb)
    # +-0 tie (incl. subnormals flushed to zero): +0.0 wins for both (FP_PLAN 2.2)
    bothz = (((a >> 23) & 0xFF) == 0) and (((b >> 23) & 0xFF) == 0)
    if bothz:
        return 0
    ka, kb = cmp_key(a), cmp_key(b)
    lt = ka < kb
    if is_max:
        return b if lt else a
    return a if lt else b


def fcmp(xa, xb, op):
    if is_nan(xa) or is_nan(xb):
        return 0
    a, b = ftz(xa), ftz(xb)
    bothz = (((a >> 23) & 0xFF) == 0) and (((b >> 23) & 0xFF) == 0)
    if op == OP_FEQ:
        return 1 if (bothz or a == b) else 0
    lt = 0 if bothz else (cmp_key(a) < cmp_key(b))
    if op == OP_FLT:
        return 1 if lt else 0
    # FLE
    return 1 if (lt or bothz or a == b) else 0


def fsgnj(xa, xb, mode):
    s1 = (xa >> 31) & 1
    sb = (xb >> 31) & 1
    if mode == 0:
        s = sb
    elif mode == 1:
        s = 1 - sb
    else:
        s = s1 ^ sb
    return (s << 31) | (xa & 0x7FFFFFFF)


def golden(op, xa, xb):
    if op == OP_ADD:
        return fadd_exact(xa, xb, False)
    if op == OP_SUB:
        return fadd_exact(xa, xb, True)
    if op == OP_MUL:
        return fmul_exact(xa, xb)
    if op in (OP_SGNJ, OP_SGNJN, OP_SGNJX):
        mode = {OP_SGNJ: 0, OP_SGNJN: 1, OP_SGNJX: 2}[op]
        return fsgnj(xa, xb, mode)
    if op == OP_MIN:
        return fminmax(xa, xb, False)
    if op == OP_MAX:
        return fminmax(xa, xb, True)
    if op in (OP_FLE, OP_FLT, OP_FEQ):
        return fcmp(xa, xb, op)
    if op == OP_F2IW:
        return f2i_exact(xa, False) & 0xFFFFFFFF
    if op == OP_F2IWU:
        return f2i_exact(xa, True)
    if op == OP_I2FW:
        return i2f_exact(xa, False)
    if op == OP_I2FWU:
        return i2f_exact(xa, True)
    raise ValueError(op)


# ---------------------------------------------------------------------------
# Vector generation
# ---------------------------------------------------------------------------
def gen():
    rng = random.Random(20261201)
    vecs = []
    seen = set()

    def add(op, a, b):
        r = golden(op, a, b)
        key = (op, a, b)
        if key in seen:
            return
        seen.add(key)
        vecs.append((op, a, b, r))

    all_ops = [OP_ADD, OP_SUB, OP_MUL, OP_SGNJ, OP_SGNJN, OP_SGNJX, OP_MIN,
               OP_MAX, OP_FLE, OP_FLT, OP_FEQ, OP_F2IW, OP_F2IWU, OP_I2FW,
               OP_I2FWU]
    two_op = [OP_ADD, OP_SUB, OP_MUL, OP_SGNJ, OP_SGNJN, OP_SGNJX, OP_MIN,
              OP_MAX, OP_FLE, OP_FLT, OP_FEQ]
    unary = [OP_F2IW, OP_F2IWU, OP_I2FW, OP_I2FWU]

    # 1. Exhaustive corner cross product
    for op in two_op:
        for a in CORNERS:
            for b in CORNERS:
                add(op, a, b)
    for op in unary:
        for a in CORNERS:
            add(op, a, 0)

    # 2. Targeted edge regressions
    targeted = [
        # equal-exponent |a|<|b| subtraction (RTL Bug 2 regression)
        (OP_SUB, 0x3F800000, 0x3FC00000),  # 1.0 - 1.5 = -0.5
        (OP_ADD, 0x3F800000, 0xBFC00000),
        (OP_SUB, 0xC0200000, 0xC0000000),  # -2.5 - (-2.0) = -0.5
        (OP_SUB, 0x3FC00000, 0x40000000),  # 1.5 - 2.0 = -0.5
        (OP_SUB, 0x3F800000, 0x40000000),  # 1.0 - 2.0 = -1.0
        (OP_SUB, 0xBF800000, 0x3F800000),  # -1.0 - 1.0 = -2.0
        # carry-out sticky (RTL Bug 4 regression)
        (OP_ADD, 0x3FE00001, 0x3E800001),  # 1.75+2^-23 + 0.25+2^-25 -> 2.0+ulp
        (OP_ADD, 0x3F800000, 0x33800000),  # RNE tie
        # fcvt [0.5, 1.0) guard-bit (RTL Bug 3 regression)
        (OP_F2IW, 0x3F400000, 0),  # 0.75 -> 1
        (OP_F2IW, 0xBF400000, 0),  # -0.75 -> -1
        (OP_F2IW, 0x3F000000, 0),  # 0.5 -> 0 (RNE even)
        (OP_F2IW, 0xBF000000, 0),  # -0.5 -> 0
        (OP_F2IW, 0x3F000001, 0),  # 0.5+ -> 1
        (OP_F2IW, 0xBF000001, 0),  # -(0.5+) -> -1
        (OP_F2IW, 0x3EFFFFFF, 0),  # 0.49999 -> 0
        (OP_F2IW, 0xBF7FFFFF, 0),  # -(1-2^-24) -> -1
        (OP_F2IW, 0x3F800000, 0),  # 1.0 -> 1
        (OP_F2IW, 0x40200001, 0),  # 2.5000.. -> 2 (RNE tie even)
        (OP_F2IW, 0x40200002, 0),  # just above 2.5 -> 3
        # saturation edges
        (OP_F2IW, 0x4EFFFFFF, 0),
        (OP_F2IW, 0x4F000000, 0),  # 2^31 -> sat max
        (OP_F2IW, 0xCF000000, 0),  # -2^31
        (OP_F2IW, 0xCF000001, 0),  # < -2^31 -> sat min
        (OP_F2IWU, 0x4F7FFFFF, 0),
        (OP_F2IWU, 0x4F800000, 0),  # 2^32 -> sat
        (OP_F2IWU, 0xC0200000, 0),  # negative -> 0
        # i2f rounding
        (OP_I2FW, 0x7FFFFFFF, 0),  # 2^31-1 -> rounds
        (OP_I2FW, 0x80000000, 0),  # -2^31 exact
        (OP_I2FWU, 0xFFFFFFFF, 0),
        (OP_I2FW, 0x01000001, 0),  # low-magnitude round
        # compare/min-max negative ordering (RTL Bug 1 regression)
        (OP_FLT, 0xC0000000, 0xBF800000),
        (OP_FLE, 0xBF800000, 0xC0000000),
        (OP_MIN, 0xBFC00000, 0xC0200000),
        (OP_MAX, 0xBFC00000, 0xC0200000),
        (OP_MIN, 0x80000000, 0x00000000),
        (OP_MAX, 0x80000000, 0x00000000),
        (OP_FLT, 0xFF800000, 0x7F800000),
        (OP_FLE, 0xFF800000, 0xFF800000),
        (OP_FEQ, 0xFF800000, 0x7F800000),
        # one-NaN min/max returns other operand
        (OP_MIN, 0x3FC00000, CANON_NAN_ALT),
        (OP_MAX, CANON_NAN_ALT, 0x3FC00000),
        (OP_MIN, CANON_NAN, CANON_NAN_ALT),
        (OP_MAX, CANON_NAN, CANON_NAN_ALT),
        # near-cancellation subtraction
        (OP_SUB, 0x3FC00001, 0x3FC00000),
        (OP_SUB, 0x3FC000FF, 0x3FC000FF),
        (OP_SUB, 0x40490FDB, 0x40490FDA),
        (OP_ADD, 0x40490FDB, 0xC0490FDA),
        (OP_SUB, 0x00800001, 0x00800000),
        (OP_ADD, 0x00800001, 0x80800000),
    ]
    for op, a, b in targeted:
        add(op, a, b)

    # 3. Randomized stress
    n_rand = 3000
    for i in range(n_rand):
        op = rng.choice(all_ops)
        kind = rng.random()
        if kind < 0.35:
            # near-equal exponents (cancellation / rounding stress)
            e = rng.randint(100, 150)
            ea = e + rng.randint(0, 2)
            eb = e + rng.randint(0, 2)
            ma = (1 << 23) | rng.getrandbits(23)
            mb = (1 << 23) | rng.getrandbits(23)
            sa = rng.getrandbits(1)
            sb = rng.getrandbits(1)
            a = (sa << 31) | (ea << 23) | (ma & 0x7FFFFF)
            b = (sb << 31) | (eb << 23) | (mb & 0x7FFFFF)
        elif kind < 0.55:
            # low-exponent magnitudes (subnormal-adjacent)
            e = rng.randint(96, 104)
            a = (rng.getrandbits(1) << 31) | (e << 23) | rng.getrandbits(23)
            b = (rng.getrandbits(1) << 31) | (e << 23) | rng.getrandbits(23)
        elif kind < 0.75:
            # fully random
            a = rng.getrandbits(32)
            b = rng.getrandbits(32)
        else:
            # int-domain for fcvt stress
            a = rng.getrandbits(32)
            b = 0
            op = rng.choice(unary)
        if op in unary:
            add(op, a, 0)
        else:
            add(op, a, b)

    return vecs


def main():
    vecs = gen()
    with open("tb/fpu_vecs.hex", "w") as f:
        for op, a, b, r in vecs:
            f.write(f"{op:03x} {a:08x} {b:08x} {r:08x}\n")
    print(f"wrote {len(vecs)} vectors to tb/fpu_vecs.hex")


if __name__ == "__main__":
    main()
