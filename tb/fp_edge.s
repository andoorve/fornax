# FP edge-case system test for 4-core prog_sdram_tb: fcvt (both directions,
# unsigned, negative), FP-compare branching (feq/flt/fle), fmin/fmax, fsgnjn,
# and +0 == -0. All cores run identical code; results land in registers at halt.
#
# Expected register dump (all 4 cores):
#   x9  = 0x40E00000 (7.0)        x11 = 0xC0400000 (-3.0)
#   x13 = 0x4F800000 (2^32 from fcvt.s.wu of -1)
#   x14 = 0x42440000 (49.0)       x15 = 49
#   x16 = 0 (fcvt.wu.s of -3.0 -> 0)
#   x18 = 0xC0400000 (min)        x19 = 0x40E00000 (max)
#   x20 = 0xC0E00000 (-7.0)       x21 = 0x00000000 (7.0 + -7.0 = +0)
#   x25 = 0x00000000 (+0.0)       x26 = 0x80000000 (-0.0)
#   x27 = 1 (+0 == -0)            x23 = 0x43440000 (coll.fadd: 4 * 49.0 = 196.0)
# A compare failure diverts to `fail` and writes 0x00000BAD to SDRAM 0x500.
        li      x8, 7
        fcvt.s.w  x9, x8        # 7.0f
        li      x10, -3
        fcvt.s.w  x11, x10      # -3.0f
        li      x12, -1         # 0xFFFFFFFF
        fcvt.s.wu x13, x12      # 2^32 -> 0x4F800000
        fmul.s  x14, x9, x9     # 49.0
        fcvt.w.s  x15, x14      # 49
        fcvt.wu.s x16, x11      # -3.0 -> 0 (negative -> 0 for unsigned)

        # FP-compare branches
        flt.s   x17, x11, x9    # -3.0 < 7.0
        beqz    x17, fail
        feq.s   x17, x9, x9     # 7.0 == 7.0
        beqz    x17, fail
        fle.s   x17, x9, x11    # 7.0 <= -3.0 -> must NOT branch
        bnez    x17, fail

        # min/max and sign injection
        fmin.s  x18, x9, x11    # -3.0
        fmax.s  x19, x9, x11    # 7.0
        fsgnjn.s x20, x9, x9    # -7.0
        fadd.s  x21, x19, x20   # 7.0 + -7.0 = +0

        # +0 == -0
        fcvt.s.w  x25, x0       # +0.0
        fsgnjn.s  x26, x25, x25 # -0.0
        feq.s     x27, x25, x26 # 1

        j       done
fail:   li      x22, 0xBAD0
        sw      x22, 0x500(x0)
        halt
done:   coll.fadd x23, x14      # 49.0f * 4 = 196.0 (deterministic FP reduction)
        sw      x23, 0x500(x0)
        halt
