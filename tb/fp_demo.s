# FP demo for 4-core prog_tb: per-core sum of squares {1.0, 2.0, 3.0} = 14.0,
# then coll.fadd across 4 cores = 56.0 (0x42600000).
# Expected register dump: x14 = 0x41600000 (14.0f), x15 = 0x42600000 (56.0f).
        li      x8, 0x3F800000   # 1.0f
        li      x9, 0x40000000   # 2.0f
        li      x10, 0x40400000  # 3.0f
        fmul.s  x11, x8, x8      # 1.0
        fmul.s  x12, x9, x9      # 4.0
        fmul.s  x13, x10, x10    # 9.0
        fadd.s  x14, x11, x12    # 5.0
        fadd.s  x14, x14, x13    # 14.0
        coll.fadd x15, x14       # 56.0 (deterministic FP reduction)
        sw      x15, 0x500(x0)
        halt
