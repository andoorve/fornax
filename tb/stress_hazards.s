# Stress Test 1: Back-to-back hazard torture (SMEM TDM b2b + SDRAM b2b +
# same-rd FPU chain + skewed-arrival non-associative coll.fadd).
# Results committed per-core to SDRAM 0x400..0x414 (word 0x100..0x105):
#   0x400: SMEM b2b SWS->LWS + SBS->LBUS + SHS->LHUS = 0xBEEF_AA00 + c
#   0x404: SDRAM b2b SW->LW                          = 0x5A5A_0000 + c
#   0x408: FPU same-rd chain (rd==rs1)               = float(c)*1.5 + (-0.5)
#   0x40C: FPU bug regressions (fmin/flt/fcvt(0.75)) = 0xC000_0002
#   0x410: skewed non-associative coll.fadd          = 0x4000_0000 (2.0f)

        coll.core_id x1

        # 1. SMEM 0-gap back-to-back torture (even & odd cores hammering same TDM SRAM)
        addi    x2, x1, 0x00            # low byte = core_id
        sws     x2, 16(x0)
        lws     x3, 16(x0)              # 0-gap word readback
        addi    x4, x0, 0xAA
        sbs     x4, 17(x0)              # byte 1 = 0xAA
        lbus    x5, 17(x0)              # 0-gap byte readback (= 0xAA)
        lui     x6, 0x0000C
        addi    x6, x6, -273            # 0x0000_BEEF (0xC000 - 0x111 = 0xBEEF)
        shs     x6, 18(x0)              # upper half = 0xBEEF
        lws     x3, 16(x0)              # 0-gap full word = 0xBEEF_AA00 + c

        # 2. SDRAM 0-gap SW -> LW to private core bank
        lui     x7, 0x5A5A0
        or      x7, x7, x1              # 0x5A5A_0000 + c
        sw      x7, 0x480(x0)
        lw      x8, 0x480(x0)           # immediate readback

        # 3. FPU dependent same-register chain (rd == rs1, no forwarding)
        lui     x9, 0x3F800             # 1.0f
        lui     x10, 0x3FC00            # 1.5f
        fsub.s  x11, x9, x10            # -0.5f (equal-exp |a|<|b| bug check)
        fcvt.s.w x12, x1                # x12 = float(c)
        fmul.s  x12, x12, x10           # x12 = float(c) * 1.5 (rd == rs1!)
        fadd.s  x12, x12, x11           # x12 = float(c)*1.5 - 0.5 (rd == rs1!)

        # FPU negative compare + fcvt.w.s(0.75) check
        lui     x13, 0xC0000            # -2.0f
        lui     x14, 0xBF800            # -1.0f
        fmin.s  x15, x13, x14           # -2.0f
        flt.s   x16, x13, x14           # 1
        lui     x17, 0x3F400            # 0.75f
        fcvt.w.s x18, x17               # 1
        add     x16, x16, x18           # 2
        xor     x15, x15, x16           # 0xC000_0002

        # 4. Skewed arrival (1, 5, 11, 19 iters) -> non-associative coll.fadd
        slli    x19, x1, 2              # 0, 4, 8, 12
        add     x19, x19, x1            # 0, 5, 10, 15
        addi    x19, x19, 1             # 1, 6, 11, 16
skew_loop:
        addi    x19, x19, -1
        bne     x19, x0, skew_loop

        lui     x20, 0x3F800            # 1.0f (c2, c3)
        addi    x21, x0, 1
        bgt     x1, x21, run_cfadd
        lui     x20, 0x4B189
        addi    x20, x20, 0x680         # +1e7 (c0)
        beq     x1, x0, run_cfadd
        lui     x21, 0x80000
        xor     x20, x20, x21           # -1e7 (c1)
run_cfadd:
        coll.fadd x22, x20              # fixed tree: 2.0f (0x4000_0000)

        # Commit results
        sw      x3,  0x400(x0)
        sw      x8,  0x404(x0)
        sw      x12, 0x408(x0)
        sw      x15, 0x40C(x0)
        sw      x22, 0x410(x0)
        halt
