# Full-chip end-to-end verification program (tb/chip_e2e_tb.sv & tb/chip_gls_tb.sv).
# Exercises: broadcast I$ + cohort divergence/reconvergence, TDM dual-port
# scratchpad (0-gap b2b SWS->LWS + SBS), Zfinx FPU (all fixed bugs + fmul),
# integer + non-associative FP collectives, real NET MMIO loopback via
# net_ni <-> spi_mport pads, SDRAM bank stores, FENCE.I, and dedicated HALT.
#
# Per-core result record written to private SDRAM bank (byte 0x400..0x418):
#   0x400 (w0): SMEM b2b + SBS check  = 0x00A0_1010 + c * 0x0001_0101
#   0x404 (w1): FPU fmul+fadd chain   = -0.5, 1.0, 2.5, 4.0 (0xBF000000..0x40800000)
#   0x408 (w2): FPU neg/fcvt check    = 0xC000_0002 (fmin(-2,-1) ^ (flt(-2,-1)+fcvt.w.s(0.75)))
#   0x40C (w3): coll.fadd (non-assoc) = 0x4000_0000 (2.0f on all 4 cores)
#   0x410 (w4): coll.add (0+1+2+3)    = 0x0000_0006 (on all 4 cores)
#   0x414 (w5): NET_ID from OP_CFG    = 0x0001_0005 (board=1, rank=5, all 4 cores)
#   0x418 (w6): NET RX check          = Core 3: 0xCAFE_3333 (pay0 ^ pay1[15:0]); Cores 0..2: 0

        # 1. Core ID + divergent loop -> cohort split & barrier rejoin
        coll.core_id x1
        addi    x2, x1, 1
div_loop:
        addi    x2, x2, -1
        bne     x2, x0, div_loop
        coll.barrier x3

        # 2. TDM Scratchpad: 0-gap back-to-back SWS -> LWS + SBS on both even/odd ports
        addi    x4, x1, 0x10            # 0x10..0x13
        slli    x5, x4, 8
        or      x5, x5, x4              # 0x1010, 0x1111, 0x1212, 0x1313
        sws     x5, 32(x0)
        lws     x6, 32(x0)              # 0-gap b2b load (must equal x5)
        addi    x7, x1, 0xA0            # 0xA0..0xA3
        sbs     x7, 34(x0)              # byte 2 of word 8
        lws     x6, 32(x0)              # 0x00A0_1010 + c*0x0001_0101

        # 3. Zfinx FPU: fsub(1.0, 1.5), fmin/flt(-2,-1), fcvt.w.s(0.75), fmul+fadd
        lui     x8, 0x3F800             # 1.0f
        lui     x9, 0x3FC00             # 1.5f
        fsub.s  x10, x8, x9             # -0.5f (0xBF00_0000)
        lui     x11, 0xC0000            # -2.0f
        lui     x12, 0xBF800            # -1.0f
        fmin.s  x13, x11, x12           # -2.0f (0xC000_0000)
        flt.s   x14, x11, x12           # 1
        lui     x15, 0x3F400            # 0.75f
        fcvt.w.s x16, x15               # 1
        add     x19, x14, x16           # 2
        xor     x19, x19, x13           # 0xC000_0002
        fcvt.s.w x17, x1                # float(c) = 0.0, 1.0, 2.0, 3.0
        fmul.s  x18, x17, x9            # 0.0, 1.5, 3.0, 4.5
        fadd.s  x18, x18, x10           # -0.5, 1.0, 2.5, 4.0

        # 4. Collectives: coll.add + non-associative coll.fadd (1e7, -1e7, 1.0, 1.0)
        coll.add x20, x1                # 6
        # Load per-core non-associative float into x24:
        #   c0 = 0x4B18_9680 (1e7), c1 = 0xCB18_9680 (-1e7), c2/c3 = 0x3F80_0000 (1.0)
        lui     x24, 0x3F800            # default 1.0f (c2, c3)
        addi    x25, x0, 1
        bgt     x1, x25, do_cfadd
        lui     x24, 0x4B189            # upper 20 of 0x4B18_9680 (note bit11=0 -> exact)
        addi    x24, x24, 0x680         # 0x4B18_9680 = +1e7
        beq     x1, x0, do_cfadd
        lui     x25, 0x80000
        xor     x24, x24, x25           # 0xCB18_9680 = -1e7 (c1)
do_cfadd:
        coll.fadd x21, x24              # fixed tree: (1e7 + -1e7) + (1 + 1) = 2.0f (0x40000000)

        # 5. NET MMIO loopback through net_ni <-> spi_mport pads
        lui     x22, 0xF0000            # NET MMIO base 0xF000_0000
        lw      x23, 0(x22)             # NET_ID = 0x0001_0005
        addi    x28, x0, 0              # default word 6 = 0 (cores 0..2)

        bne     x1, x0, check_c3
        # Core 0: push 2-payload-word packet targeting Core 3 (msk=4'b1000, dst=5, len=2)
        # Header = (2<<30) | (5<<14) | (8<<10) | 2 = 0x8001_6002
        lui     x25, 0x80016
        addi    x25, x25, 2
        sw      x25, 8(x22)             # NET_TX_DATA word 0 (header)
        lui     x25, 0x00050
        sw      x25, 8(x22)             # NET_TX_DATA word 1 (SRC)
        lui     x25, 0xCAFE1
        addi    x25, x25, 0x111         # 0xCAFE_1111
        sw      x25, 8(x22)             # NET_TX_DATA word 2 (pay0)
        lui     x25, 0xCAFE2
        addi    x25, x25, 0x222         # 0xCAFE_2222
        sw      x25, 8(x22)             # NET_TX_DATA word 3 (pay1)

        # 5b. Bidir GPIO pad check (0xF000_0010, bidir[43]):
        # Verify default input read (IN=1 from external weak pull-up, OE=0, OUT=0),
        # drive pad LOW (OE=1, OUT=0) and verify readback, then release (OE=0).
        lw      x25, 16(x22)            # expect 0x4 (IN=1, OE=0, OUT=0)
        addi    x26, x0, 4
        bne     x25, x26, commit_results
        addi    x25, x0, 2              # OE=1, OUT=0 -> drives bidir[43] LOW
        sw      x25, 16(x22)
        lw      x26, 16(x22)            # hold LOW across 1:2 bridge + check OE=1, OUT=0
        andi    x26, x26, 3
        bne     x26, x25, commit_results
        sw      x0,  16(x22)            # release OE=0, OUT=0 -> external pull-up returns HIGH
        beq     x0, x0, commit_results

check_c3:
        addi    x25, x0, 3
        bne     x1, x25, commit_results
        # Core 3: wait for RX_AVAIL (bit 0 of NET_STATUS @ offset 4), pop 4 words
rx_wait:
        lw      x25, 4(x22)
        andi    x25, x25, 1
        beq     x25, x0, rx_wait
        lw      x26, 12(x22)            # pop hdr
        lw      x26, 12(x22)            # pop src
        lw      x27, 12(x22)            # pop pay0 = 0xCAFE_1111
        lw      x28, 12(x22)            # pop pay1 = 0xCAFE_2222
        lui     x25, 0x00010
        addi    x25, x25, -1            # 0x0000_FFFF
        and     x28, x28, x25           # 0x0000_2222
        xor     x28, x27, x28           # 0xCAFE_3333

commit_results:
        # 6. Commit 7-word result block to private SDRAM bank @ byte 0x400..0x418
        sw      x6,  0x400(x0)          # w0: SMEM b2b + SBS
        sw      x18, 0x404(x0)          # w1: FPU fmul+fadd
        sw      x19, 0x408(x0)          # w2: FPU neg/fcvt check
        sw      x21, 0x40C(x0)          # w3: coll.fadd
        sw      x20, 0x410(x0)          # w4: coll.add
        sw      x23, 0x414(x0)          # w5: NET_ID
        sw      x28, 0x418(x0)          # w6: NET RX payload check
        fence.i
        halt
