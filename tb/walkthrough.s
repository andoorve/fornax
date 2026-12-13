# Interactive Waveform Walkthrough Program (tb/walkthrough.s)
#
# Run:
#   make e2e PROG=tb/walkthrough.s PLUSARGS="+VCD=tb/walkthrough.vcd"
#
# Eight clean, sequential phases so each architectural mechanism shows up in its
# own timestamp window in tb/walkthrough.vcd (referenced by docs/walkthrough.md
# and the per-module Waveform Tour sections in docs/*.md):
#   Phase 1: Cold I$ miss + 4-core broadcast, 1-CPI ALU, JAL/JALR 2-cycle redirect
#   Phase 2: Divergent loop -> cohort split & barrier reconvergence
#   Phase 3: TDM scratchpad (1-cyc SWS, 3-cyc b2b LWS, byte SBS + LBUS)
#   Phase 4: Zfinx FPU (1-cyc fmin/flt, multi-cyc fcvt/fmul/fadd/fsub)
#   Phase 5: Collectives (coll.add, coll.shuffle ring rotate, non-assoc coll.fadd)
#   Phase 6: Bank-striped SDRAM (row-miss SW, row-hit SW + LW, row-change SW)
#   Phase 7: Off-chip NET MMIO loopback (net_ni <-> spi_mport CRC-16 frame)
#   Phase 8: FENCE.I I$ flush + HALT + quiescence + host SPI readback

        # ====================================================================
        # Phase 1: Cold I$ refill, 4-core broadcast, 1-CPI ALU, JAL/JALR
        # ====================================================================
        coll.core_id x1                 # x1 = core_id (0, 1, 2, 3)
        addi    x2, x1, 0x10            # 0x10..0x13 (1 CPI on I$ hit)
        slli    x3, x2, 8               # 0x1000..0x1300
        or      x3, x3, x2              # 0x1010, 0x1111, 0x1212, 0x1313
        jal     x4, sub_fn              # 2-cycle redirect penalty in fetch.sv
        xor     x5, x3, x5              # x5 = (0x1010..0x1313) ^ (0x11..0x14)
        beq     x0, x0, phase2          # taken branch -> 2-cycle redirect

sub_fn:
        addi    x5, x2, 1               # 0x11..0x14
        jalr    x0, 0(x4)               # return -> 2-cycle redirect

        # ====================================================================
        # Phase 2: Cohort divergence & barrier reconvergence
        # ====================================================================
phase2:
        addi    x6, x1, 1               # iteration count: c0=1, c1=2, c2=3, c3=4
div_loop:
        addi    x6, x6, -1
        bne     x6, x0, div_loop        # cores exit on different iterations -> cohort_mask_q splits
        coll.barrier x7                 # all 4 rejoin -> cohort_mask_q returns to 4'b1111 (x7 = 0xF)

        # ====================================================================
        # Phase 3: TDM Scratchpad (SWS 1-cyc, b2b LWS 3-cyc, SBS + LBUS)
        # ====================================================================
        sws     x3, 32(x0)              # 1-cycle store (S_IDLE -> resp_valid)
        lws     x8, 32(x0)              # 0-gap b2b 3-cycle load (S_IDLE -> S_SPWAIT -> S_RESP)
        addi    x9, x1, 0xA0            # 0xA0..0xA3
        sbs     x9, 34(x0)              # byte-2 write mask into word 8
        lbus    x10, 34(x0)             # byte-2 unsigned extract (0x0000_00A0..A3)
        lws     x8, 32(x0)              # full word: 0x00A0_1010 + c*0x0001_0101

        # ====================================================================
        # Phase 4: Zfinx FPU (1-cycle & multi-cycle operations)
        # ====================================================================
        lui     x11, 0x3F800            # 1.0f
        lui     x12, 0x3FC00            # 1.5f
        lui     x13, 0xC0000            # -2.0f
        lui     x14, 0xBF800            # -1.0f
        fmin.s  x15, x13, x14           # 1-cycle FP: -2.0f (0xC000_0000)
        flt.s   x16, x13, x14           # 1-cycle FP: 1
        fsub.s  x17, x11, x12           # 2-cycle FP: -0.5f (0xBF00_0000)
        fcvt.s.w x18, x1                # 2-cycle FP: float(c) = 0.0, 1.0, 2.0, 3.0
        fmul.s  x19, x18, x12           # 5-cycle FP: 0.0, 1.5, 3.0, 4.5
        fadd.s  x19, x19, x17           # 2-cycle FP: -0.5, 1.0, 2.5, 4.0
        fcvt.w.s x20, x19               # 2-cycle FP: int(-0.5,1,2.5,4) = 0, 1, 2, 4

        # ====================================================================
        # Phase 5: Collectives (coll.add, coll.shuffle, non-assoc coll.fadd)
        # ====================================================================
        coll.add x21, x1                # 2-cycle int reduction: 0+1+2+3 = 6
        addi    x22, x1, 1
        andi    x22, x22, 3             # neighbor core = (c + 1) & 3
        slli    x22, x22, 4             # rs2[5:4] = src core, rs2[3:0] = 0 (all 4)
        coll.shuffle x23, x3, x22       # ring shift: c0<-c1, c1<-c2, c2<-c3, c3<-c0
        # Non-associative FP inputs: c0=+1e7, c1=-1e7, c2=1.0, c3=1.0
        lui     x24, 0x3F800            # 1.0f (c2, c3)
        addi    x25, x0, 1
        bgt     x1, x25, do_cfadd
        lui     x24, 0x4B189
        addi    x24, x24, 0x680         # +1e7 (0x4B18_9680)
        beq     x1, x0, do_cfadd
        lui     x25, 0x80000
        xor     x24, x24, x25           # -1e7 (0xCB18_9680)
do_cfadd:
        coll.fadd x26, x24              # fixed tree: (1e7 + -1e7) + (1 + 1) = 2.0f (0x4000_0000)

        # ====================================================================
        # Phase 6: Bank-Striped SDRAM (row-miss SW, row-hit SW/LW, row-change SW)
        # ====================================================================
        sw      x8,  0x400(x0)          # row 1 miss -> ACTIVATE + WRITE (bank = core_id)
        sw      x19, 0x404(x0)          # row 1 HIT  -> WRITE directly (same open row)
        lw      x27, 0x400(x0)          # row 1 HIT  -> READ back x8 from private bank
        sw      x21, 0x408(x0)          # row 1 HIT  -> store coll.add (6)
        sw      x26, 0x40C(x0)          # row 1 HIT  -> store coll.fadd (2.0f)
        lui     x25, 0x1                # 0x1000 = row 4 (different row from 0x400 = row 1)
        sw      x23, 0(x25)             # row 4 MISS -> PRECHARGE row 1 + ACTIVATE row 4 + WRITE

        # ====================================================================
        # Phase 7: Off-Chip NET MMIO Loopback (net_ni <-> spi_mport)
        # ====================================================================
        lui     x28, 0xF0000            # NET MMIO base (addr[31:28] == 4'hF)
        lw      x29, 0(x28)             # NET_ID = 0x0001_0005 (board=1, rank=5)
        addi    x30, x0, 0              # default RX checksum = 0 (cores 0..2)

        bne     x1, x0, check_c3
        # Core 0 sends 2-payload-word packet to Core 3 (msk=4'b1000, dst=5, len=2)
        lui     x25, 0x80016
        addi    x25, x25, 2             # hdr = 0x8001_6002
        sw      x25, 8(x28)             # NET_TX_DATA[0]: header
        lui     x25, 0x00050
        sw      x25, 8(x28)             # NET_TX_DATA[1]: src
        lui     x25, 0xCAFE1
        addi    x25, x25, 0x111         # 0xCAFE_1111
        sw      x25, 8(x28)             # NET_TX_DATA[2]: payload 0
        lui     x25, 0xCAFE2
        addi    x25, x25, 0x222         # 0xCAFE_2222
        sw      x25, 8(x28)             # NET_TX_DATA[3]: payload 1 (triggers TX ready)
        beq     x0, x0, phase8

check_c3:
        addi    x25, x0, 3
        bne     x1, x25, phase8
rx_wait:
        lw      x25, 4(x28)             # poll NET_STATUS.RX_AVAIL (bit 0)
        andi    x25, x25, 1
        beq     x25, x0, rx_wait
        lw      x31, 12(x28)            # pop hdr
        lw      x31, 12(x28)            # pop src
        lw      x31, 12(x28)            # pop pay0 = 0xCAFE_1111
        lw      x30, 12(x28)            # pop pay1 = 0xCAFE_2222
        lui     x25, 0x00010
        addi    x25, x25, -1            # 0x0000_FFFF
        and     x30, x30, x25           # 0x0000_2222
        xor     x30, x31, x30           # 0xCAFE_3333

        # ====================================================================
        # Phase 8: Final SDRAM Commit, FENCE.I (I$ flush), and HALT
        # ====================================================================
phase8:
        sw      x29, 0x410(x0)          # store NET_ID (row 1 miss after row 2!)
        sw      x30, 0x414(x0)          # store NET RX checksum (0xCAFE_3333 on c3)
        fence.i                         # invalidates icache.valid0 -> forces refill for halt
        halt                            # all 4 halt -> quiescent -> STATUS.DONE = 1
