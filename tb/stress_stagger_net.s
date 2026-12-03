# Stress Test 2: Staggered halt + Core 3 solo SDRAM storm (rr_ptr==4 bug check)
# + 2-packet NET MMIO loopback (Core 0 -> Core 3 LEN=4, then Core 3 -> Core 3 LEN=2).
#
# Expected changed SDRAM:
#   bank 0..2 @ 0x400: 0x0001_0005 (NET_ID)
#   bank 3    @ 0x400..0x43C: 16 words (0x3300_0000..0x3300_000F)
#   bank 3    @ 0x440: XOR of pkt1 4 payloads = 0x1111_0001^..^0x1111_0004 = 0x0000_0004
#   bank 3    @ 0x444: XOR of pkt2 2 payloads = 0x2222_AAAA ^ 0x2222_5555 = 0x0000_FFFF
#   bank 3    @ 0x448: sum of 16 solo SDRAM readbacks (0+1+..+15 = 120 = 0x78)

        coll.core_id x1
        lui     x22, 0xF0000            # NET MMIO base
        lw      x23, 0(x22)             # NET_ID = 0x0001_0005

        bne     x1, x0, not_c0
        # Core 0: send LEN=4 packet to Core 3 (dst=5, msk=4'b1000, len=4 -> 0x8001_6004)
        lui     x2, 0x80016
        addi    x2, x2, 4
        sw      x2, 8(x22)              # hdr
        lui     x2, 0x00050
        sw      x2, 8(x22)              # src
        lui     x2, 0x11110
        addi    x3, x2, 1
        sw      x3, 8(x22)              # pay0 = 0x1111_0001
        addi    x3, x2, 2
        sw      x3, 8(x22)              # pay1 = 0x1111_0002
        addi    x3, x2, 3
        sw      x3, 8(x22)              # pay2 = 0x1111_0003
        addi    x3, x2, 4
        sw      x3, 8(x22)              # pay3 = 0x1111_0004
        sw      x23, 0x400(x0)
        halt

not_c0:
        addi    x2, x0, 3
        beq     x1, x2, core3_work
        # Cores 1 & 2: commit NET_ID and HALT early!
        sw      x23, 0x400(x0)
        halt

core3_work:
        # Core 3 runs solo after Cores 0..2 halt:
        # 1. Receive pkt1 (LEN=4 -> 6 words) from Core 0
rx1_wait:
        lw      x4, 4(x22)
        andi    x4, x4, 1
        beq     x4, x0, rx1_wait
        lw      x5, 12(x22)             # hdr
        lw      x5, 12(x22)             # src
        lw      x6, 12(x22)             # pay0
        lw      x7, 12(x22)             # pay1
        xor     x6, x6, x7
        lw      x7, 12(x22)             # pay2
        xor     x6, x6, x7
        lw      x7, 12(x22)             # pay3
        xor     x6, x6, x7              # x6 = 0x0000_0004

        # 2. Send pkt2 (LEN=2 -> self-loopback to Core 3, 0x8001_6002)
        lui     x2, 0x80016
        addi    x2, x2, 2
        sw      x2, 8(x22)              # hdr
        lui     x2, 0x00050
        sw      x2, 8(x22)              # src
        lui     x2, 0x2222B
        addi    x2, x2, -1366           # 0x2222_B000 - 0x556 = 0x2222_AAAA
        sw      x2, 8(x22)              # pay0
        lui     x2, 0x22225
        addi    x2, x2, 0x555           # 0x2222_5555
        sw      x2, 8(x22)              # pay1

        # 3. Solo 16-word SDRAM write + readback storm while pkt2 loops back
        addi    x8, x0, 0               # idx 0..15
        addi    x9, x0, 16
        addi    x10, x0, 0x400          # base byte addr
        lui     x11, 0x33000
wr_storm:
        or      x12, x11, x8
        sw      x12, 0(x10)
        addi    x10, x10, 4
        addi    x8, x8, 1
        bne     x8, x9, wr_storm

        addi    x8, x0, 0
        addi    x10, x0, 0x400
        addi    x13, x0, 0              # sum of low bytes
rd_storm:
        lw      x12, 0(x10)
        andi    x12, x12, 0xFF
        add     x13, x13, x12           # 0+1+..+15 = 120 = 0x78
        addi    x10, x10, 4
        addi    x8, x8, 1
        bne     x8, x9, rd_storm

        # 4. Receive pkt2 (LEN=2 -> 4 words)
rx2_wait:
        lw      x4, 4(x22)
        andi    x4, x4, 1
        beq     x4, x0, rx2_wait
        lw      x5, 12(x22)             # hdr
        lw      x5, 12(x22)             # src
        lw      x14, 12(x22)            # pay0 = 0x2222_AAAA
        lw      x15, 12(x22)            # pay1 = 0x2222_5555
        xor     x14, x14, x15           # 0x0000_FFFF

        sw      x6,  0x440(x0)          # 0x0000_0004
        sw      x14, 0x444(x0)          # 0x0000_FFFF
        sw      x13, 0x448(x0)          # 0x0000_0078
        halt
