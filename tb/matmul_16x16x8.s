# Tensor-parallel [16, 16] x [16, 8] FP32 matrix multiplication (4-core K-split).
#
# Host prepopulates per-core input shards in each core's private SDRAM bank at
# word 0x400 (byte 0x1000) via +DATA=tb/matmul_16x16x8_data.hex (384 words, 96/bank):
#   word 0x400..0x43F : A_shard[16][4]  (A[i][4*c + t], 64 fp32 words)
#   word 0x440..0x45F : B_shard[4][8]   (B[4*c + t][j], 32 fp32 words)
#
# Private SMEM layout per core (896 / 1024 bytes):
#   0x000..0x0FC : A_shard[16][4]  (64 words, binary32)
#   0x100..0x17C : B_shard[4][8]   (32 words, binary32)
#   0x180..0x37C : C[16][8]        (128 words, binary32)
#
# Output in SDRAM (32 words per core's private bank = 128 words total):
#   bank c, byte 0x1180..0x11FC (word 0x460..0x47F) = C rows 4*c .. 4*c+3.

        coll.core_id x28        # cid = 0..3
        li     x11, 16
        li     x12, 8

        # 1. Stage 96-word shard: SMEM 0x000..0x17C <- SDRAM 0x1000..0x117C
        li     x6, 0x1000       # SDRAM src
        li     x7, 0            # SMEM dst
        li     x5, 96
stage_loop:
        lw     x8, 0(x6)
        sws    x8, 0(x7)
        addi   x6, x6, 4
        addi   x7, x7, 4
        addi   x5, x5, -1
        bnez   x5, stage_loop

        # 2. Compute C[16][8] = A[16][16] x B[16][8] into SMEM 0x180..0x37C (x7 == 0x180)
        li     x5, 0            # i = 0..15
        li     x13, 0           # a_row_base = 16 * i
row_loop:
        li     x6, 0            # j = 0..7
col_loop:
        slli   x14, x6, 2
        addi   x14, x14, 0x100  # b_col_base = 0x100 + 4*j

        # Unrolled 4-element local K slice (t = 0..3)
        lws    x15, 0(x13)      # A[i][k0]
        lws    x16, 0(x14)      # B[k0][j]
        fmul.s x17, x15, x16

        lws    x15, 4(x13)      # A[i][k1]
        lws    x16, 32(x14)     # B[k1][j]
        fmul.s x18, x15, x16
        fadd.s x17, x17, x18

        lws    x15, 8(x13)      # A[i][k2]
        lws    x16, 64(x14)     # B[k2][j]
        fmul.s x18, x15, x16
        fadd.s x17, x17, x18

        lws    x15, 12(x13)     # A[i][k3]
        lws    x16, 96(x14)     # B[k3][j]
        fmul.s x18, x15, x16
        fadd.s x17, x17, x18

        coll.fadd x17, x17      # reduce across 4 core slices -> full K=16 sum
        nop                     # get sws back to being a cycle, no perf issue here
        sws    x17, 0(x7)
        addi   x7, x7, 4
        addi   x6, x6, 1
        blt    x6, x12, col_loop
        addi   x13, x13, 16
        addi   x5, x5, 1
        blt    x5, x11, row_loop

        # 3. Burst each core's 4 rows of C (32 words) from SMEM to private SDRAM bank
        slli   x14, x28, 7      # 128 * cid
        addi   x14, x14, 0x180  # SMEM src
        li     x15, 0x1180      # SDRAM dst (word 0x460)
        li     x5, 32
store_loop:
        lws    x17, 0(x14)
        sw     x17, 0(x15)
        addi   x14, x14, 4
        addi   x15, x15, 4
        addi   x5, x5, -1
        bnez   x5, store_loop
        halt
