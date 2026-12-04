# Tensor-parallel 4x4 matmul + ReLU, host-supplied inputs, scratchpad staging
# (tb/chip_e2e_tb.sv).
#
# Host (SPI CMD_WRITE) puts per-core shards in each core's private SDRAM bank
# at word 0x400 BEFORE RUN (+DATA=<hex> in chip_e2e_tb, 32 words):
#   bank c word 0x400..0x403 : A[0][c] A[1][c] A[2][c] A[3][c]   (A column c)
#   bank c word 0x404..0x407 : B[c][0] B[c][1] B[c][2] B[c][3]   (B row c)
# Core c owns slice k=c of the contraction dim:
#   C[i][j] = ReLU( sum_k A[i][k] * B[k][j] )
#
# Flow:
#   1. Stage the 8-word shard SDRAM -> private SMEM (words 0..7) once.
#   2. Compute loop reads SMEM only: per (i,j) fmul partial, coll.fadd reduce
#      across cores, fcvt to int, ReLU, park result in SMEM words 8..23.
#   3. Single 16-word burst SMEM -> SDRAM words 0x408..0x417.

        coll.core_id x28        # cid (non-blocking)
        li     x26, 0x1000      # SDRAM shard base byte, private bank

        # 1. Stage shard: SMEM word k <- SDRAM word 0x400+k, k = 0..7
        li     x5, 0
stage:
        slli   x25, x5, 2
        add    x6, x25, x26
        lw     x7, 0(x6)
        sws    x7, 0(x25)
        addi   x5, x5, 1
        li     x9, 8
        blt    x5, x9, stage

        # 2. Compute: SMEM word i = A[i][c], word 4+j = B[c][j],
        #    results parked at SMEM words 8..23 (byte 0x20 + 4*(4i+j))
        li     x29, 0           # i
row_loop:
        li     x30, 0           # j
col_loop:
        slli   x25, x29, 2
        lws    x5, 0(x25)       # A[i][cid]
        slli   x24, x30, 2
        addi   x24, x24, 0x10
        lws    x6, 0(x24)       # B[cid][j]
        fcvt.s.w x5, x5
        fcvt.s.w x6, x6
        fmul.s x7, x5, x6       # partial = A[i][cid] * B[cid][j]
        coll.fadd x8, x7        # sum over 4 core slices
        fcvt.w.s x8, x8         # back to int
        bgez   x8, relu_done    # ReLU: clamp negatives to 0
        li     x8, 0
relu_done:
        slli   x23, x25, 2      # 16i (x25 = 4i)
        slli   x24, x30, 2      # 4j (fresh — x24 is stale B pointer)
        add    x24, x24, x23
        addi   x24, x24, 0x20   # SMEM result byte = 0x20 + 16i + 4j
        sws    x8, 0(x24)
        addi   x30, x30, 1
        li     x9, 4
        blt    x30, x9, col_loop
        addi   x29, x29, 1
        li     x9, 4
        blt    x29, x9, row_loop

        # 3. Burst results to SDRAM: word 0x408 + k <- SMEM word 8 + k, k = 0..15
        li     x5, 0
store:
        slli   x25, x5, 2
        addi   x25, x25, 0x20
        lws    x7, 0(x25)
        add    x6, x25, x26     # SDRAM byte 0x1020 + 4k
        sw     x7, 0(x6)
        addi   x5, x5, 1
        li     x9, 16
        blt    x5, x9, store
        halt
