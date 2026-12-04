# Tensor-parallel 4x4 matmul + ReLU (tb/prog_tb.sv, 4-core lockstep).
#
# K-split tensor parallelism: core c owns slice k=c of the contraction dim.
#   A[i][k] = i + k - 3   B[k][j] = k + j
#   C[i][j] = ReLU( sum_k A[i][k] * B[k][j] )
# Each core computes one partial product A[i][c]*B[c][j] per (i,j) in FP
# (no integer mul in ISA), reduces with coll.fadd (deterministic tree),
# converts to int, applies ReLU, stores to its private SDRAM bank.
#
# Expected C after ReLU (all 4 banks, addr 0x400..0x43F):
#   row0: 0 0 0 0   row1: 2 0 0 0   row2: 8 10 12 14   row3: 14 20 26 32

        coll.core_id x28        # cid (non-blocking)
        li     x27, 0x400       # output base, private SDRAM bank
        li     x29, 0           # i
row_loop:
        li     x30, 0           # j
col_loop:
        add    x5, x29, x28
        addi   x5, x5, -3       # a = i + cid - 3
        fcvt.s.w x5, x5
        add    x6, x28, x30     # b = cid + j
        fcvt.s.w x6, x6
        fmul.s x7, x5, x6       # partial = a * b
        coll.fadd x8, x7        # sum over 4 core slices
        fcvt.w.s x8, x8         # back to int
        bgez   x8, relu_done    # ReLU: clamp negatives to 0
        li     x8, 0
relu_done:
        sw     x8, 0(x27)
        addi   x27, x27, 4
        addi   x30, x30, 1
        li     x9, 4
        blt    x30, x9, col_loop
        addi   x29, x29, 1
        li     x9, 4
        blt    x29, x9, row_loop
        halt
