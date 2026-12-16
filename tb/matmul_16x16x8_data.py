#!/usr/bin/env python3
# SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
# SPDX-License-Identifier: Apache-2.0
"""Generate random [-10, 10] fp32 shards (+DATA hex for tb/matmul_16x16x8.s)
and verify +MEMDUMP outputs bit-exact against hardware reduction order.

  gen:  python3 tb/matmul_16x16x8_data.py gen [seed]
  chk:  python3 tb/matmul_16x16x8_data.py chk <memdump_prefix> [seed]
"""
import random
import struct
import sys

M, K, N = 16, 16, 8
OUT_WORD = 0x460


def f32(x):
    return struct.unpack("<f", struct.pack("<f", x))[0]


def f32_bits(x):
    return struct.unpack("<I", struct.pack("<f", x))[0]


def make_matrices(seed):
    rng = random.Random(seed)
    A = [[f32(rng.uniform(-10.0, 10.0)) for _ in range(K)] for _ in range(M)]
    B = [[f32(rng.uniform(-10.0, 10.0)) for _ in range(N)] for _ in range(K)]
    return A, B


def expected(A, B):
    C = [[0.0] * N for _ in range(M)]
    for i in range(M):
        for j in range(N):
            p = []
            for c in range(4):
                acc = f32(A[i][4 * c] * B[4 * c][j])
                for t in range(1, 4):
                    acc = f32(acc + f32(A[i][4 * c + t] * B[4 * c + t][j]))
                p.append(acc)
            # coll.fadd deterministic tree: (p0 + p1) + (p2 + p3)
            C[i][j] = f32(f32(p[0] + p[1]) + f32(p[2] + p[3]))
    return C


def gen(seed):
    A, B = make_matrices(seed)
    with open("tb/matmul_16x16x8_data.hex", "w") as f:
        for c in range(4):
            for i in range(M):
                for t in range(4):
                    f.write("%08x\n" % f32_bits(A[i][4 * c + t]))
            for t in range(4):
                for j in range(N):
                    f.write("%08x\n" % f32_bits(B[4 * c + t][j]))
    print("wrote tb/matmul_16x16x8_data.hex (384 words, seed=%d)" % seed)


def chk(prefix, seed):
    A, B = make_matrices(seed)
    C = expected(A, B)
    errs = 0
    for c in range(4):
        got = {}
        with open("%s.chip0.bank%d.hex" % (prefix, c)) as f:
            for line in f:
                a, d = line.split()
                if "x" in d.lower():
                    continue
                got[int(a, 16)] = int(d, 16)
        for r in range(4):
            i = 4 * c + r
            for j in range(N):
                word = OUT_WORD + 8 * r + j
                addr = (c << 21) | (word << 2)
                want = f32_bits(C[i][j])
                have = got.get(addr)
                if have != want:
                    print("FAIL C[%d][%d] @ 0x%08x: got %s want %08x"
                          % (i, j, addr, hex(have) if have is not None else "<missing>", want))
                    errs += 1
    print("chk: %s" % ("ALL PASS (128/128 bit-exact fp32)" if errs == 0 else "%d FAILURES" % errs))
    sys.exit(1 if errs else 0)


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else ""
    if cmd == "gen":
        gen(int(sys.argv[2]) if len(sys.argv) > 2 else 42)
    elif cmd == "chk" and len(sys.argv) >= 3:
        chk(sys.argv[2], int(sys.argv[3]) if len(sys.argv) > 3 else 42)
    else:
        print(__doc__)
        sys.exit(1)
