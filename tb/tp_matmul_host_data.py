#!/usr/bin/env python3
# SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
# SPDX-License-Identifier: Apache-2.0
"""Generate per-core input shards (+DATA hex for tb/tp_matmul_host.s) and
check run results against a numpy-free reference matmul + ReLU.

  gen:  python3 tb/tp_matmul_host_data.py gen            # writes tp_matmul_host_data.hex
  chk:  python3 tb/tp_matmul_host_data.py chk dump_prefix # parse +MEMDUMP output
"""
import sys

# Arbitrary 4x4 integers (negatives so ReLU actually clamps).
A = [[1, -2, 3, 0],
     [-1, 4, 0, 2],
     [5, 1, -3, -4],
     [2, 0, -1, 3]]
B = [[2, -1, 3, 1],
     [0, 2, -2, -1],
     [1, 3, 0, -2],
     [-3, 1, 2, 4]]

N = 4
DATA_WORD = 0x400    # input shard base word per bank
OUT_WORD = 0x408     # result base word per bank


def expected():
    C = [[sum(A[i][k] * B[k][j] for k in range(N)) for j in range(N)] for i in range(N)]
    return [[max(v, 0) for v in row] for row in C]


def gen():
    # 32 words: core c gets words 8c..8c+7 -> its bank @ 0x1000
    with open("tb/tp_matmul_host_data.hex", "w") as f:
        for c in range(N):
            for i in range(N):
                f.write("%08x\n" % (A[i][c] & 0xFFFFFFFF))
            for j in range(N):
                f.write("%08x\n" % (B[c][j] & 0xFFFFFFFF))
    C = expected()
    print("expected ReLU(C), per core bank, words 0x408..0x417:")
    for row in C:
        print("  " + " ".join("%d" % v for v in row))


def chk(prefix):
    C = expected()
    errs = 0
    for c in range(N):
        got = {}
        with open("%s.chip0.bank%d.hex" % (prefix, c)) as f:
            for line in f:
                a, d = line.split()
                if "x" in d.lower():
                    continue  # untouched SDRAM
                got[int(a, 16)] = int(d, 16)
        for i in range(N):
            for j in range(N):
                word = OUT_WORD + 4 * i + j
                addr = (c << 21) | (word << 2)  # MEMDUMP byte addr: (bank<<21)|(word<<2)
                want = (C[i][j] & 0xFFFFFFFF)
                have = got.get(addr, None)
                if have != want:
                    print("FAIL core %d C[%d][%d] @ 0x%08x: got %s want %08x"
                          % (c, i, j, addr, hex(have) if have is not None else "<missing>", want))
                    errs += 1
    print("chk: %s" % ("ALL PASS" if errs == 0 else "%d FAILURES" % errs))
    sys.exit(1 if errs else 0)


if __name__ == "__main__":
    if sys.argv[1:2] == ["gen"]:
        gen()
    elif sys.argv[1:2] == ["chk"]:
        chk(sys.argv[2])
    else:
        print(__doc__)
        sys.exit(1)
