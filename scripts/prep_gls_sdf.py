#!/usr/bin/env python3
# SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
# SPDX-License-Identifier: Apache-2.0
"""Prepare a flat post-PnR OpenSTA SDF for Icarus Verilog -gspecify GLS.

- Switches (DIVIDER .) -> (DIVIDER /) so flat escaped instance names containing
  literal dots (e.g. clkbuf_leaf_*_i_chip_core.clk_cpu_regs) resolve inside dut
  rather than as nested scopes.
- Keeps clock-tree buffers, ICG, and TDM phase FFs (~830 cells) so Icarus VPI
  annotation finishes in <1s with zero SDF parse aborts (Icarus rejects bit-
  selected IOPATH Q[0] on SRAM macros and IO pads have specify stripped), while
  retaining real post-CTS clock skew, clk_PAD->clk_cpu skew, and ICG delays.
"""
import sys

KEEP = (
    "clkbuf", "delaybuf", "u_cpu_clk_gate", "u_sp_clk_div",
    "u_sp_hold_clk_div",
)


def main():
    if len(sys.argv) != 3:
        sys.exit("usage: prep_gls_sdf.py <in.sdf> <out.sdf>")
    src, dst = sys.argv[1], sys.argv[2]
    kept = 0
    with open(src) as fi, open(dst, "w") as fo:
        in_cell = False
        buf = []
        keep = False
        for line in fi:
            if line.strip() == "(DIVIDER .)":
                fo.write(" (DIVIDER /)\n")
                continue
            if line == " (CELL\n":
                in_cell = True
                buf = [line]
                keep = False
                continue
            if in_cell:
                buf.append(line)
                if "(INSTANCE " in line and any(k in line for k in KEEP):
                    keep = True
                if line == " )\n":
                    if keep:
                        skip_tc = False
                        for b in buf:
                            if b.strip() == "(TIMINGCHECK":
                                skip_tc = True
                                continue
                            if skip_tc:
                                if b == "  )\n":
                                    skip_tc = False
                                continue
                            fo.write(b)
                        kept += 1
                    in_cell = False
                    buf = []
                continue
            fo.write(line)
    print(f"prep_gls_sdf: kept {kept} clock-tree/ICG/TDM cells -> {dst}")


if __name__ == "__main__":
    main()
