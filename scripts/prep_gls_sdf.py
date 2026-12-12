#!/usr/bin/env python3
# SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
# SPDX-License-Identifier: Apache-2.0
"""Prepare a flat post-PnR OpenSTA SDF (and temp NL) for Icarus -gspecify GLS.

- Keeps clock-tree buffers, ICG, and TDM phase FFs (~840 cells) so Icarus VPI
  annotation finishes in <1s with zero SDF parse aborts (Icarus rejects bit-
  selected IOPATH Q[0] on SRAM macros and IO pads have specify stripped).
- Sanitizes escaped instance names containing dots/brackets (e.g.
  `\\clkbuf_leaf_0_i_chip_core.clk_cpu_regs `) to plain identifiers in both the
  filtered SDF and a temporary netlist copy so Icarus resolves every clk_cpu,
  ICG, and TDM instance with zero SDF ERRORs.
"""
import re
import sys

KEEP = (
    "clkbuf", "delaybuf", "u_cpu_clk_gate", "u_sp_clk_div",
    "u_sp_hold_clk_div",
)


def clean_name(raw):
    s = raw.replace(r"\.", ".").replace(r"\[", "[").replace(r"\]", "]")
    return re.sub(r"[.\[\]]", "_", s)


def main():
    if len(sys.argv) not in (3, 5):
        sys.exit("usage: prep_gls_sdf.py <in.sdf> <out.sdf> [<in.nl.v> <out.nl.v>]")
    src, dst = sys.argv[1], sys.argv[2]
    sanitize = (len(sys.argv) == 5)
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
                            if sanitize and "(INSTANCE " in b:
                                b = re.sub(
                                    r"\(INSTANCE ([^)]+)\)",
                                    lambda m: f"(INSTANCE {clean_name(m.group(1))})",
                                    b,
                                )
                            fo.write(b)
                        kept += 1
                    in_cell = False
                    buf = []
                continue
            fo.write(line)
    if sanitize:
        nl_in, nl_out = sys.argv[3], sys.argv[4]
        nl = open(nl_in).read()
        def fix_inst(m):
            cell, name = m.group(1), m.group(2)
            if any(k in name for k in KEEP):
                return f"{cell} {clean_name(name)} ("
            return m.group(0)
        nl2 = re.sub(r"^(\s*gf180mcu\S+\s+)\\(\S+)\s+\(", fix_inst, nl, flags=re.M)
        open(nl_out, "w").write(nl2)
    print(f"prep_gls_sdf: kept {kept} clock-tree/ICG/TDM cells -> {dst}")


if __name__ == "__main__":
    main()
