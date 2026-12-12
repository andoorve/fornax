#!/usr/bin/env python3
# SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
# SPDX-License-Identifier: Apache-2.0
"""Prepare a flat post-PnR OpenSTA SDF (and temp NL / SRAM spec) for Icarus GLS.

- Keeps clock-tree buffers, ICG, and TDM phase FFs (~840 cells) so Icarus VPI
  annotation finishes in <1s with zero SDF parse aborts (Icarus rejects bit-
  selected IOPATH Q[0] on SRAM macros and IO pads have specify stripped).
- Sanitizes escaped instance names containing dots/brackets in both the
  filtered SDF and a temporary netlist copy so Icarus resolves every clk_cpu,
  ICG, and TDM instance with zero SDF ERRORs.
- Patches the un-revised 45ns `specparam ta` placeholder in temporary copies of
  the 3.3V OCD SRAM Verilog models to the worst corner `IOPATH CLK Q[*]` delay
  extracted directly from the SDF (e.g. ~7.6ns at max_tt, ~4.7ns at min_ff).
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
    if len(sys.argv) not in (3, 5, 7):
        sys.exit(
            "usage: prep_gls_sdf.py <in.sdf> <out.sdf>"
            " [<in.nl.v> <out.nl.v> [<sram256_spec.v> <sram512_spec.v>]]"
        )
    src, dst = sys.argv[1], sys.argv[2]
    sanitize = len(sys.argv) >= 5
    patch_sram = len(sys.argv) == 7
    kept = 0
    sram_max_ns = {"sram256x8m8wm1": 0.0, "sram512x8m8wm1": 0.0}
    with open(src) as fi, open(dst, "w") as fo:
        in_cell = False
        buf = []
        keep = False
        cell_sram = None
        for line in fi:
            if line.strip() == "(DIVIDER .)":
                fo.write(" (DIVIDER /)\n")
                continue
            if line == " (CELL\n":
                in_cell = True
                buf = [line]
                keep = False
                cell_sram = None
                continue
            if in_cell:
                buf.append(line)
                if "(CELLTYPE " in line:
                    for key in sram_max_ns:
                        if key in line:
                            cell_sram = key
                if cell_sram and "(IOPATH CLK Q[" in line:
                    for val in re.findall(r"([0-9]+\.[0-9]+)", line):
                        fv = float(val)
                        if fv > sram_max_ns[cell_sram]:
                            sram_max_ns[cell_sram] = fv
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
    if patch_sram:
        for path, key in ((sys.argv[5], "sram256x8m8wm1"), (sys.argv[6], "sram512x8m8wm1")):
            ta_ps = int(round(sram_max_ns[key] * 1000.0))
            if ta_ps > 0:
                txt = open(path).read()
                txt = re.sub(
                    r"specparam\s+ta\s*=\s*[^;]+;",
                    f"specparam ta   = {ta_ps} : {ta_ps} : {ta_ps};",
                    txt,
                )
                open(path, "w").write(txt)
    print(
        f"prep_gls_sdf: kept {kept} clock-tree/ICG/TDM cells -> {dst}"
        f" (sram256 ta={sram_max_ns['sram256x8m8wm1']:.3f}ns,"
        f" sram512 ta={sram_max_ns['sram512x8m8wm1']:.3f}ns)"
    )


if __name__ == "__main__":
    main()
