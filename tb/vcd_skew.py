#!/usr/bin/env python3
# SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
# SPDX-License-Identifier: Apache-2.0
"""Analyze per-core halt-cycle skew from tb/prog.vcd (run-prog-sdram).

Rebuilds per-core PC traces on CPU-clk posedges; reports cycles spent in
coll.add (PC=0x18), first/last SDRAM handshake, and per-chip request spread.
"""
import re, sys, collections

path = sys.argv[1] if len(sys.argv) > 1 else "tb/prog.vcd"
COLL_PC, SW_PC, HALT_PC = 0x18, 0x1C, 0x20

class Vcd:
    def __init__(self, path):
        self.id_by_path = {}
        stack = []
        events = []
        cur = 0
        with open(path) as f:
            in_defs = True
            for line in f:
                line = line.rstrip("\n")
                if in_defs:
                    if line.startswith("#") or (line.strip() and not line.startswith("$")
                                               and not line.startswith("#") and "$" not in line and cur == 0 and line != ""):
                        if line.startswith("#"): in_defs = False
                    if in_defs:
                        if line.startswith("$scope"):
                            stack.append(line.split(" $end")[0].split()[-1])
                        elif line.startswith("$var"):
                            parts = line.split()
                            width, var_id, name = int(parts[2]), parts[3], parts[4]
                            key = ">".join(stack) + ">" + name
                            self.id_by_path.setdefault(key, (var_id, width))
                        elif line.startswith("$upscope"):
                            stack.pop()
                        continue
                if line.startswith("#"):
                    cur = int(line[1:].split()[0]); continue
                # iverilog VCD: scalar '1id' / vector 'b1010 id'
                if line[0] in "01xXzZ":
                    events.append((cur, line[1:].strip(), line[0]))
                elif line[0] in "bB":
                    val, vid = line[1:].split(None, 1)
                    events.append((cur, vid.strip(), val))
        self.events = events

def get(vcd, *parts):
    key = ">".join(parts)
    hit = vcd.id_by_path.get(key)
    if hit is None:
        suffix = ">" + ">".join(parts)
        for k, v2 in vcd.id_by_path.items():
            if k.endswith(suffix):
                return v2
        sys.exit(f"no var for {'>' + parts!r}")
    return hit

def b2i(s):
    s = s.strip()
    if s.startswith("'"): return int(float(s[1:]))
    return int(re.sub(r"[xXzZ]", "0", s), 2)

def main():
    vcd = Vcd(path)
    clk_2x = get(vcd, "prog_sdram_tb", "clk_2x")
    clk    = get(vcd, "prog_sdram_tb", "clk")
    sv     = get(vcd, "prog_sdram_tb", "sdram_valid")
    sr     = get(vcd, "prog_sdram_tb", "sdram_ready")
    sa     = get(vcd, "prog_sdram_tb", "sdram_addr")
    sb     = get(vcd, "prog_sdram_tb", "sdram_burst4")
    pcs = [get(vcd, "prog_sdram_tb", "u_dut", f"gen_core[{c}]", "u_backend", "pc")
           for c in range(4)]
    print(f"events: {len(vcd.events)}, pc widths: {[p[1] for p in pcs]}")

    state = {}
    cyc = -1
    clk_is_one = False
    one_prev = False
    per_core = {c: dict(coll_in=0, coll_out=0, halt=0) for c in range(4)}
    in_coll = [False]*4
    halted  = [False]*4
    handshakes = []
    open_req = None

    for t, vid, vline in vcd.events:
        if vline is not None:
            state[vid] = vline
        # CPU clock posedge detection: clk went 0->1
        if vid == clk_2x[0] or vid == clk[0]:
            pass
        one = state.get(clk[0]) == "1"
        if one and not clk_is_one:
            cyc += 1
            for c in range(4):
                if halted[c]: continue
                p = b2i(state.get(pcs[c][0], "0"))
                if p == COLL_PC:
                    if per_core[c]["coll_in"] == 0:
                        per_core[c]["coll_in"] = cyc
                    in_coll[c] = True
                else:
                    if in_coll[c] and per_core[c]["coll_out"] == 0:
                        per_core[c]["coll_out"] = cyc
                    in_coll[c] = False
                if p == HALT_PC:
                    halted[c] = True
                    per_core[c]["halt"] = cyc
        clk_is_one = one
        if state.get(sv[0]) == "1" and one and not one_prev and cyc >= 0:
            a = b2i(state.get(sa[0], "0"))
            handshakes.append((cyc, a))
        one_prev = one

    print("\n== per-core milestones (CPU cycles) ==")
    for c in range(4):
        d0 = per_core[c]
        span = d0["coll_out"] - d0["coll_in"] if d0["coll_in"] and d0["coll_out"] else "-"
        loop = d0["coll_out"] if d0["coll_out"] else d0["halt"]
        print(f"core {c}: loop done @ {d0['coll_out']}, coll entered @ {d0['coll_in']}, "
              f"coll hold {span} cyc, halt @ {d0['halt']}")
    halts = [per_core[c]["halt"] for c in range(4)]
    print(f"\nskew: min {min(halts)}, max {max(halts)}, spread {max(halts)-min(halts)} cycles")

    print(f"\n== SDRAM handshakes: {len(handshakes)} ==")
    if handshakes:
        print("first:", handshakes[0], "last:", handshakes[-1])
        bychip = collections.defaultdict(list)
        for cy, a in handshakes: bychip[a >> 25].append(cy)
        for k in sorted(bychip):
            cy = bychip[k]
            print(f"  chip {k}: {len(cy)} reqs first {cy[0]} last {cy[-1]}")
main()
