#!/usr/bin/env python3
# SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
# SPDX-License-Identifier: Apache-2.0
"""Render the chip_top padframe pinout to final/render/padframe.svg + .csv.

Two input modes:
  - Default (no args): extract pad labels from final/gds/chip_top.gds (needs klayout).
  - --slot <yaml>:     read pad order & DIE_AREA directly from a LibreLane slot YAML
                       (no klayout or PnR build needed; uses standard GF180 pad pitch).
"""
import argparse, csv, os, re

# Functional mapping + cell/pull metadata from src/chip_core.sv & src/chip_top.sv.
# Keep in sync with src/chip_core.sv pad mapping comments.
INPUT_INFO = {
    0: ("mailbox_spi_sclk", "in_s", "PD"),
    1: ("mailbox_spi_mosi", "in_s", "PD"),
    2: ("mailbox_spi_cs_n", "in_s", "PU"),
    3: ("spi_s_sclk",       "in_s", "PD"),
    4: ("spi_s_mosi",       "in_s", "PD"),
    5: ("spi_s_cs_n",       "in_s", "PU"),
}

def pad_meta(group, idx):
    if group == "input" and idx is not None:
        return INPUT_INFO.get(idx, ("?", "in_s", ""))
    if group == "bidir" and idx is not None:
        if idx <= 15: return (f"sdram_dq[{idx}]",       "bi_24t", "")
        if idx <= 28: return (f"sdram_addr[{idx-16}]",  "bi_24t", "")
        if idx <= 30: return (f"sdram_ba[{idx-29}]",    "bi_24t", "")
        if idx <= 32: return (f"sdram_dqm[{idx-31}]",   "bi_24t", "")
        fixed = {
            33: ("sdram_csn",        "bi_24t", ""),
            34: ("sdram_rasn",       "bi_24t", ""),
            35: ("sdram_casn",       "bi_24t", ""),
            36: ("sdram_wen",        "bi_24t", ""),
            37: ("sdram_cke",        "bi_24t", ""),
            38: ("sdram_clk",        "bi_24t", ""),
            39: ("sdram_init_done",  "bi_24t", ""),
            40: ("sdram_cs_id[0]",   "bi_24t", ""),
            41: ("sdram_cs_id[1]",   "bi_24t", ""),
            42: ("sdram_cs_id[2]",   "bi_24t", ""),
            43: ("spare_0",          "bi_24t", "PU"),
            44: ("spare_1",          "bi_24t", "PU"),
            45: ("spare_2",          "bi_24t", "PU"),
            46: ("mailbox_spi_miso", "bi_24t", ""),
            47: ("spi_s_miso",       "bi_24t", ""),
        }
        return fixed.get(idx, ("?", "bi_24t", ""))
    if group == "clk":   return ("clk",   "in_s", "")
    if group == "rst_n": return ("rst_n", "in_c", "")
    if group in ("VDD", "DVDD", "VSS", "DVSS"):
        return (group, group.lower(), "")
    return ("", "", "")


def load_from_slot(path):
    import yaml
    cfg = yaml.safe_load(open(path))
    x0, y0, x1, y1 = cfg["DIE_AREA"]
    W, H = float(x1 - x0), float(y1 - y0)

    # Standard GF180 1x0p5 padring geometry: centers 58um from die edge,
    # centered evenly on each side (S/N: 129um pitch; E/W: 141um pitch).
    EDGE = 58.0
    def positions(n, span, pitch):
        total = (n - 1) * pitch
        start = (span - total) / 2.0
        return [start + k * pitch for k in range(n)]

    def parse_inst(raw):
        inst = raw.replace("\\", "")
        if inst == "clk_pad":   return ("clk_PAD",   "clk",   None)
        if inst == "rst_n_pad": return ("rst_n_PAD", "rst_n", None)
        m = re.match(r"inputs\[(\d+)\]\.pad$", inst)
        if m: return (f"input_PAD[{m.group(1)}]", "input", int(m.group(1)))
        m = re.match(r"bidir\[(\d+)\]\.pad$", inst)
        if m: return (f"bidir_PAD[{m.group(1)}]", "bidir", int(m.group(1)))
        m = re.match(r"(d?v(?:dd|ss))_pads\[\d+\]\.pad$", inst)
        if m:
            pwr = m.group(1).upper()
            return (pwr, pwr, None)
        return (inst, "other", None)

    pads = []
    side_cfg = [
        ("S", cfg["PAD_SOUTH"], positions(len(cfg["PAD_SOUTH"]), W, 129.0), lambda pos: (pos, EDGE)),
        ("E", cfg["PAD_EAST"],  positions(len(cfg["PAD_EAST"]),  H, 141.0), lambda pos: (W - EDGE, pos)),
        ("N", cfg["PAD_NORTH"], positions(len(cfg["PAD_NORTH"]), W, 129.0), lambda pos: (pos, H - EDGE)),
        ("W", cfg["PAD_WEST"],  positions(len(cfg["PAD_WEST"]),  H, 141.0), lambda pos: (EDGE, pos)),
    ]
    for s, items, coords, xy_fn in side_cfg:
        for raw, pos in zip(items, coords):
            name, grp, idx = parse_inst(raw)
            x, y = xy_fn(pos)
            pads.append({"name": name, "group": grp, "idx": idx, "x": x, "y": y, "side": s})
    return W, H, pads


def load_from_gds(path):
    import klayout.db as kdb
    gds = kdb.Layout()
    gds.read(path)
    top = gds.cell(gds.top_cell().name)
    dbu = gds.dbu

    labels = []
    it = top.begin_shapes_rec(gds.layer(81, 10))
    while not it.at_end():
        s = it.shape()
        if s.is_text():
            p = it.trans() * s.text_trans
            d = p.disp
            txt = str(s.text)
            m = re.match(r"\('([^']*)'", txt)
            name = m.group(1) if m else txt
            labels.append((name, d.x * dbu, d.y * dbu))
        it.next()

    die = top.dbbox()
    W, H = die.width(), die.height()

    def side(x, y):
        d = {"S": y, "N": H - y, "W": x, "E": W - x}
        return min(d, key=d.get)

    PITCH, EDGE = 129.0, 70.0
    seen = {}
    for name, x, y in labels:
        if not (x < EDGE or x > W - EDGE or y < EDGE or y > H - EDGE):
            continue
        seen.setdefault((name, round(x), round(y)), (x, y))

    pads, used_slots = [], set()
    for (name, _, _), (x, y) in sorted(seen.items()):
        if re.match(r"(VDD|VSS|DVDD|DVSS)$", name):
            s = side(x, y)
            slot = round(((x if s in "NS" else y) - 58.0) / PITCH)
            if (s, slot) in used_slots:
                for p in pads:
                    if p["group"] in ("VDD", "VSS", "DVDD", "DVSS") and \
                       (p["side"], round(((p["x"] if s in "NS" else p["y"]) - 58.0) / PITCH)) == (s, slot):
                        if name in ("VDD", "VSS"):
                            p["name"], p["group"] = name, name
                        break
                continue
            used_slots.add((s, slot))
        m = re.match(r"(\w+?)_PAD\[(\d+)\]$", name)
        if m:
            pads.append({"name": name, "group": m.group(1), "idx": int(m.group(2)),
                         "x": x, "y": y, "side": side(x, y)})
        elif re.match(r"\w+_PAD$", name):
            pads.append({"name": name, "group": name[:-4], "idx": None,
                         "x": x, "y": y, "side": side(x, y)})
        elif name in ("VDD", "VSS", "DVDD", "DVSS"):
            pads.append({"name": name, "group": name, "idx": None,
                         "x": x, "y": y, "side": side(x, y)})
    return W, H, pads


def pad_color(p, fn):
    if p["group"] in ("VDD", "DVDD"): return "#c00000"
    if p["group"] in ("VSS", "DVSS"): return "#222222"
    if p["group"] in ("clk", "rst_n"): return "#1e8a36"
    if p["group"] == "input": return "#c46200"
    if "spi" in fn: return "#7b2cbf"
    if fn.startswith("spare"): return "#777777"
    return "#1a6faa"


def render(W, H, pads, title_sub, out_prefix):
    for p in pads:
        p["fn"], p["cell"], p["pull"] = pad_meta(p["group"], p["idx"])
    pads.sort(key=lambda p: ("SENW".index(p["side"]), p["x"] if p["side"] in "SN" else p["y"]))

    os.makedirs(os.path.dirname(out_prefix), exist_ok=True)
    csv_path = f"{out_prefix}.csv"
    with open(csv_path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["pad", "side", "x_um", "y_um", "cell", "pull", "function"])
        for p in pads:
            w.writerow([p["name"], p["side"], f"{p['x']:.1f}", f"{p['y']:.1f}",
                        p["cell"], p["pull"], p["fn"]])

    MX, MY = 310, 270
    SCALE = 0.36
    svg_w = 2 * MX + W * SCALE
    svg_h = 2 * MY + H * SCALE
    def X(x): return MX + x * SCALE
    def Y(y): return MY + (H - y) * SCALE

    svg = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{svg_w:.0f}" height="{svg_h:.0f}" '
        f'font-family="monospace" font-size="11">',
        f'<rect width="100%" height="100%" fill="#ffffff"/>',
        f'<rect x="{X(0):.1f}" y="{Y(H):.1f}" width="{W*SCALE:.1f}" height="{H*SCALE:.1f}" '
        f'fill="#f6f7f9" stroke="#222" stroke-width="2"/>',
        # inner core outline
        f'<rect x="{X(442):.1f}" y="{Y(2089):.1f}" width="{(3490-442)*SCALE:.1f}" '
        f'height="{(2089-442)*SCALE:.1f}" fill="#eef1f5" stroke="#aab" stroke-width="1" stroke-dasharray="6,4"/>',
        # title & legend in die center
        f'<text x="{X(W/2):.1f}" y="{Y(H/2)-44:.1f}" text-anchor="middle" font-size="18" font-weight="bold" fill="#222">Fornax chip_top Padframe ({title_sub})</text>',
        f'<text x="{X(W/2):.1f}" y="{Y(H/2)-22:.1f}" text-anchor="middle" font-size="12" fill="#555">Die {W:.0f} x {H:.0f} um  |  {len(pads)} pads  |  format: pad_symbol : signal [cell, pull]</text>',
    ]

    legend = [
        ("#1a6faa", "SDRAM (bi_24t)"),
        ("#c46200", "SPI inputs (in_s)"),
        ("#7b2cbf", "SPI MISO (bi_24t)"),
        ("#1e8a36", "clk (in_s) / rst_n (in_c)"),
        ("#777777", "Spare (bi_24t, PU)"),
        ("#c00000", "VDD / DVDD"),
        ("#222222", "VSS / DVSS"),
    ]
    lx0 = X(W / 2) - 430
    ly = Y(H / 2) + 14
    for k, (col, lbl) in enumerate(legend):
        lx = lx0 + (k % 4) * 225
        row_y = ly + (k // 4) * 22
        svg.append(f'<rect x="{lx:.1f}" y="{row_y-9:.1f}" width="11" height="11" fill="{col}" rx="2"/>')
        svg.append(f'<text x="{lx+16:.1f}" y="{row_y:.1f}" font-size="11" fill="#222">{lbl}</text>')

    # Cardinal markers inside core outline (clear of pad ring)
    svg.append(f'<text x="{X(W/2):.1f}" y="{Y(2089)+18:.1f}" text-anchor="middle" font-size="12" font-weight="bold" fill="#666">NORTH</text>')
    svg.append(f'<text x="{X(W/2):.1f}" y="{Y(442)-8:.1f}" text-anchor="middle" font-size="12" font-weight="bold" fill="#666">SOUTH</text>')
    svg.append(f'<text x="{X(442)+10:.1f}" y="{Y(H/2):.1f}" text-anchor="start" font-size="12" font-weight="bold" fill="#666">WEST</text>')
    svg.append(f'<text x="{X(3490)-10:.1f}" y="{Y(H/2):.1f}" text-anchor="end" font-size="12" font-weight="bold" fill="#666">EAST</text>')

    for p in pads:
        cx, cy = X(p["x"]), Y(p["y"])
        col = pad_color(p, p["fn"])
        s = p["side"]
        # Pad box (scaled roughly to 75um width x 110um depth)
        pw, ph = (16, 22) if s in "NS" else (22, 16)
        svg.append(f'<rect x="{cx-pw/2:.1f}" y="{cy-ph/2:.1f}" width="{pw}" height="{ph}" '
                   f'fill="{col}" fill-opacity="0.2" stroke="{col}" stroke-width="1.5"/>')
        svg.append(f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="2.5" fill="{col}"/>')

        if p["group"] in ("VDD", "DVDD", "VSS", "DVSS"):
            text = p["name"]
        else:
            tag = p["cell"] + (f",{p['pull']}" if p["pull"] else "")
            text = f"{p['name']} : {p['fn']} [{tag}]"

        if s == "N":
            ty = Y(H) - 10
            svg.append(f'<line x1="{cx:.1f}" y1="{cy-ph/2:.1f}" x2="{cx:.1f}" y2="{ty+3:.1f}" stroke="{col}" stroke-width="0.7" stroke-opacity="0.5"/>')
            svg.append(f'<text transform="matrix(0,-1,1,0,{cx+4:.1f},{ty:.1f})" text-anchor="start" fill="{col}">{text}</text>')
        elif s == "S":
            ty = Y(0) + 10
            svg.append(f'<line x1="{cx:.1f}" y1="{cy+ph/2:.1f}" x2="{cx:.1f}" y2="{ty-3:.1f}" stroke="{col}" stroke-width="0.7" stroke-opacity="0.5"/>')
            svg.append(f'<text transform="matrix(0,-1,1,0,{cx+4:.1f},{ty:.1f})" text-anchor="end" fill="{col}">{text}</text>')
        elif s == "W":
            tx = X(0) - 10
            svg.append(f'<line x1="{cx-pw/2:.1f}" y1="{cy:.1f}" x2="{tx+3:.1f}" y2="{cy:.1f}" stroke="{col}" stroke-width="0.7" stroke-opacity="0.5"/>')
            svg.append(f'<text x="{tx:.1f}" y="{cy:.1f}" text-anchor="end" fill="{col}" dy="0.35em">{text}</text>')
        else:
            tx = X(W) + 10
            svg.append(f'<line x1="{cx+pw/2:.1f}" y1="{cy:.1f}" x2="{tx-3:.1f}" y2="{cy:.1f}" stroke="{col}" stroke-width="0.7" stroke-opacity="0.5"/>')
            svg.append(f'<text x="{tx:.1f}" y="{cy:.1f}" text-anchor="start" fill="{col}" dy="0.35em">{text}</text>')

    svg.append("</svg>")
    svg_path = f"{out_prefix}.svg"
    with open(svg_path, "w") as f:
        f.write("\n".join(svg))
    print(f"{len(pads)} pads -> {svg_path}, {csv_path}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--slot", help="LibreLane slot YAML (renders without needing GDS/klayout)")
    ap.add_argument("--gds", default="final/gds/chip_top.gds", help="GDS file (default mode)")
    ap.add_argument("--out", default="final/render/padframe", help="Output path prefix")
    args = ap.parse_args()
    if args.slot:
        W, H, pads = load_from_slot(args.slot)
        sub = os.path.splitext(os.path.basename(args.slot))[0]
    else:
        W, H, pads = load_from_gds(args.gds)
        sub = "GF180MCU GDS"
    render(W, H, pads, sub, args.out)
