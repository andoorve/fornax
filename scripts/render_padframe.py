#!/usr/bin/env python3
"""Extract the padframe pinout from final/gds/chip_top.gds and render
final/render/padframe.svg + final/render/padframe.csv.

Run inside nix-shell (needs the klayout python module).
Pads are identified by their metal3 net labels (layer 81/10), which carry
the chip_top symbol names: clk_PAD, bidir_PAD[i], VDD, DVSS, ...
"""
import klayout.db as kdb
import re, csv, os

gds = kdb.Layout()
gds.read("final/gds/chip_top.gds")
top = gds.cell(gds.top_cell().name)
dbu = gds.dbu

labels = []  # (name, x_um, y_um)
it = top.begin_shapes_rec(gds.layer(81, 10))
while not it.at_end():
    s = it.shape()
    if s.is_text():
        p = it.trans() * s.text_trans
        d = p.disp
        # label text looks like: ('name',r0 x,y)
        txt = str(s.text)
        m = re.match(r"\('([^']*)'", txt)
        name = m.group(1) if m else txt
        labels.append((name, d.x * dbu, d.y * dbu))
    it.next()

die = top.dbbox()
W, H = die.width(), die.height()  # dbbox() is already in microns

# Functional mapping, from src/chip_core.sv pad mapping comments.
# Keep in sync with those comments.
def input_fn(i):
    return {0: "mailbox_spi_sclk", 1: "mailbox_spi_mosi", 2: "mailbox_spi_cs_n",
            3: "spi_s_sclk", 4: "spi_s_mosi", 5: "spi_s_cs_n"}.get(i, "?")

def bidir_fn(i):
    if i <= 15: return f"sdram_dq[{i}]"
    if i <= 28: return f"sdram_addr[{i-16}]"
    if i <= 30: return f"sdram_ba[{i-29}]"
    if i <= 32: return f"sdram_dqm[{i-31}]"
    return {33: "sdram_csn", 34: "sdram_rasn", 35: "sdram_casn", 36: "sdram_wen",
            37: "sdram_cke", 38: "sdram_clk", 39: "sdram_init_done",
            40: "sdram_cs_id[0]", 41: "sdram_cs_id[1]", 42: "sdram_cs_id[2]",
            43: "spare_input", 44: "spare_input", 45: "spare_input",
            46: "mailbox_spi_miso", 47: "spi_s_miso"}.get(i, "?")


def side(x, y):
    d = {"S": y, "N": H - y, "W": x, "E": W - x}
    return min(d, key=d.get)

# Only labels near the die edge belong to the padframe; inner ones are the
# core power rings. Power nets get deduped per pad slot (129um pitch).
PITCH = 129.0
EDGE = 70.0  # pad ring centers sit 58um from the die edge
seen = {}
for name, x, y in labels:
    if not (x < EDGE or x > W - EDGE or y < EDGE or y > H - EDGE):
        continue
    key = (name, round(x), round(y))
    seen.setdefault(key, (x, y))

pads = []
used_slots = set()
for (name, _, _), (x, y) in sorted(seen.items()):
    if re.match(r"(VDD|VSS|DVDD|DVSS)$", name):
        s = side(x, y)
        slot = round(((x if s in "NS" else y) - 58.0) / PITCH)
        # one label per physical pad; a power cell carries VDD+DVDD (or VSS+DVSS)
        if (s, slot) in used_slots:
            # prefer the plain VDD/VSS label over DVDD/DVSS
            for p in pads:
                if p["group"] in ("VDD", "VSS", "DVDD", "DVSS") and \
                   (p["side"], round(((p['x'] if s in 'NS' else p['y']) - 58.0) / PITCH)) == (s, slot):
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

pads.sort(key=lambda p: (("NESW".index(p["side"][0])), p["y"], p["x"]))

os.makedirs("final/render", exist_ok=True)
with open("final/render/padframe.csv", "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["pad", "side", "x_um", "y_um", "function"])
    for p in pads:
        fn = bidir_fn(p["idx"]) if p["group"] == "bidir" and p["idx"] is not None else \
            input_fn(p["idx"]) if p["group"] == "input" and p["idx"] is not None else \
            {"clk": "clock in", "rst_n": "reset in (async; active-low)"}.get(p["group"], "")
        w.writerow([p["name"], p["side"], f"{p['x']:.1f}", f"{p['y']:.1f}", fn])

# ---- SVG ----

M = 40  # margin px
SCALE = 0.42  # px per um
def X(x): return M + x * SCALE
def Y(y): return M + H * SCALE - y * SCALE

svg = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{2*M + W*SCALE:.0f}" '
       f'height="{2*M + H*SCALE:.0f}" font-family="monospace" font-size="9">']
svg.append(f'<rect x="{X(0)}" y="{Y(H)}" width="{W*SCALE}" height="{H*SCALE}" '
           f'fill="#f5f5f5" stroke="#333" stroke-width="2"/>')
svg.append(f'<text x="{X(W/2)}" y="{Y(H)+14}" text-anchor="middle" fill="#333">chip_top (GF180MCU)</text>')

colors = {"bidir": "#1a6faa", "input": "#aa6f1a", "clk": "#2a9a3a",
          "rst_n": "#2a9a3a", "analog": "#8a2aa0",
          "VDD": "#c00000", "DVDD": "#c00000", "VSS": "#000000", "DVSS": "#000000"}

for i, p in enumerate(pads):
    cx, cy = X(p["x"]), Y(p["y"])
    color = colors.get(p["group"], "#555")
    svg.append(f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="3" fill="{color}"/>')
    # label offset toward outside, staggered to avoid overlaps on N/S rows
    s = p["side"]
    if s == "N":
        dx, dy, anch = (0, -7 if i % 2 == 0 else -16, "middle")
    elif s == "S":
        dx, dy, anch = (0, 14 if i % 2 == 0 else 23, "middle")
    elif s == "W":
        dx, dy, anch = (-7, 3, "end")
    else:
        dx, dy, anch = (7, 3, "start")
    svg.append(f'<text x="{cx+dx:.1f}" y="{cy+dy:.1f}" text-anchor="{anch}" fill="{color}">{p["name"]}</text>')

svg.append("</svg>")
with open("final/render/padframe.svg", "w") as f:
    f.write("\n".join(svg))

print(f"{len(pads)} pads -> final/render/padframe.svg, final/render/padframe.csv")
