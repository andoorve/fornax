#!/usr/bin/env python3
# SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
# SPDX-License-Identifier: Apache-2.0
"""Render a color-coded RTL module placement map from a flat DEF to PNG."""
import argparse
import re
from collections import defaultdict, deque
from PIL import Image, ImageDraw, ImageFont

OUT_PINS = {"Q", "QN", "Z", "ZN", "CO"}
SKIP_PREFIXES = ("FILLER_", "TAP_", "PHY_", "ENDCAP_", "ANTENNA_", "IO_")

# (module_key, display_label, RGB color)
MODULES = [
    ("core[0]",          "core[0]",        (239,  83,  80)),  # red
    ("core[1]",          "core[1]",        (255, 167,  38)),  # orange
    ("core[2]",          "core[2]",        ( 66, 165, 245)),  # blue
    ("core[3]",          "core[3]",        ( 38, 198, 218)),  # cyan
    ("u_net_ni",         "net_ni",         (171,  71, 188)),  # purple
    ("u_mailbox",        "mailbox",        (236,  64, 122)),  # pink
    ("u_sdram_ctrl",     "sdram_ctrl",     (102, 187, 106)),  # green
    ("u_collective",     "collective",     (255, 238,  88)),  # yellow
    ("u_icache",         "icache ctrl",    (141, 110,  99)),  # brown
    ("smem[0]",          "smem[0] ctrl",   (212, 225,  87)),  # lime
    ("smem[1]",          "smem[1] ctrl",   (156, 204, 101)),  # light green
    ("u_host_spi_slave", "host_spi",       (255, 138, 101)),  # coral
    ("u_net_spi_slave",  "net_spi",        (126,  87, 194)),  # indigo
]
COLOR_MAP = {k: c for k, _, c in MODULES}
LABEL_MAP = {k: lbl for k, lbl, _ in MODULES}
SRAM_SIZES = {
    "gf180mcu_ocd_ip_sram__sram512x8m8wm1": (301.3, 321.89),
    "gf180mcu_ocd_ip_sram__sram256x8m8wm1": (301.3, 224.93),
}


def mod_key(net):
    s = net.replace(r"\[", "[").replace(r"\]", "]")
    m = re.match(r"i_chip_core\.u_datapath\.gen_core\[(\d+)\]", s)
    if m:
        return f"core[{m.group(1)}]"
    m = re.match(r"i_chip_core\.u_datapath\.gen_smem\[(\d+)\]", s)
    if m:
        return f"smem[{m.group(1)}]"
    for pat, key in (
        (r"i_chip_core\.u_datapath\.u_collective", "u_collective"),
        (r"i_chip_core\.u_datapath\.u_icache", "u_icache"),
        (r"i_chip_core\.u_sdram_ctrl", "u_sdram_ctrl"),
        (r"i_chip_core\.g_hostif\.u_net_ni", "u_net_ni"),
        (r"i_chip_core\.g_hostif\.u_mailbox", "u_mailbox"),
        (r"i_chip_core\.g_hostif\.u_host_spi_slave", "u_host_spi_slave"),
        (r"i_chip_core\.g_hostif\.u_net_spi_slave", "u_net_spi_slave"),
    ):
        if re.match(pat, s):
            return key
    return None


def parse_def(path):
    dbu = 2000.0
    die = (0.0, 0.0, 3932.0, 2531.0)
    coords = {}
    srams = []
    inst_mod = {}
    adj = defaultdict(list)

    in_comp = in_nets = False
    cur_net = None
    cur_mod = None
    cur_pins = []

    with open(path) as f:
        for line in f:
            if not in_comp and not in_nets:
                if line.startswith("UNITS DISTANCE MICRONS"):
                    dbu = float(line.split()[3])
                elif line.startswith("DIEAREA"):
                    nums = [int(x) for x in re.findall(r"\d+", line)]
                    if len(nums) >= 4:
                        die = tuple(v / dbu for v in nums[:4])
                elif line.startswith("COMPONENTS "):
                    in_comp = True
                elif line.startswith("NETS "):
                    in_nets = True
                continue

            if in_comp:
                if line.startswith("END COMPONENTS"):
                    in_comp = False
                    continue
                m = re.search(r"^\s*-\s+(\S+)\s+(\S+).*\(\s*(\d+)\s+(\d+)\s*\)", line)
                if not m:
                    continue
                inst, master, x, y = m.group(1), m.group(2), int(m.group(3)) / dbu, int(m.group(4)) / dbu
                if master in SRAM_SIZES:
                    w, h = SRAM_SIZES[master]
                    lbl = "I$" if "sram256" in master else ("SMEM0" if "gen_smem\\[0\\]" in inst else "SMEM1")
                    srams.append((x, y, x + w, y + h, lbl))
                elif not inst.startswith(SKIP_PREFIXES) and "gf180mcu_fd_io__" not in master and "ws_ip__" not in master:
                    coords[inst] = (x, y)
                continue

            if in_nets:
                if line.startswith("END NETS"):
                    break
                if line.startswith("    - "):
                    cur_net = line.split()[1]
                    cur_mod = mod_key(cur_net)
                    cur_pins = []
                if cur_net is not None:
                    for inst, pin in re.findall(r"\(\s*(\S+)\s+(\S+)\s*\)", line):
                        if inst in coords:
                            cur_pins.append((inst, pin))
                            if cur_mod and pin in OUT_PINS:
                                inst_mod.setdefault(inst, cur_mod)
                    if ";" in line:
                        # Skip clocks/resets/high-fanout nets when propagating tags.
                        if 2 <= len(cur_pins) <= 48 and "clk" not in cur_net and "rst" not in cur_net:
                            drivers = [i for i, p in cur_pins if p in OUT_PINS]
                            sinks = [i for i, p in cur_pins if p not in OUT_PINS]
                            for d in drivers:
                                for s in sinks:
                                    adj[d].append(s)
                                    adj[s].append(d)
                        cur_net = cur_mod = None
                        cur_pins = []

    # BFS from named-net drivers to tag combinational logic cones.
    # shortcut: unlabeled gates deep across flat ABC cones take nearest named driver; exact tagging needs SYNTH_AUTONAME.
    q = deque(inst_mod.keys())
    while q:
        u = q.popleft()
        m = inst_mod[u]
        for v in adj.get(u, ()):
            if v not in inst_mod:
                inst_mod[v] = m
                q.append(v)

    return die, coords, srams, inst_mod


def load_font(size):
    for p in (
        "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
        "/usr/share/fonts/TTF/DejaVuSans-Bold.ttf",
    ):
        try:
            return ImageFont.truetype(p, size)
        except OSError:
            pass
    return ImageFont.load_default()


def render(def_path, out_path, width=2200):
    die, coords, srams, inst_mod = parse_def(def_path)
    x0, y0, x1, y1 = die
    dw, dh = x1 - x0, y1 - y0
    legend_w = 340
    pad = 36
    map_w = width - legend_w - 2 * pad
    scale = map_w / dw
    map_h = int(round(dh * scale))
    height = map_h + 2 * pad

    img = Image.new("RGB", (width, height), (18, 22, 28))
    draw = ImageDraw.Draw(img)

    def to_px(x, y):
        return (pad + (x - x0) * scale, pad + (y1 - y) * scale)

    # Die and core outlines
    draw.rectangle([to_px(x0, y1), to_px(x1, y0)], fill=(26, 31, 40), outline=(90, 100, 118), width=2)
    draw.rectangle([to_px(442, 2089), to_px(3490, 442)], fill=(32, 38, 48), outline=(120, 132, 152), width=2)

    # Unattributed stdcells (clock/resizer/glue) in muted gray first, then colored modules
    cw = max(2, int(round(4.5 * scale)))
    ch = max(2, int(round(3.92 * scale)))
    for inst, (x, y) in coords.items():
        if inst not in inst_mod:
            px, py = to_px(x, y)
            draw.rectangle([px, py - ch, px + cw, py], fill=(68, 76, 88))

    mod_pts = defaultdict(list)
    for inst, mod in inst_mod.items():
        x, y = coords[inst]
        mod_pts[mod].append((x, y))
        px, py = to_px(x, y)
        draw.rectangle([px, py - ch, px + cw, py], fill=COLOR_MAP[mod])

    # SRAM macros on top
    font_sm = load_font(16)
    font_md = load_font(20)
    font_lg = load_font(24)
    for sx0, sy0, sx1, sy1, lbl in srams:
        p0, p1 = to_px(sx0, sy1), to_px(sx1, sy0)
        draw.rectangle([p0, p1], fill=(48, 56, 68), outline=(190, 200, 215), width=2)
        cx, cy = (p0[0] + p1[0]) / 2, (p0[1] + p1[1]) / 2
        draw.text((cx, cy), lbl, fill=(220, 228, 240), font=font_sm, anchor="mm")

    # Module centroid labels with pill background
    for key, lbl, col in MODULES:
        pts = mod_pts.get(key)
        if not pts:
            continue
        cx = sum(p[0] for p in pts) / len(pts)
        cy = sum(p[1] for p in pts) / len(pts)
        px, py = to_px(cx, cy)
        bb = draw.textbbox((px, py), lbl, font=font_md, anchor="mm")
        draw.rounded_rectangle([bb[0] - 8, bb[1] - 4, bb[2] + 8, bb[3] + 4], radius=6, fill=(14, 17, 22), outline=col, width=2)
        draw.text((px, py), lbl, fill=(245, 248, 252), font=font_md, anchor="mm")

    # Legend sidebar
    lx = map_w + 2 * pad + 10
    ly = pad + 10
    draw.text((lx, ly), "RTL Modules", fill=(240, 244, 248), font=font_lg)
    ly += 44
    total_tagged = sum(len(v) for v in mod_pts.values())
    for key, lbl, col in MODULES:
        cnt = len(mod_pts.get(key, ()))
        draw.rectangle([lx, ly + 4, lx + 22, ly + 24], fill=col, outline=(220, 220, 220))
        draw.text((lx + 34, ly + 3), f"{lbl} ({cnt:,})", fill=(225, 230, 238), font=font_md)
        ly += 34
    ly += 10
    untagged = len(coords) - total_tagged
    draw.rectangle([lx, ly + 4, lx + 22, ly + 24], fill=(68, 76, 88), outline=(150, 150, 150))
    draw.text((lx + 34, ly + 3), f"other/clk/buf ({untagged:,})", fill=(175, 182, 194), font=font_sm)
    ly += 36
    draw.rectangle([lx, ly + 4, lx + 22, ly + 24], fill=(48, 56, 68), outline=(190, 200, 215), width=2)
    draw.text((lx + 34, ly + 3), f"SRAM macros ({len(srams)})", fill=(200, 208, 220), font=font_sm)

    img.save(out_path)
    print(f"Wrote {out_path} ({width}x{height}): {total_tagged:,}/{len(coords):,} stdcells tagged")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--def", dest="def_path", default="final/def/chip_top.def")
    ap.add_argument("--out", default="final/render/chip_top_modules.png")
    ap.add_argument("--width", type=int, default=2200)
    args = ap.parse_args()
    render(args.def_path, args.out, args.width)
