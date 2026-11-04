#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO_ROOT"

mkdir -p schematic/modules

yosys -s schematic/yosys_core.ys

python3 - <<'PY'
import os
import re
import subprocess
from collections import defaultdict, deque

def clean_paramod(text):
    text = re.sub(r"\$paramod&#9586;([^&#|\" ]+)&#9586;[^|\" ]+", r"\1", text)
    text = re.sub(r"\$paramod\$[0-9a-f]+&#9586;", "", text)
    text = re.sub(r"\$paramod\\([^\\|\" ]+)\\[^|\" ]+", r"\1", text)
    text = re.sub(r"\$paramod\$[0-9a-f]+\\", "", text)
    return text

def cluster_dot(dot_text, is_top=True):
    lines = dot_text.splitlines()
    nodes = {}
    edges = []
    adj = defaultdict(set)
    mod_name = "chip_core"

    for line in lines:
        m_digraph = re.match(r'^digraph "([^"]+)"', line)
        if m_digraph:
            mod_name = clean_paramod(m_digraph.group(1)).split("\\")[0]
            continue
        m_node = re.match(r"^([ncxv]\d+)\s*\[", line)
        if m_node:
            nid = m_node.group(1)
            m_lbl = re.search(r'label="([^"]*)"', line)
            nodes[nid] = (line, m_lbl.group(1) if m_lbl else "")
            continue
        m_edge = re.match(r"^([ncxv]\d+)(?::\w+)*\s*->\s*([ncxv]\d+)(?::\w+)*\s*\[", line)
        if m_edge:
            u, v = m_edge.group(1), m_edge.group(2)
            edges.append((u, v, line))
            adj[u].add(v)
            adj[v].add(u)

    def get_path(lbl):
        if "|" in lbl:
            parts = lbl.split("|")
            mid = parts[len(parts) // 2]
            name = mid.split("\\n")[0]
        else:
            name = lbl

        if is_top:
            if name.startswith("u_sdram_ctrl") or name.startswith("sdram_"):
                return ("u_sdram_ctrl",)
            if not name.startswith("u_datapath."):
                return None
            rest = name[len("u_datapath."):]
            prefix = ["u_datapath"]
        else:
            rest = name
            prefix = []

        m_core = re.match(r"^(gen_core\[\d+\])(?:\.(u_\w+))?(?:\.(u_\w+))?", rest)
        if m_core:
            p = prefix + [m_core.group(1)]
            if m_core.group(2):
                p.append(m_core.group(2))
            if m_core.group(3):
                p.append(m_core.group(3))
            return tuple(p)
        m_ic = re.match(r"^(gen_ic\[\d+\])(?:\.(u_\w+))?(?:\.(g_sp512\.u_mem))?", rest)
        if m_ic:
            p = prefix + [m_ic.group(1)]
            if m_ic.group(2):
                p.append(m_ic.group(2))
            if m_ic.group(3):
                p.append("sram512_sp")
            return tuple(p)
        if any(rest.startswith(k) for k in ("coll_", "gen_coll")):
            return tuple(prefix + ["collective_interconnect"])
        if any(rest.startswith(k) for k in ("arb_", "port_", "rr_ptr", "any_req", "pick_idx", "sdram_", "imiss_", "lsu_sdram", "ic_ram")):
            return tuple(prefix + ["sdram_arbiter"])
        return tuple(prefix) if prefix else None

    assigned = {}
    q = deque()
    for nid, (line, lbl) in nodes.items():
        p = get_path(lbl)
        if p:
            assigned[nid] = p
            q.append(nid)

    while q:
        u = q.popleft()
        for v in adj[u]:
            if v not in assigned:
                assigned[v] = assigned[u]
                q.append(v)

    tree = {}
    def get_cluster(path):
        cur = tree
        for part in path:
            cur = cur.setdefault("children", {}).setdefault(part, {})
        return cur

    root_nodes = []
    for nid, (line, lbl) in nodes.items():
        path = assigned.get(nid)
        cline = clean_paramod(line)
        if path:
            prefix = ".".join(path) + "."
            cline = cline.replace(prefix, "")
            get_cluster(path).setdefault("nodes", []).append(cline)
        else:
            root_nodes.append(cline)

    PALETTE = [
        ("#f8f9fa", "#495057"),
        ("#e7f5ff", "#1971c2"),
        ("#ebfbee", "#2f9e44"),
        ("#fff9db", "#f08c00"),
    ]

    cid = 0
    def emit_cluster(name, node, depth=0):
        nonlocal cid
        cid += 1
        bg, border = PALETTE[min(depth, len(PALETTE) - 1)]
        out = [
            f"subgraph cluster_{cid} {{",
            f'  label="{name}";',
            '  style="rounded,filled";',
            f'  fillcolor="{bg}";',
            f'  color="{border}";',
            "  penwidth=2;",
            f"  fontsize={20 - depth * 2};",
            '  fontname="Helvetica-Bold";',
        ]
        for nline in node.get("nodes", []):
            out.append("  " + nline)
        for cname, cnode in sorted(node.get("children", {}).items()):
            out.extend("  " + l for l in emit_cluster(cname, cnode, depth + 1))
        out.append("}")
        return out

    out_lines = [
        f'digraph "{mod_name}" {{',
        f'label="{mod_name}";',
        'rankdir="LR";',
        "remincross=true;",
    ]
    out_lines.extend(root_nodes)
    for cname, cnode in sorted(tree.get("children", {}).items()):
        out_lines.extend(emit_cluster(cname, cnode, 0))
    for _, _, eline in edges:
        out_lines.append(eline)
    out_lines.append("}")
    return "\n".join(out_lines) + "\n"

# 1. Split and render per-module schematics
all_dot_path = "schematic/modules/all_modules.dot"
with open(all_dot_path) as f:
    all_text = f.read()
os.remove(all_dot_path)

graphs = re.findall(r'digraph "[^"]+" \{.*?\n\}', all_text, re.S)
for g in graphs:
    raw_name = re.search(r'digraph "([^"]+)"', g).group(1)
    mod_name = clean_paramod(raw_name).split("\\")[0].split("&#")[0]
    if mod_name == "datapath":
        g_clean = cluster_dot(g, is_top=False)
    else:
        g_clean = clean_paramod(g)
        g_clean = re.sub(r'digraph "[^"]+"', f'digraph "{mod_name}"', g_clean, count=1)
        g_clean = re.sub(r'label="[^"]+";', f'label="{mod_name}";', g_clean, count=1)

    mod_dot = f"schematic/modules/{mod_name}.dot"
    mod_svg = f"schematic/modules/{mod_name}.svg"
    with open(mod_dot, "w") as f:
        f.write(g_clean)
    subprocess.run(
        ["dot", "-Tsvg", "-Gnslimit=1", "-Gnslimit1=1", "-Gmclimit=0.5", mod_dot, "-o", mod_svg],
        check=True,
    )
    print(f"  [module] {mod_svg}")

# 2. Cluster and render combined hierarchical chip_core schematic
top_dot_path = "schematic/yosys_chip_core.dot"
with open(top_dot_path) as f:
    top_clustered = cluster_dot(f.read(), is_top=True)
with open(top_dot_path, "w") as f:
    f.write(top_clustered)
subprocess.run(
    ["dot", "-Tsvg", top_dot_path, "-o", "schematic/yosys_chip_core.svg"],
    check=True,
)
print("  [top]    schematic/yosys_chip_core.svg")
PY
