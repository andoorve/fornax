#!/usr/bin/env python3
# SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
# SPDX-License-Identifier: Apache-2.0
import json
import sys
from pathlib import Path


def parse_bbox(bbox_str: str):
    parts = [float(x) for x in bbox_str.split()]
    if len(parts) == 4:
        return parts[2] - parts[0], parts[3] - parts[1]
    return 0.0, 0.0


def main():
    path = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("final/metrics.json")
    if not path.is_file():
        print(f"Error: {path} not found", file=sys.stderr)
        sys.exit(1)

    with path.open() as f:
        m = json.load(f)

    die_area_um2 = m.get("design__die__area", 0.0)
    core_area_um2 = m.get("design__core__area", 0.0)
    macro_area_um2 = m.get("design__instance__area__macros", 0.0)
    stdcell_area_um2 = m.get("design__instance__area__stdcell", 0.0)
    fill_area_um2 = m.get("design__instance__area__class:fill_cell", 0.0)
    placeable_area_um2 = core_area_um2 - macro_area_um2

    die_area_mm2 = die_area_um2 / 1e6
    core_area_mm2 = core_area_um2 / 1e6
    placeable_area_mm2 = placeable_area_um2 / 1e6

    die_w, die_h = parse_bbox(m.get("design__die__bbox", ""))
    core_w, core_h = parse_bbox(m.get("design__core__bbox", ""))

    core_util = m.get("design__instance__utilization", 0.0)
    stdcell_util = m.get("design__instance__utilization__stdcell", 0.0)
    klayout_density_err = m.get("klayout__density_error__count", "N/A")

    stdcell_count = m.get("design__instance__count__stdcell", 0)
    macro_count = m.get("design__instance__count__macros", 0)
    fill_count = m.get("design__instance__count__class:fill_cell", 0)
    tap_count = m.get("design__instance__count__class:tap_cell", 0)
    endcap_count = m.get("design__instance__count__class:endcap_cell", 0)
    func_stdcell_count = stdcell_count - tap_count - endcap_count

    print(f"Metrics source: {path}\n")

    print("=== Utilization & DRC ===")
    print(f"Core utilization (stdcell + macros): {core_util * 100:.2f}% ({core_util:.6f})")
    print(f"Stdcell utilization:                 {stdcell_util * 100:.2f}% ({stdcell_util:.6f})")
    print(f"KLayout density DRC errors:          {klayout_density_err}\n")

    print("=== Area Breakdown ===")
    print(f"Die area:              {die_area_um2:>12,.0f} um^2 ({die_area_mm2:.3f} mm^2) [{die_w:.2f} x {die_h:.2f} um]")
    print(f"Core area:             {core_area_um2:>12,.0f} um^2 ({core_area_mm2:.3f} mm^2) [{core_w:.2f} x {core_h:.2f} um]")
    print(f"Placeable area:        {placeable_area_um2:>12,.0f} um^2 ({placeable_area_mm2:.3f} mm^2) [Core - Macros]")
    print(f"Stdcell area:          {stdcell_area_um2:>12,.0f} um^2 ({stdcell_count:,} cells)")
    print(f"Macro area:            {macro_area_um2:>12,.0f} um^2 ({macro_count:,} macros)")
    print(f"Fill cell area:        {fill_area_um2:>12,.0f} um^2 ({fill_count:,} cells)\n")

    print("=== Cell Counts ===")
    print(f"Logic + Tap + Endcap:  {stdcell_count:>12,}")
    print(f"  Logic only:          {func_stdcell_count:>12,}")
    print(f"  Tap cells:           {tap_count:>12,}")
    print(f"  Endcap cells:        {endcap_count:>12,}\n")

    print("=== Density (SC / mm^2) ===")
    print(f"{'Area Basis':<28} | {'Logic + Tap + Endcap':>22} | {'Logic Only':>18}")
    print("-" * 74)
    if placeable_area_mm2 > 0:
        print(
            f"{f'Per Placeable ({placeable_area_mm2:.3f} mm^2)':<28} | "
            f"{stdcell_count / placeable_area_mm2:>14,.1f} SC/mm^2 | "
            f"{func_stdcell_count / placeable_area_mm2:>10,.1f} SC/mm^2"
        )
    if core_area_mm2 > 0:
        print(
            f"{f'Per Core ({core_area_mm2:.3f} mm^2)':<28} | "
            f"{stdcell_count / core_area_mm2:>14,.1f} SC/mm^2 | "
            f"{func_stdcell_count / core_area_mm2:>10,.1f} SC/mm^2"
        )
    if die_area_mm2 > 0:
        print(
            f"{f'Per Die ({die_area_mm2:.3f} mm^2)':<28} | "
            f"{stdcell_count / die_area_mm2:>14,.1f} SC/mm^2 | "
            f"{func_stdcell_count / die_area_mm2:>10,.1f} SC/mm^2"
        )


if __name__ == "__main__":
    main()
