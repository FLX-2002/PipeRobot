#!/usr/bin/env python3
"""Minimal local fix for the final 4 via clearance spots on board_r8.json."""

import json
import math
import os
import sys

sys.path.insert(0, r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb")
import fix_drc as fd
import fix_drc_r3 as f3

BOARD_JSON = r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb\board_r8.json"
OUT_DIR = r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb"
PCB_DOC = "bd72e44179f90a0c"


def exact_check_full(added_lines, added_vias, all_pads, rem_lines, rem_vias):
    """Full exact DRC check including Track-to-Via and Hole-to-Track on all layers."""
    errs = []
    for tr in added_lines:
        net = tr["net"]
        lnum = tr["layer"]
        rw = tr["lineWidth"] * 0.5
        for p in all_pads:
            if p["net"] == net or (p["layer"] != 12 and p["layer"] != lnum):
                continue
            d1 = fd.dist_pt_rect(tr["startX"], tr["startY"], p["x"], p["y"], p["w"], p["h"]) - rw
            d2 = fd.dist_pt_rect(tr["endX"], tr["endY"], p["x"], p["y"], p["w"], p["h"]) - rw
            if min(d1, d2) < 6.00:
                errs.append(f"L-pad {net} vs {p['des']}_{p['pin']}({p['net']}) d={min(d1,d2):.2f}")
        for v in rem_vias:
            if v["net"] == net:
                continue
            dist_c = fd.dist_pt_seg(v["x"], v["y"], tr["startX"], tr["startY"], tr["endX"], tr["endY"])
            d_edge = dist_c - rw - v["diameter"] * 0.5
            d_hole = dist_c - rw - v["holeDiameter"] * 0.5
            if d_edge < 6.00 or d_hole < 6.95:
                errs.append(f"L-via {net} vs {v['net']}({v['x']},{v['y']}) e={d_edge:.2f} h={d_hole:.2f}")
        for o in rem_lines:
            if o["primitiveId"] == tr["primitiveId"] or o["net"] == net or o["layer"] != lnum:
                continue
            if fd.segs_intersect_or_close(tr["startX"], tr["startY"], tr["endX"], tr["endY"], o["startX"], o["startY"], o["endX"], o["endY"], rw + o["lineWidth"] * 0.5 + 4.05):
                errs.append(f"L-L {net} vs {o['net']} L{lnum}")
    for v in added_vias:
        net = v["net"]
        vx, vy = v["x"], v["y"]
        for p in all_pads:
            if p["net"] == net:
                continue
            d = fd.dist_pt_rect(vx, vy, p["x"], p["y"], p["w"], p["h"]) - fd.VIA_RAD
            if d < 6.00:
                errs.append(f"V-pad {net}({vx},{vy}) vs {p['des']}_{p['pin']}({p['net']}) d={d:.2f}")
        for ov in rem_vias:
            if ov["primitiveId"] == v["primitiveId"]:
                continue
            d_c = math.hypot(vx - ov["x"], vy - ov["y"])
            d_edge = d_c - fd.VIA_RAD - ov["diameter"] * 0.5
            d_hole = d_c - fd.VIA_HOLE * 0.5 - ov["holeDiameter"] * 0.5
            if d_hole < 11.95 or (ov["net"] != net and d_edge < 6.00):
                errs.append(f"V-V {net}({vx},{vy}) vs {ov['net']}({ov['x']},{ov['y']}) e={d_edge:.2f} h={d_hole:.2f}")
        for l in rem_lines:
            if l.get("net") == net:
                continue
            dist_c = fd.dist_pt_seg(vx, vy, l["startX"], l["startY"], l["endX"], l["endY"])
            d_edge = dist_c - fd.VIA_RAD - l["lineWidth"] * 0.5
            d_hole = dist_c - fd.VIA_HOLE * 0.5 - l["lineWidth"] * 0.5
            if d_edge < 6.00 or d_hole < 6.95:
                errs.append(f"V-L {net}({vx},{vy}) vs {l.get('net')} L{l['layer']} e={d_edge:.2f} h={d_hole:.2f}")
    return errs


def main():
    with open(BOARD_JSON, encoding="utf-8-sig") as f:
        board = json.load(f)

    all_pads = [
        {
            "des": comp["designator"], "pin": p["padNumber"], "net": p.get("net") or "",
            "layer": p["layer"], "x": p["x"], "y": p["y"], "w": p["width"], "h": p["height"],
        }
        for comp in board["components"]
        for p in comp.get("pads", [])
    ]

    del_l = {
        # Spot 1 (HALL3_B U1_139 -> (1100, 1635))
        "ff10ff07d84b4d3e", "e04b3567b58a97a0", "0c31bb9fc76b4501", "fc765f003c97651b", "b319cee4f667478e",
        # Spot 2 (HALL3_B (1830,1110) -> (1915,1025))
        "41f5ff379aba8623", "9b2b64f3fbbc2e53",
        # Spot 3 (dead PWM_U_B stub + AVDD_B via (3155,1545) legs)
        "e38317cebf03bbbd", "dac2e47f6427de87", "367c0117d88d4434", "fd259191b5954402",
        # Spot 4 (NFAULT_B L16 around AVDD_B via (3200,1565))
        "c1089c8cdca08ccc", "8ea073782303c05a", "4e20b5fe9ad19b9c",
    }
    del_v = {
        "8f86a4b8b92efa9c",  # Spot 1
        "4e3b32bb5aa917d9",  # Spot 1
        "ac2d3c708681a4ac",  # Spot 2
        "222fbe38ac9bc58c",  # Spot 3
    }

    rem_lines = [x for x in board["copper"]["lines"] if x["primitiveId"] not in del_l]
    rem_vias = [x for x in board["copper"]["vias"] if x["primitiveId"] not in del_v]
    locked_ids = {x["primitiveId"] for x in rem_lines if x["locked"]} | {x["primitiveId"] for x in rem_vias if x["locked"]}

    keepout, via_keepout = fd.build_keepouts(board)
    # Also mark ALL rem_lines onto via_keepout with full track_half + via_rad + 6.5 clearance so A* only drops clean vias!
    ROWS, COLS = via_keepout.shape
    RES = 5
    for l in rem_lines:
        net = l.get("net") or ""
        clear_r = l["lineWidth"] * 0.5 + fd.VIA_RAD + 6.5
        x0 = max(0, int((min(l["startX"], l["endX"]) - clear_r) // RES))
        x1 = min(COLS - 1, int((max(l["startX"], l["endX"]) + clear_r) // RES))
        y0 = max(0, int((min(l["startY"], l["endY"]) - clear_r) // RES))
        y1 = min(ROWS - 1, int((max(l["startY"], l["endY"]) + clear_r) // RES))
        # Rasterize exact segment box into via_keepout (safe except for endpoints matching net, handled by start/goal)
        for gy in range(y0, y1 + 1):
            cy = gy * RES
            for gx in range(x0, x1 + 1):
                cx = gx * RES
                if fd.dist_pt_seg(cx, cy, l["startX"], l["startY"], l["endX"], l["endY"]) < clear_r:
                    # Do not block if already via_keepout? No, set in via_keepout unless it's our own net!
                    if net not in ("HALL3_B",):
                        via_keepout[gy, gx] = 1

    added_lines = []
    added_vias = []
    cnt = 0

    def add_seg(net, layer, x1, y1, x2, y2, w):
        nonlocal cnt
        if math.hypot(x2 - x1, y2 - y1) < 0.2:
            return
        cnt += 1
        rec = {
            "primitiveId": f"R8_L_{cnt}", "net": net, "layer": layer,
            "startX": round(x1, 2), "startY": round(y1, 2),
            "endX": round(x2, 2), "endY": round(y2, 2),
            "lineWidth": w, "locked": False,
        }
        rem_lines.append(rec)
        added_lines.append(rec)

    def add_via(net, vx, vy):
        nonlocal cnt
        cnt += 1
        rec = {
            "primitiveId": f"R8_V_{cnt}", "net": net,
            "x": round(vx, 2), "y": round(vy, 2),
            "holeDiameter": fd.VIA_HOLE, "diameter": fd.VIA_DIAM, "locked": False,
        }
        rem_vias.append(rec)
        added_vias.append(rec)

    # 1. Spot 1: HALL3_B L1 (925, 1680) -> south of GND(883,1683.4) -> via (868, 1710) -> sp16 -> L2 (1100, 1635)
    l1_pts = [(925.0, 1680.0), (910.0, 1680.0), (902.0, 1694.0), (892.0, 1707.0), (868.0, 1710.0)]
    for i in range(len(l1_pts) - 1):
        add_seg("HALL3_B", 1, l1_pts[i][0], l1_pts[i][1], l1_pts[i + 1][0], l1_pts[i + 1][1], 7.0)
    add_via("HALL3_B", 868.0, 1710.0)
    add_seg("HALL3_B", 16, 868.0, 1710.0, 1000.0, 1710.0, 7.0)
    add_seg("HALL3_B", 16, 1000.0, 1710.0, 1065.0, 1645.0, 7.0)
    add_seg("HALL3_B", 16, 1065.0, 1645.0, 1080.0, 1645.0, 7.0)
    add_via("HALL3_B", 1080.0, 1645.0)
    add_seg("HALL3_B", 2, 1080.0, 1645.0, 1090.0, 1635.0, 7.0)
    add_seg("HALL3_B", 2, 1090.0, 1635.0, 1100.0, 1635.0, 7.0)

    # 2. Spot 2: HALL3_B L1 (1830, 1110) -> (1872, 1063.3) -> via (1872, 1063.3) -> L16 (1915, 1025)
    add_seg("HALL3_B", 1, 1830.0, 1110.0, 1872.0, 1063.3, 7.0)
    add_via("HALL3_B", 1872.0, 1063.3)
    add_seg("HALL3_B", 16, 1872.0, 1063.3, 1915.0, 1025.0, 7.0)

    # 3. Spot 3: AVDD_B via moved 3 mil South (3155, 1545) -> (3155, 1548)
    add_seg("AVDD_B", 1, 3155.0, 1515.0, 3155.0, 1548.0, 8.0)
    add_via("AVDD_B", 3155.0, 1548.0)
    add_seg("AVDD_B", 16, 3155.0, 1548.0, 3155.0, 1555.0, 8.0)
    add_seg("AVDD_B", 2, 3180.0, 1545.0, 3155.0, 1548.0, 8.0)

    # 4. Spot 4: NFAULT_B L16 rerouted cleanly around AVDD_B via (3200, 1565) & NSLEEP_B via (3235, 1535)
    add_seg("NFAULT_B", 16, 3090.0, 1425.0, 3200.0, 1535.0, 7.0)
    add_seg("NFAULT_B", 16, 3200.0, 1535.0, 3204.0, 1535.0, 7.0)
    add_seg("NFAULT_B", 16, 3204.0, 1535.0, 3224.0, 1555.0, 7.0)
    add_seg("NFAULT_B", 16, 3224.0, 1555.0, 3224.0, 1567.0, 7.0)
    add_seg("NFAULT_B", 16, 3224.0, 1567.0, 3232.0, 1575.0, 7.0)
    add_seg("NFAULT_B", 16, 3232.0, 1575.0, 3235.0, 1575.0, 7.0)

    errs = exact_check_full(added_lines, added_vias, all_pads, rem_lines, rem_vias)
    print(f"FULL EXACT DRC ERRORS: {len(errs)}", errs[:20])

    with open(os.path.join(OUT_DIR, "r8_patch_delete.json"), "w", encoding="utf-8") as f:
        json.dump({"lineIds": sorted(del_l), "viaIds": sorted(del_v)}, f, indent=2)

    steps = []
    for i, v in enumerate(added_vias):
        steps.append({
            "id": f"pv{i}",
            "action": "pcb.via.create",
            "payload": {"x": v["x"], "y": v["y"], "holeDiameter": v["holeDiameter"], "diameter": v["diameter"], "net": v["net"]},
        })
    for i, l in enumerate(added_lines):
        steps.append({
            "id": f"pt{i}",
            "action": "pcb.line.create",
            "payload": {"layer": l["layer"], "startX": l["startX"], "startY": l["startY"], "endX": l["endX"], "endY": l["endY"], "lineWidth": l["lineWidth"], "net": l["net"]},
        })
    with open(os.path.join(OUT_DIR, "r8_patch_apply.json"), "w", encoding="utf-8") as f:
        json.dump({"version": 1, "meta": {"name": "r8_patch_apply", "doc": PCB_DOC}, "defaults": {"timeoutSec": 30, "retry": 1}, "steps": steps}, f, indent=2)
    print(f"Wrote r8_patch_delete.json and r8_patch_apply.json ({len(steps)} steps)")


if __name__ == "__main__":
    main()
