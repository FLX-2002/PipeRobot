#!/usr/bin/env python3
"""Solve the final 2 remaining DRC nets on board_r7.json: HALL3_B and AVDD_B."""

import json
import math
import os
import sys
import time
from collections import defaultdict
import numpy as np

sys.path.insert(0, r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb")
import fix_drc as fd
import fix_drc_r3 as f3

BOARD_JSON = r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb\board_r7.json"
OUT_DIR = r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb"
PCB_DOC = "bd72e44179f90a0c"


def exact_check_new(added_lines, added_vias, all_pads, rem_lines, rem_vias):
    """Exact DRC check of newly added lines/vias against all board primitives."""
    errs = []
    # Check each added line
    for tr in added_lines:
        net = tr["net"]
        lnum = tr["layer"]
        rw = tr["lineWidth"] * 0.5
        for p in all_pads:
            if p["net"] == net or (p["layer"] != 12 and p["layer"] != lnum):
                continue
            d1 = fd.dist_pt_rect(tr["startX"], tr["startY"], p["x"], p["y"], p["w"], p["h"]) - rw
            d2 = fd.dist_pt_rect(tr["endX"], tr["endY"], p["x"], p["y"], p["w"], p["h"]) - rw
            if min(d1, d2) < 5.95:
                errs.append(f"L-pad {net} vs {p['des']}_{p['pin']}({p['net']}) d={min(d1,d2):.2f}")
        for v in rem_vias:
            if v["net"] == net:
                continue
            d = fd.dist_pt_seg(v["x"], v["y"], tr["startX"], tr["startY"], tr["endX"], tr["endY"]) - rw - v["diameter"] * 0.5
            if d < 5.95:
                errs.append(f"L-via {net} vs {v['net']}({v['x']},{v['y']}) d={d:.2f}")
        for o in rem_lines:
            if o["primitiveId"] == tr["primitiveId"] or o["net"] == net or o["layer"] != lnum:
                continue
            d = min(
                fd.dist_pt_seg(tr["startX"], tr["startY"], o["startX"], o["startY"], o["endX"], o["endY"]),
                fd.dist_pt_seg(tr["endX"], tr["endY"], o["startX"], o["startY"], o["endX"], o["endY"]),
                fd.dist_pt_seg(o["startX"], o["startY"], tr["startX"], tr["startY"], tr["endX"], tr["endY"]),
                fd.dist_pt_seg(o["endX"], o["endY"], tr["startX"], tr["startY"], tr["endX"], tr["endY"]),
            ) - rw - o["lineWidth"] * 0.5
            if fd.segs_intersect_or_close(tr["startX"], tr["startY"], tr["endX"], tr["endY"], o["startX"], o["startY"], o["endX"], o["endY"], rw + o["lineWidth"] * 0.5 + 4.05):
                errs.append(f"L-L {net} vs {o['net']} L{lnum} d={d:.2f}")
    for v in added_vias:
        net = v["net"]
        vx, vy = v["x"], v["y"]
        for p in all_pads:
            if p["net"] == net:
                continue
            d = fd.dist_pt_rect(vx, vy, p["x"], p["y"], p["w"], p["h"]) - fd.VIA_RAD
            if d < 5.95:
                errs.append(f"V-pad {net} vs {p['des']}_{p['pin']}({p['net']}) d={d:.2f}")
        for ov in rem_vias:
            if ov["primitiveId"] == v["primitiveId"]:
                continue
            d_edge = math.hypot(vx - ov["x"], vy - ov["y"]) - fd.VIA_RAD - ov["diameter"] * 0.5
            d_hole = math.hypot(vx - ov["x"], vy - ov["y"]) - fd.VIA_HOLE * 0.5 - ov["holeDiameter"] * 0.5
            if d_hole < 11.9 or (ov["net"] != net and d_edge < 5.95):
                errs.append(f"V-V {net}({vx},{vy}) vs {ov['net']}({ov['x']},{ov['y']}) edge={d_edge:.2f} hole={d_hole:.2f}")
    return errs


def main():
    t0 = time.time()
    with open(BOARD_JSON, encoding="utf-8") as f:
        board = json.load(f)

    all_pads = []
    for comp in board["components"]:
        for p in comp.get("pads", []):
            all_pads.append({
                "des": comp["designator"], "pin": p["padNumber"], "net": p.get("net") or "",
                "layer": p["layer"], "x": p["x"], "y": p["y"], "w": p["width"], "h": p["height"],
            })

    lines_by_id = {x["primitiveId"]: x for x in board["copper"]["lines"]}
    vias_by_id = {x["primitiveId"]: x for x in board["copper"]["vias"]}

    # Clear PWM_U_B, PWM_V_B, AVDD_B upper-bay crossovers in U6 top (3100..3215, 1510..1600)
    # Keep pad stubs + L16/L2 outer trunks
    del_l = set()
    del_v = set()
    for tr in board["copper"]["lines"]:
        if tr["locked"]:
            continue
        if tr["net"] == "AVDD_B" and tr["layer"] == 1:
            # Keep only pad stubs on U6_32, U6_30, U6_28, U6_25, C207_2 and (3070,1510)->(3030,1510)
            if tr["primitiveId"] in {"43e69df853a74546", "e8d119f132bf29fd", "7633b2d973ef7d50", "e00b7962353697a0"}:
                pass
            # Check exact coordinates from U6 bay dump:
            pts = (round(tr["startX"]), round(tr["startY"]), round(tr["endX"]), round(tr["endY"]))
            if pts in {(3210,1510,3200,1510), (3200,1510,3160,1550), (3160,1550,3160,1565), (3160,1565,3130,1595), (3130,1595,3120,1595), (3120,1595,3115,1595)}:
                del_l.add(tr["primitiveId"])
        elif tr["net"] == "PWM_V_B" and tr["layer"] == 1:
            pts = (round(tr["startX"]), round(tr["startY"]), round(tr["endX"]), round(tr["endY"]))
            if pts in {(3130,1485,3130,1515), (3130,1515,3100,1545), (3100,1545,3075,1545)}:
                del_l.add(tr["primitiveId"])
        elif tr["net"] == "PWM_U_B" and tr["layer"] == 1:
            pts = (round(tr["startX"]), round(tr["startY"]), round(tr["endX"]), round(tr["endY"]))
            if pts in {(3170,1510,3165,1515), (3165,1515,3165,1520), (3165,1520,3135,1550)}:
                del_l.add(tr["primitiveId"])
    for v in board["copper"]["vias"]:
        if not v["locked"] and v["net"] == "PWM_U_B" and abs(v["x"] - 3135) < 1 and abs(v["y"] - 1550) < 1:
            del_v.add(v["primitiveId"])

    print(f"Clearing {len(del_l)} lines, {len(del_v)} vias in U6 bay", flush=True)
    rem_lines = [x for x in board["copper"]["lines"] if x["primitiveId"] not in del_l]
    rem_vias = [x for x in board["copper"]["vias"] if x["primitiveId"] not in del_v]
    locked_ids = {x["primitiveId"] for x in rem_lines if x["locked"]} | {x["primitiveId"] for x in rem_vias if x["locked"]}
    keepout, via_keepout = fd.build_keepouts(board)

    added_lines = []
    added_vias = []
    cnt = 0

    def add_seg(net, layer, x1, y1, x2, y2, w):
        nonlocal cnt
        if math.hypot(x2 - x1, y2 - y1) < 0.2:
            return
        cnt += 1
        rec = {"primitiveId": f"F2_L_{cnt}", "net": net, "layer": layer, "startX": round(x1, 2), "startY": round(y1, 2), "endX": round(x2, 2), "endY": round(y2, 2), "lineWidth": w, "locked": False}
        rem_lines.append(rec)
        added_lines.append(rec)

    def add_via(net, vx, vy):
        nonlocal cnt
        cnt += 1
        rec = {"primitiveId": f"F2_V_{cnt}", "net": net, "x": round(vx, 2), "y": round(vy, 2), "holeDiameter": fd.VIA_HOLE, "diameter": fd.VIA_DIAM, "locked": False}
        rem_vias.append(rec)
        added_vias.append(rec)

    # 1. Route HALL3_B directly: U1_139 (0, 185, 336) -> J10_5 (all 3 layers at (559, 27))
    sp = f3.astar_r3("HALL3_B", {(0, 185, 336)}, {(0, 559, 27), (1, 559, 27), (2, 559, 27)}, 7.0, 6.08, 4.2, all_pads, rem_lines, rem_vias, keepout, via_keepout, soft_base_ids=locked_ids)
    if sp is None:
        raise RuntimeError("HALL3_B failed!")
    segs, vs = fd.simplify_path(sp)
    for lnum, x1, y1, x2, y2 in segs:
        add_seg("HALL3_B", lnum, x1, y1, x2, y2, 7.0)
    for vx, vy in vs:
        add_via("HALL3_B", vx, vy)
    print(f"HALL3_B routed: {len(segs)} segs, {len(vs)} vias", flush=True)

    # 2. Exact conflict-free 3D interleaved fanout in U6 bay:
    # AVDD_B U6_30 (x=3110) -> C207_2 (3100,1575) on L1
    add_seg("AVDD_B", 1, 3110.0, 1510.0, 3110.0, 1565.0, 8.0)
    add_seg("AVDD_B", 1, 3110.0, 1565.0, 3100.0, 1575.0, 8.0)

    # PWM_V_B U6_29 (x=3130.8) -> L1 (3125, 1515) -> (3125, 1555) -> (3140, 1570) -> (3140, 1630) -> (3120, 1650) -> (3095, 1650) -> (3070, 1625)
    add_seg("PWM_V_B", 1, 3130.8, 1486.9, 3125.0, 1515.0, 7.0)
    add_seg("PWM_V_B", 1, 3125.0, 1515.0, 3125.0, 1555.0, 7.0)
    add_seg("PWM_V_B", 1, 3125.0, 1555.0, 3140.0, 1570.0, 7.0)
    add_seg("PWM_V_B", 1, 3140.0, 1570.0, 3140.0, 1630.0, 7.0)
    add_seg("PWM_V_B", 1, 3140.0, 1630.0, 3120.0, 1650.0, 7.0)
    add_seg("PWM_V_B", 1, 3120.0, 1650.0, 3095.0, 1650.0, 7.0)
    add_seg("PWM_V_B", 1, 3095.0, 1650.0, 3070.0, 1625.0, 7.0)

    # AVDD_B U6_28 (x=3150) -> via (3155, 1545) -> L16 (3155, 1555) -> (3115, 1595)
    add_seg("AVDD_B", 1, 3150.0, 1510.0, 3155.0, 1515.0, 8.0)
    add_seg("AVDD_B", 1, 3155.0, 1515.0, 3155.0, 1545.0, 8.0)
    add_via("AVDD_B", 3155.0, 1545.0)
    add_seg("AVDD_B", 16, 3155.0, 1545.0, 3155.0, 1555.0, 8.0)
    add_seg("AVDD_B", 16, 3155.0, 1555.0, 3115.0, 1595.0, 8.0)

    # PWM_U_B U6_27 (x=3170) -> (3178, 1518) -> (3178, 1595) -> via (3178, 1595) -> L2 (3153, 1595) -> (3128, 1570) -> (3115, 1570)
    add_seg("PWM_U_B", 1, 3170.0, 1510.0, 3178.0, 1518.0, 7.0)
    add_seg("PWM_U_B", 1, 3178.0, 1518.0, 3178.0, 1595.0, 7.0)
    add_via("PWM_U_B", 3178.0, 1595.0)
    add_seg("PWM_U_B", 2, 3178.0, 1595.0, 3153.0, 1595.0, 7.0)
    add_seg("PWM_U_B", 2, 3153.0, 1595.0, 3128.0, 1570.0, 7.0)
    add_seg("PWM_U_B", 2, 3128.0, 1570.0, 3115.0, 1570.0, 7.0)

    # AVDD_B U6_25 (x=3210) -> L1 (3200, 1520) -> (3200, 1565) -> via (3200, 1565) -> L2 (3180, 1545) -> (3155, 1545)
    add_seg("AVDD_B", 1, 3210.0, 1510.0, 3200.0, 1520.0, 8.0)
    add_seg("AVDD_B", 1, 3200.0, 1520.0, 3200.0, 1565.0, 8.0)
    add_via("AVDD_B", 3200.0, 1565.0)
    add_seg("AVDD_B", 2, 3200.0, 1565.0, 3180.0, 1545.0, 8.0)
    add_seg("AVDD_B", 2, 3180.0, 1545.0, 3155.0, 1545.0, 8.0)

    errs = exact_check_new(added_lines, added_vias, all_pads, rem_lines, rem_vias)
    print(f"Exact DRC pre-check errors: {len(errs)}", errs[:15], flush=True)

    with open(os.path.join(OUT_DIR, "final2_delete.json"), "w", encoding="utf-8") as f:
        json.dump({"lineIds": sorted(del_l), "viaIds": sorted(del_v)}, f, indent=2)
    steps = []
    for i, v in enumerate(added_vias):
        steps.append({"id": f"fv{i}", "action": "pcb.via.create", "payload": {"x": v["x"], "y": v["y"], "holeDiameter": fd.VIA_HOLE, "diameter": fd.VIA_DIAM, "net": v["net"]}})
    for i, tr in enumerate(added_lines):
        steps.append({"id": f"ft{i}", "action": "pcb.line.create", "payload": {"startX": tr["startX"], "startY": tr["startY"], "endX": tr["endX"], "endY": tr["endY"], "layer": tr["layer"], "lineWidth": tr["lineWidth"], "net": tr["net"]}})
    with open(os.path.join(OUT_DIR, "final2_apply.json"), "w", encoding="utf-8") as f:
        json.dump({"version": 1, "meta": {"name": "final2_apply", "doc": PCB_DOC}, "defaults": {"timeoutSec": 30, "retry": 1}, "steps": steps}, f, indent=2)
    print(f"Done in {time.time()-t0:.1f}s! Wrote final2_delete.json and final2_apply.json ({len(steps)} steps)")


if __name__ == "__main__":
    main()
