#!/usr/bin/env python3
"""Round-5 Final Closure to 0 DRC on board_r5.json -> drc_round5.json (6 remaining hops).

Fixes:
1. Removes the horizontal L1 AVDD_B (y=1510..1575) and AVDD_C (y=760..825) fence bars
   so PWM_W_B, PWM_U_B, PWM_V_C, PWM_U_C escape straight up onto L2/L16 first.
2. Routes PWM_W_B, PWM_U_B, PWM_V_C, PWM_U_C, SOA_B, HALL3_B first, then AVDD_B & AVDD_C,
   all with exact Euclidean clearance and >=25 mil same-net via separation.
"""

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

BOARD_JSON = r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb\board_r5.json"
DRC_JSON = r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb\drc_round5.json"
OUT_DIR = r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb"
PCB_DOC = "bd72e44179f90a0c"


def main():
    t0 = time.time()
    with open(BOARD_JSON, encoding="utf-8") as f:
        board = json.load(f)
    with open(DRC_JSON, encoding="utf-8") as f:
        drc = json.load(f)

    all_pads = []
    pads_by_net = defaultdict(list)
    for comp in board["components"]:
        for p in comp.get("pads", []):
            net = p.get("net") or ""
            rec = {
                "des": comp["designator"], "pin": p["padNumber"], "net": net,
                "layer": p["layer"], "x": p["x"], "y": p["y"], "w": p["width"], "h": p["height"],
            }
            all_pads.append(rec)
            if net:
                pads_by_net[net].append(rec)

    lines_by_id = {x["primitiveId"]: x for x in board["copper"]["lines"]}
    vias_by_id = {x["primitiveId"]: x for x in board["copper"]["vias"]}

    # Remove the L1 horizontal fence bridges of AVDD_B & AVDD_C in the U6/U7 top bays
    # (keep pad-touching stubs and keep C207_2/C307_2 trunks!)
    del_l = {
        # AVDD_B L1 fence at y=1510..1575
        "9cd89bcb1152958c", "65cdfd385e05b9b9", "edef4c6e62581835", "c8512f7215ed5a82",
        "88938f00b54cf682", "211861f3afe49843", "2ef73c19b6126537", "6d7b6bf828b97f15",
        # AVDD_C L1 fence at y=760..815
        "975abdbeb96a082c", "f4516ba537046422", "248cb3572e6ef496", "a5b3eeca16dc5256",
        "6bbfb5982f000f07", "2575ca6f0b53a13a", "d4010dded3ef68f4", "40434e74c2e13835",
        "38b34b64df9cdddb",
        # Also remove stray disconnected SOA_B stub at (1605,1425)->(1610,1420) if helpful? Wait keep or let union-find bridge it!
    }
    del_l = {i for i in del_l if i in lines_by_id}
    del_v = set()

    rem_lines = [x for x in board["copper"]["lines"] if x["primitiveId"] not in del_l]
    rem_vias = [x for x in board["copper"]["vias"] if x["primitiveId"] not in del_v]
    locked_ids = {x["primitiveId"] for x in rem_lines if x["locked"]} | {x["primitiveId"] for x in rem_vias if x["locked"]}

    aff_nets = ["SOA_B", "PWM_W_B", "PWM_U_B", "PWM_V_C", "PWM_U_C", "HALL3_B", "AVDD_B", "AVDD_C"]

    keepout, via_keepout = fd.build_keepouts(board)
    xs = np.arange(fd.NX, dtype=np.float32) * fd.GRID
    ys = np.arange(fd.NY, dtype=np.float32) * fd.GRID
    xg, yg = np.meshgrid(xs, ys)
    # Keep vias >= 28 mil above U6/U7 top pin pads (y > 775 / y > 1525)
    for y_lo, y_hi in ((735.0, 775.0), (1485.0, 1525.0)):
        via_keepout |= (xg >= 3065.0) & (xg <= 3215.0) & (yg >= y_lo) & (yg <= y_hi)

    added_lines = []
    added_vias = []
    new_counter = 0

    def add_seg(net, layer, x1, y1, x2, y2, w):
        nonlocal new_counter
        if math.hypot(x2 - x1, y2 - y1) < 0.2:
            return None
        new_counter += 1
        rec = {
            "primitiveId": f"R5_L_{new_counter}",
            "net": net, "layer": layer,
            "startX": round(x1, 2), "startY": round(y1, 2),
            "endX": round(x2, 2), "endY": round(y2, 2),
            "lineWidth": w, "locked": False,
        }
        rem_lines.append(rec)
        added_lines.append(rec)
        return rec

    def add_via(net, vx, vy):
        nonlocal new_counter
        new_counter += 1
        rec = {
            "primitiveId": f"R5_V_{new_counter}",
            "net": net, "x": round(vx, 2), "y": round(vy, 2),
            "holeDiameter": fd.VIA_HOLE, "diameter": fd.VIA_DIAM, "locked": False,
        }
        rem_vias.append(rec)
        added_vias.append(rec)
        return rec

    def get_net_components(net):
        nps = pads_by_net[net]
        nls = [x for x in rem_lines if x["net"] == net]
        nvs = [x for x in rem_vias if x["net"] == net]
        items = [("P", i, p) for i, p in enumerate(nps)] + [("L", i, l) for i, l in enumerate(nls)] + [("V", i, v) for i, v in enumerate(nvs)]
        n = len(items)
        parent = list(range(n))
        def find(a):
            while parent[a] != a:
                parent[a] = parent[parent[a]]
                a = parent[a]
            return a
        def union(a, b):
            ra, rb = find(a), find(b)
            if ra != rb:
                parent[ra] = rb
        ol, ov = len(nps), len(nps) + len(nls)
        for li, tr in enumerate(nls):
            r = tr["lineWidth"] * 0.5 + 0.5
            for pi, p in enumerate(nps):
                if p["layer"] != 12 and p["layer"] != tr["layer"]:
                    continue
                if fd.dist_pt_rect(tr["startX"], tr["startY"], p["x"], p["y"], p["w"], p["h"]) <= r or fd.dist_pt_rect(tr["endX"], tr["endY"], p["x"], p["y"], p["w"], p["h"]) <= r:
                    union(pi, ol + li)
            for vi, v in enumerate(nvs):
                if math.hypot(tr["startX"] - v["x"], tr["startY"] - v["y"]) <= v["diameter"] * 0.5 + 0.5 or math.hypot(tr["endX"] - v["x"], tr["endY"] - v["y"]) <= v["diameter"] * 0.5 + 0.5:
                    union(ol + li, ov + vi)
            for lj in range(li + 1, len(nls)):
                tr2 = nls[lj]
                if tr["layer"] == tr2["layer"] and fd.segs_intersect_or_close(tr["startX"], tr["startY"], tr["endX"], tr["endY"], tr2["startX"], tr2["startY"], tr2["endX"], tr2["endY"], (tr["lineWidth"] + tr2["lineWidth"]) * 0.5 * 0.8):
                    union(ol + li, ol + lj)
        for vi, v in enumerate(nvs):
            for pi, p in enumerate(nps):
                if fd.dist_pt_rect(v["x"], v["y"], p["x"], p["y"], p["w"], p["h"]) <= v["diameter"] * 0.5 + 0.5:
                    union(pi, ov + vi)
        comps = defaultdict(list)
        for idx in range(n):
            comps[find(idx)].append(items[idx])
        return [c for c in comps.values() if any(k == "P" for k, _, _ in c)]

    def nodes_for_component(comp, net, track_w):
        nodes = set()
        pad_entries = []
        for kind, _, obj in comp:
            if kind == "L" and obj["layer"] in fd.L2IDX:
                lidx = fd.L2IDX[obj["layer"]]
                for px, py in ((obj["startX"], obj["startY"]), (obj["endX"], obj["endY"])):
                    gx, gy = int(round(px / fd.GRID)), int(round(py / fd.GRID))
                    if 0 <= gx < fd.NX and 0 <= gy < fd.NY and abs(gx * fd.GRID - px) < 2.6 and abs(gy * fd.GRID - py) < 2.6:
                        nodes.add((lidx, gx, gy))
            elif kind == "V":
                gx, gy = int(round(obj["x"] / fd.GRID)), int(round(obj["y"] / fd.GRID))
                if 0 <= gx < fd.NX and 0 <= gy < fd.NY and abs(gx * fd.GRID - obj["x"]) < 2.6 and abs(gy * fd.GRID - obj["y"]) < 2.6:
                    for lidx in (0, 1, 2):
                        nodes.add((lidx, gx, gy))
            elif kind == "P":
                if obj["layer"] == 12:
                    gx, gy = int(round(obj["x"] / fd.GRID)), int(round(obj["y"] / fd.GRID))
                    for lidx in (0, 1, 2):
                        nodes.add((lidx, gx, gy))
                    continue
                has_copper = any(
                    tk == "L" and tobj["layer"] == obj["layer"]
                    and (fd.dist_pt_rect(tobj["startX"], tobj["startY"], obj["x"], obj["y"], obj["w"], obj["h"]) <= tobj["lineWidth"]*0.5 + 0.5
                         or fd.dist_pt_rect(tobj["endX"], tobj["endY"], obj["x"], obj["y"], obj["w"], obj["h"]) <= tobj["lineWidth"]*0.5 + 0.5)
                    for tk, _, tobj in comp
                )
                if has_copper:
                    continue
                en = fd.find_node_for_pad(obj, track_w, net, all_pads, rem_lines, rem_vias, keepout)
                if en is not None:
                    nodes.add(en)
                    pad_entries.append((obj, en))
        return nodes, pad_entries

    queue = list(aff_nets)
    do_not_rip = defaultdict(set)
    rip_budget = defaultdict(lambda: 3)
    rip_count = 0
    still_failed = []

    print(f"Round-5 final repair on {len(queue)} nets: {queue}", flush=True)
    while queue:
        net = queue.pop(0)
        comps = get_net_components(net)
        if len(comps) <= 1:
            continue
        _, entry_w = fd.net_widths(net)
        use_w = entry_w
        comps.sort(key=lambda c: -len(c))
        target_nodes, target_pad_entries = nodes_for_component(comps[0], net, use_w)
        for pad_obj, (el, egx, egy) in target_pad_entries:
            add_seg(net, fd.LAYERS[el], pad_obj["x"], pad_obj["y"], egx * fd.GRID, egy * fd.GRID, use_w)

        for ci in range(1, len(comps)):
            src_nodes, src_pad_entries = nodes_for_component(comps[ci], net, use_w)
            if not src_nodes or not target_nodes:
                still_failed.append((net, f"comp {ci} no anchors"))
                continue
            for pad_obj, (el, egx, egy) in src_pad_entries:
                add_seg(net, fd.LAYERS[el], pad_obj["x"], pad_obj["y"], egx * fd.GRID, egy * fd.GRID, use_w)

            path = f3.astar_r3(net, src_nodes, target_nodes, use_w, 6.15, 4.25, all_pads, rem_lines, rem_vias, keepout, via_keepout)
            if path is None and rip_budget[net] > 0 and rip_count < 25:
                soft_path = f3.astar_r3(
                    net, src_nodes, target_nodes, use_w, 6.08, 4.2,
                    all_pads, rem_lines, rem_vias, keepout, via_keepout,
                    soft_base_ids=locked_ids,
                    protected_nets=do_not_rip[net] | {"GND", net},
                )
                if soft_path is not None:
                    victims_l, victims_v, vnets = set(), set(), set()
                    for p_i, (lidx, gx, gy) in enumerate(soft_path):
                        px, py = gx * fd.GRID, gy * fd.GRID
                        has_via_here = (p_i + 1 < len(soft_path) and soft_path[p_i + 1][0] != lidx) or (p_i > 0 and soft_path[p_i - 1][0] != lidx)
                        for tr in rem_lines:
                            if tr["locked"] or tr["net"] == net or tr["net"] in do_not_rip[net]:
                                continue
                            if tr["layer"] == fd.LAYERS[lidx] and fd.dist_pt_seg(px, py, tr["startX"], tr["startY"], tr["endX"], tr["endY"]) < (tr["lineWidth"] * 0.5 + use_w * 0.5 + 4.3):
                                victims_l.add(tr["primitiveId"])
                                vnets.add(tr["net"])
                            elif has_via_here and tr["layer"] in (1, 2, 16) and fd.dist_pt_seg(px, py, tr["startX"], tr["startY"], tr["endX"], tr["endY"]) < (tr["lineWidth"] * 0.5 + fd.VIA_RAD + 6.1):
                                victims_l.add(tr["primitiveId"])
                                vnets.add(tr["net"])
                        for v in rem_vias:
                            if v["locked"] or v["net"] == net or v["net"] in do_not_rip[net]:
                                continue
                            req = max(v["diameter"] * 0.5 + fd.VIA_RAD + 6.1, 25.0) if has_via_here else (v["diameter"] * 0.5 + use_w * 0.5 + 6.1)
                            if math.hypot(px - v["x"], py - v["y"]) < req:
                                victims_v.add(v["primitiveId"])
                                vnets.add(v["net"])
                    if not victims_l and not victims_v:
                        path = soft_path
                        print(f"  R5-DIRECT {net}: comp {ci} len={len(path)}", flush=True)
                    else:
                        rip_budget[net] -= 1
                        rip_count += 1
                        print(f"  R5-RIPUP {net}: clearing {sorted(vnets)} ({len(victims_l)}L, {len(victims_v)}V)", flush=True)
                        for pid in victims_l:
                            if pid in lines_by_id:
                                del_l.add(pid)
                        for pid in victims_v:
                            if pid in vias_by_id:
                                del_v.add(pid)
                        for vn in vnets:
                            do_not_rip[vn].add(net)
                            if vn not in queue:
                                queue.append(vn)
                        rem_lines[:] = [x for x in rem_lines if x["primitiveId"] not in victims_l]
                        rem_vias[:] = [x for x in rem_vias if x["primitiveId"] not in victims_v]
                        added_lines[:] = [x for x in added_lines if x["primitiveId"] not in victims_l]
                        added_vias[:] = [x for x in added_vias if x["primitiveId"] not in victims_v]
                        path = f3.astar_r3(net, src_nodes, target_nodes, use_w, 6.08, 4.2, all_pads, rem_lines, rem_vias, keepout, via_keepout)

            if path is None:
                still_failed.append((net, f"comp {ci} unrouted"))
                print(f"  STILL FAILED {net} comp {ci}", flush=True)
                continue

            segs, vs = fd.simplify_path(path)
            for lnum, x1, y1, x2, y2 in segs:
                add_seg(net, lnum, x1, y1, x2, y2, use_w)
            for vx, vy in vs:
                add_via(net, vx, vy)
            for node in path:
                target_nodes.add(node)

    print(f"\nRound-5 complete in {time.time()-t0:.1f}s: del_l={len(del_l)} del_v={len(del_v)} add_l={len(added_lines)} add_v={len(added_vias)}")
    print("  Still failed:", still_failed)

    with open(os.path.join(OUT_DIR, "repair5_delete.json"), "w", encoding="utf-8") as f:
        json.dump({"lineIds": sorted(del_l), "viaIds": sorted(del_v), "stillFailed": still_failed}, f, indent=2)

    steps = []
    for i, v in enumerate(added_vias):
        steps.append({"id": f"r5v{i}", "action": "pcb.via.create", "payload": {"x": v["x"], "y": v["y"], "holeDiameter": fd.VIA_HOLE, "diameter": fd.VIA_DIAM, "net": v["net"]}})
    for i, tr in enumerate(added_lines):
        steps.append({"id": f"r5t{i}", "action": "pcb.line.create", "payload": {"startX": tr["startX"], "startY": tr["startY"], "endX": tr["endX"], "endY": tr["endY"], "layer": tr["layer"], "lineWidth": tr["lineWidth"], "net": tr["net"]}})

    with open(os.path.join(OUT_DIR, "repair5_apply.json"), "w", encoding="utf-8") as f:
        json.dump({"version": 1, "meta": {"name": "repair5_apply", "doc": PCB_DOC}, "defaults": {"timeoutSec": 30, "retry": 1}, "steps": steps}, f, indent=2)
    print(f"Wrote repair5_delete.json and repair5_apply.json ({len(steps)} steps)")


if __name__ == "__main__":
    main()
