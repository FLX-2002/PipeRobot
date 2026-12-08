#!/usr/bin/env python3
"""Round-4 Final Closure on board_r4.json -> drc_round4.json (14 items).

1. Deletes duplicate NSLEEP_B via af810e891a93c939.
2. Clears the 3 tight DRV8316 top-bay vias + tight AVDD_A arch so U5/U6/U7 top pins
   fan out straight past the pin row before dropping vias (via_keepout bay).
3. Routes HALL3_B, SOA_B, PWM_V_A, PWM_V_B, PWM_W_B, AVDD_C (+ re-stitched bay pins)
   with exact Euclidean clearance + same-net via spacing >= 25 mil.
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

BOARD_JSON = r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb\board_r4.json"
DRC_JSON = r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb\drc_round4.json"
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

    del_l = set()
    del_v = {"af810e891a93c939"}  # NSLEEP_B duplicate via at (1930, 1760)

    # Clear the 3 tight DRV top-bay vias & tight L1 bridging lines inside U5/U6/U7 pin bays
    # so every pin fans straight out above the bay before dropping vias
    bay_vias = {"49028b62eac4d770", "997c04f31e0ec61a", "f3a55798a76813e3"}
    del_v |= (bay_vias & set(vias_by_id.keys()))

    for tr in board["copper"]["lines"]:
        if tr["locked"]:
            continue
        # Remove tight L1 arch/bridges in U5 (2255..2290), U6 (1505..1545), U7 (755..795) bays
        # while keeping pad-connected short exit stubs (touching a pad)
        touches_pad = any(
            (p["layer"] == 12 or p["layer"] == tr["layer"])
            and p["net"] == tr["net"]
            and (
                fd.dist_pt_rect(tr["startX"], tr["startY"], p["x"], p["y"], p["w"], p["h"]) <= tr["lineWidth"] * 0.5 + 0.5
                or fd.dist_pt_rect(tr["endX"], tr["endY"], p["x"], p["y"], p["w"], p["h"]) <= tr["lineWidth"] * 0.5 + 0.5
            )
            for p in pads_by_net.get(tr["net"], [])
        )
        if touches_pad:
            continue
        mx = (tr["startX"] + tr["endX"]) * 0.5
        my = (tr["startY"] + tr["endY"]) * 0.5
        if 3060 <= mx <= 3220 and tr["layer"] == 1:
            if (2255 <= my <= 2306 and tr["net"] in ("AVDD_A", "PWM_V_A", "PWM_W_A", "PWM_U_A")) or \
               (1505 <= my <= 1556 and tr["net"] in ("AVDD_B", "PWM_V_B", "PWM_W_B", "PWM_U_B")) or \
               (755 <= my <= 800 and tr["net"] in ("AVDD_C", "PWM_V_C", "PWM_W_C", "PWM_U_C")):
                del_l.add(tr["primitiveId"])

    rem_lines = [x for x in board["copper"]["lines"] if x["primitiveId"] not in del_l]
    rem_vias = [x for x in board["copper"]["vias"] if x["primitiveId"] not in del_v]
    locked_ids = {x["primitiveId"] for x in rem_lines if x["locked"]} | {x["primitiveId"] for x in rem_vias if x["locked"]}

    aff_nets = set([v["net"] for v in drc["violations"]])
    aff_nets |= {lines_by_id[i]["net"] for i in del_l} | {vias_by_id[i]["net"] for i in del_v}
    aff_nets.discard("")
    aff_nets.discard("GND")
    aff_nets.discard("NSLEEP_B")  # only had duplicate via deleted; verify via components

    keepout, via_keepout = fd.build_keepouts(board)
    # Add DRV8316 top-bay via keepouts so vias drop cleanly above y=795 / 1545 / 2295
    xs = np.arange(fd.NX, dtype=np.float32) * fd.GRID
    ys = np.arange(fd.NY, dtype=np.float32) * fd.GRID
    xg, yg = np.meshgrid(xs, ys)
    for y_lo, y_hi in ((735.0, 795.0), (1485.0, 1545.0), (2235.0, 2295.0)):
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
            "primitiveId": f"R4_L_{new_counter}",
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
            "primitiveId": f"R4_V_{new_counter}",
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

    # Route signals first, AVDD last (so PWM pins escape straight out cleanly before AVDD stitches horizontally above!)
    queue = sorted(aff_nets, key=lambda n: (1 if n.startswith("AVDD") else 0, n))
    do_not_rip = defaultdict(set)
    rip_budget = defaultdict(lambda: 3)
    rip_count = 0
    still_failed = []

    print(f"Round-4 repair on {len(queue)} nets: {queue}", flush=True)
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

            path = f3.astar_r3(net, src_nodes, target_nodes, use_w, 6.2, 4.3, all_pads, rem_lines, rem_vias, keepout, via_keepout)
            if path is None and rip_budget[net] > 0 and rip_count < 30:
                soft_path = f3.astar_r3(
                    net, src_nodes, target_nodes, use_w, 6.1, 4.2,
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
                        print(f"  R4-DIRECT {net}: comp {ci} len={len(path)}", flush=True)
                    else:
                        rip_budget[net] -= 1
                        rip_count += 1
                        print(f"  R4-RIPUP {net}: clearing {sorted(vnets)} ({len(victims_l)}L, {len(victims_v)}V)", flush=True)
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
                        path = f3.astar_r3(net, src_nodes, target_nodes, use_w, 6.1, 4.2, all_pads, rem_lines, rem_vias, keepout, via_keepout)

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

    print(f"\nRound-4 complete in {time.time()-t0:.1f}s: del_l={len(del_l)} del_v={len(del_v)} add_l={len(added_lines)} add_v={len(added_vias)}")
    print("  Still failed:", still_failed)

    with open(os.path.join(OUT_DIR, "repair4_delete.json"), "w", encoding="utf-8") as f:
        json.dump({"lineIds": sorted(del_l), "viaIds": sorted(del_v), "stillFailed": still_failed}, f, indent=2)

    steps = []
    for i, v in enumerate(added_vias):
        steps.append({"id": f"r4v{i}", "action": "pcb.via.create", "payload": {"x": v["x"], "y": v["y"], "holeDiameter": fd.VIA_HOLE, "diameter": fd.VIA_DIAM, "net": v["net"]}})
    for i, tr in enumerate(added_lines):
        steps.append({"id": f"r4t{i}", "action": "pcb.line.create", "payload": {"startX": tr["startX"], "startY": tr["startY"], "endX": tr["endX"], "endY": tr["endY"], "layer": tr["layer"], "lineWidth": tr["lineWidth"], "net": tr["net"]}})

    with open(os.path.join(OUT_DIR, "repair4_apply.json"), "w", encoding="utf-8") as f:
        json.dump({"version": 1, "meta": {"name": "repair4_apply", "doc": PCB_DOC}, "defaults": {"timeoutSec": 30, "retry": 1}, "steps": steps}, f, indent=2)
    print(f"Wrote repair4_delete.json and repair4_apply.json ({len(steps)} steps)")


if __name__ == "__main__":
    main()
