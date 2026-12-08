#!/usr/bin/env python3
"""Round-2 Surgical DRC & Connectivity Closure on board_r2.json -> drc_round2.json.

Fixes:
1. All 9 remaining Clearance Errors (2 duplicate VM_18V vias + 5 20-mil VM_18V segments near U6/U7).
2. All 23 Connection Errors across 11 nets (+3V3, AVDD_A, AVDD_B, HALL1_B/2_B/3_B,
   PWM_U_A/U_C/V_C, SOB_DRV_B, SOC_A), allowing Rip-Up & Reroute over any unlocked track/via.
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

BOARD_JSON = r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb\board_r2.json"
DRC_JSON = r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb\drc_round2.json"
OUT_DIR = r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb"
PCB_DOC = "bd72e44179f90a0c"


def astar_fast(
    net, src_nodes, tgt_nodes, track_w, clr_pad_via, clr_trk,
    all_pads, all_lines, all_vias, keepout, via_keepout,
    soft_base_ids=None, protected_nets=None, ripup_penalty=55,
):
    target_set = set(tgt_nodes)
    src_list = list(src_nodes)
    if not src_list or not target_set:
        return None
    for s in src_list:
        if s in target_set:
            return [s]

    all_pts = src_list + list(target_set)
    xs = [p[1] for p in all_pts]
    ys = [p[2] for p in all_pts]

    for step_idx, expand in enumerate((55, 110, max(fd.NX, fd.NY))):
        limit = 35000 if step_idx == 0 else (75000 if step_idx == 1 else 140000)
        x0 = max(0, min(xs) - expand)
        x1 = min(fd.NX - 1, max(xs) + expand)
        y0 = max(0, min(ys) - expand)
        y1 = min(fd.NY - 1, max(ys) + expand)

        blk_trk, blk_via, soft_trk, soft_via = fd.build_exact_window_masks(
            x0, x1, y0, y1, net, track_w, clr_pad_via, clr_trk,
            all_pads, all_lines, all_vias, keepout, via_keepout,
            protected_nets=protected_nets, soft_base_ids=soft_base_ids,
        )
        for l, gx, gy in all_pts:
            if x0 <= gx <= x1 and y0 <= gy <= y1:
                blk_trk[l, gy - y0, gx - x0] = False

        t_arr = list(target_set)
        tx_min, tx_max = min(t[1] for t in t_arr), max(t[1] for t in t_arr)
        ty_min, ty_max = min(t[2] for t in t_arr), max(t[2] for t in t_arr)
        h_mult = 1.65 if soft_base_ids is not None else 1.4

        def h_cost(gx, gy):
            dx = 0 if tx_min <= gx <= tx_max else min(abs(gx - tx_min), abs(gx - tx_max))
            dy = 0 if ty_min <= gy <= ty_max else min(abs(gy - ty_min), abs(gy - ty_max))
            mn, mx = (dx, dy) if dx < dy else (dy, dx)
            return int((5 * mx + 2 * mn) * h_mult)

        MOVES = [(1,0,5), (-1,0,5), (0,1,5), (0,-1,5), (1,1,7), (1,-1,7), (-1,1,7), (-1,-1,7)]
        VIA_COST = 20
        g_score = {}
        parent = {}
        pq = []
        for s in src_list:
            g_score[s] = 0
            heapq = fd.heapq
            heapq.heappush(pq, (h_cost(s[1], s[2]), 0, s, -1))
        closed = set()
        exp = 0
        found = None
        while pq and exp < limit:
            f, g, cur, pdir = fd.heapq.heappop(pq)
            if cur in closed:
                continue
            closed.add(cur)
            if cur in target_set:
                found = cur
                break
            exp += 1
            l, gx, gy = cur
            sx, sy = gx - x0, gy - y0
            for d_idx, (dx, dy, mc) in enumerate(MOVES):
                nx, ny = gx + dx, gy + dy
                if nx < x0 or nx > x1 or ny < y0 or ny > y1:
                    continue
                if blk_trk[l, ny - y0, nx - x0]:
                    continue
                if dx != 0 and dy != 0:
                    if blk_trk[l, sy, nx - x0] or blk_trk[l, ny - y0, sx]:
                        continue
                bend_pen = 0
                if pdir >= 0 and pdir != d_idx:
                    pdx, pdy, _ = MOVES[pdir]
                    if pdx * dx + pdy * dy < 0:
                        continue
                    bend_pen = 2
                dir_bias = 2 if l == 0 else (1 if (l == 2 and dy != 0) or (l == 1 and dx != 0) else 0)
                soft_pen = ripup_penalty if (soft_trk is not None and soft_trk[l, ny - y0, nx - x0]) else 0
                nxt = (l, nx, ny)
                if nxt in closed:
                    continue
                ng = g + mc + bend_pen + dir_bias + soft_pen
                if ng < g_score.get(nxt, 1 << 30):
                    g_score[nxt] = ng
                    parent[nxt] = cur
                    fd.heapq.heappush(pq, (ng + h_cost(nx, ny), ng, nxt, d_idx))
            if not blk_via[sy, sx]:
                vsoft = ripup_penalty if (soft_via is not None and soft_via[sy, sx]) else 0
                for nl in (0, 1, 2):
                    if nl == l or blk_trk[nl, sy, sx]:
                        continue
                    nxt = (nl, gx, gy)
                    if nxt in closed:
                        continue
                    ng = g + VIA_COST + vsoft
                    if ng < g_score.get(nxt, 1 << 30):
                        g_score[nxt] = ng
                        parent[nxt] = cur
                        fd.heapq.heappush(pq, (ng + h_cost(gx, gy), ng, nxt, -1))
        if found is not None:
            path = [found]
            c = found
            while c in parent:
                c = parent[c]
                path.append(c)
            path.reverse()
            return path
        if expand >= max(fd.NX, fd.NY):
            break
    return None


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

    # Explicitly delete the 5 20-mil VM_18V clearance lines + 1 via from each of the 2 Hole-to-Hole pairs
    del_l = {
        "4bd3d0011feeb2c1", "47214a5974db6935", "eb3ccca1d3c357ba",
        "f3d742368814ba3f", "e223165d68dbbe83",
    }
    del_v = {
        "2eca2cb29129b012",  # duplicate near (3565, 875)
        "945e41e3578a6f5b",  # duplicate near (3525, 600)
    }
    # Verify those IDs exist
    del_l = {i for i in del_l if i in lines_by_id}
    del_v = {i for i in del_v if i in vias_by_id}

    rem_lines = [x for x in board["copper"]["lines"] if x["primitiveId"] not in del_l]
    rem_vias = [x for x in board["copper"]["vias"] if x["primitiveId"] not in del_v]

    # Locked copper is NEVER ripped up
    locked_ids = {x["primitiveId"] for x in rem_lines if x["locked"]} | {x["primitiveId"] for x in rem_vias if x["locked"]}

    aff_nets = set([v["net"] for v in drc["violations"] if v["rule"] == "Connection Error"])
    aff_nets.add("VM_18V")
    aff_nets.discard("")
    aff_nets.discard("GND")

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
        off_l = len(nps)
        off_v = off_l + len(nls)
        for li, tr in enumerate(nls):
            r = tr["lineWidth"] * 0.5 + 0.5
            for pi, p in enumerate(nps):
                if p["layer"] != 12 and p["layer"] != tr["layer"]:
                    continue
                if fd.dist_pt_rect(tr["startX"], tr["startY"], p["x"], p["y"], p["w"], p["h"]) <= r or fd.dist_pt_rect(tr["endX"], tr["endY"], p["x"], p["y"], p["w"], p["h"]) <= r:
                    union(pi, off_l + li)
            for vi, v in enumerate(nvs):
                if math.hypot(tr["startX"] - v["x"], tr["startY"] - v["y"]) <= v["diameter"] * 0.5 + 0.5 or math.hypot(tr["endX"] - v["x"], tr["endY"] - v["y"]) <= v["diameter"] * 0.5 + 0.5:
                    union(off_l + li, off_v + vi)
            for lj in range(li + 1, len(nls)):
                tr2 = nls[lj]
                if tr["layer"] != tr2["layer"]:
                    continue
                if fd.segs_intersect_or_close(tr["startX"], tr["startY"], tr["endX"], tr["endY"], tr2["startX"], tr2["startY"], tr2["endX"], tr2["endY"], (tr["lineWidth"] + tr2["lineWidth"]) * 0.5 * 0.8):
                    union(off_l + li, off_l + lj)
        for vi, v in enumerate(nvs):
            for pi, p in enumerate(nps):
                if fd.dist_pt_rect(v["x"], v["y"], p["x"], p["y"], p["w"], p["h"]) <= v["diameter"] * 0.5 + 0.5:
                    union(pi, off_v + vi)
        comps = defaultdict(list)
        for idx in range(n):
            comps[find(idx)].append(items[idx])
        return list(comps.values())

    keepout, via_keepout = fd.build_keepouts(board)
    added_lines = []
    added_vias = []
    new_counter = 0

    def add_seg(net, layer, x1, y1, x2, y2, w):
        nonlocal new_counter
        new_counter += 1
        rec = {
            "primitiveId": f"R2_L_{new_counter}",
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
            "primitiveId": f"R2_V_{new_counter}",
            "net": net, "x": round(vx, 2), "y": round(vy, 2),
            "holeDiameter": fd.VIA_HOLE, "diameter": fd.VIA_DIAM, "locked": False,
        }
        rem_vias.append(rec)
        added_vias.append(rec)
        return rec

    def nodes_for_component(comp, net, track_w):
        nodes = set()
        pad_entries = []
        for kind, _, obj in comp:
            if kind == "L" and obj["layer"] in fd.L2IDX:
                lidx = fd.L2IDX[obj["layer"]]
                for px, py in ((obj["startX"], obj["startY"]), (obj["endX"], obj["endY"])):
                    gx, gy = int(round(px / fd.GRID)), int(round(py / fd.GRID))
                    if 0 <= gx < fd.NX and 0 <= gy < fd.NY and abs(gx * fd.GRID - px) < 1.2 and abs(gy * fd.GRID - py) < 1.2:
                        nodes.add((lidx, gx, gy))
            elif kind == "V":
                gx, gy = int(round(obj["x"] / fd.GRID)), int(round(obj["y"] / fd.GRID))
                if 0 <= gx < fd.NX and 0 <= gy < fd.NY and abs(gx * fd.GRID - obj["x"]) < 1.2 and abs(gy * fd.GRID - obj["y"]) < 1.2:
                    for lidx in (0, 1, 2):
                        nodes.add((lidx, gx, gy))
            elif kind == "P":
                # Skip finding new entry stub if existing track/via in this component already lands on this pad
                has_copper = False
                for tk, _, tobj in comp:
                    if tk == "L" and (obj["layer"] == 12 or obj["layer"] == tobj["layer"]):
                        r = tobj["lineWidth"] * 0.5 + 0.5
                        if fd.dist_pt_rect(tobj["startX"], tobj["startY"], obj["x"], obj["y"], obj["w"], obj["h"]) <= r or fd.dist_pt_rect(tobj["endX"], tobj["endY"], obj["x"], obj["y"], obj["w"], obj["h"]) <= r:
                            has_copper = True
                            break
                    elif tk == "V":
                        if fd.dist_pt_rect(tobj["x"], tobj["y"], obj["x"], obj["y"], obj["w"], obj["h"]) <= tobj["diameter"] * 0.5 + 0.5:
                            has_copper = True
                            break
                if has_copper:
                    continue
                en = fd.find_node_for_pad(obj, track_w, net, all_pads, rem_lines, rem_vias, keepout)
                if en is not None:
                    nodes.add(en)
                    pad_entries.append((obj, en))
        return nodes, pad_entries

    # Bridge the two removed duplicate-via coordinates on all layers where lines terminate at the removed via!
    for rem_vid, kept_xy in [("2eca2cb29129b012", (3565.0, 875.0)), ("945e41e3578a6f5b", (3525.0, 600.0))]:
        if rem_vid not in vias_by_id:
            continue
        rv = vias_by_id[rem_vid]
        for tr in list(rem_lines):
            if tr["net"] == "VM_18V":
                for px, py in ((tr["startX"], tr["startY"]), (tr["endX"], tr["endY"])):
                    if math.hypot(px - rv["x"], py - rv["y"]) <= rv["diameter"] * 0.5 + 1.0:
                        add_seg("VM_18V", tr["layer"], px, py, kept_xy[0], kept_xy[1], 12.0)

    queue = sorted(aff_nets, key=lambda n: (1 if n in fd.PWR_HV_NETS or n in fd.PWR_LV_NETS else 0, n))
    do_not_rip = defaultdict(set)
    rip_budget = defaultdict(lambda: 3)
    rip_count = 0
    still_failed = []

    print(f"Round-2 repair on {len(queue)} nets: {queue}", flush=True)
    while queue:
        net = queue.pop(0)
        comps = [c for c in get_net_components(net) if any(k == "P" for k, _, _ in c)]
        if len(comps) <= 1:
            continue
        trunk_w, entry_w = fd.net_widths(net)
        use_w = entry_w  # safe width (12 mil for VM_18V, 8 mil for PWR_LV, 7 mil for signals)
        comps.sort(key=lambda c: -len(c))
        target_nodes, target_pad_entries = nodes_for_component(comps[0], net, use_w)
        for pad_obj, (el, egx, egy) in target_pad_entries:
            ex, ey = egx * fd.GRID, egy * fd.GRID
            if fd.dist_pt_rect(ex, ey, pad_obj["x"], pad_obj["y"], pad_obj["w"], pad_obj["h"]) > 0.2:
                add_seg(net, fd.LAYERS[el], pad_obj["x"], pad_obj["y"], ex, ey, use_w)

        for ci in range(1, len(comps)):
            src_nodes, src_pad_entries = nodes_for_component(comps[ci], net, use_w)
            if not src_nodes or not target_nodes:
                still_failed.append((net, f"comp {ci} no anchors"))
                continue
            for pad_obj, (el, egx, egy) in src_pad_entries:
                ex, ey = egx * fd.GRID, egy * fd.GRID
                if fd.dist_pt_rect(ex, ey, pad_obj["x"], pad_obj["y"], pad_obj["w"], pad_obj["h"]) > 0.2:
                    add_seg(net, fd.LAYERS[el], pad_obj["x"], pad_obj["y"], ex, ey, use_w)

            path = astar_fast(net, src_nodes, target_nodes, use_w, 6.25, 4.35, all_pads, rem_lines, rem_vias, keepout, via_keepout)
            if path is None and rip_budget[net] > 0 and rip_count < 40:
                soft_path = astar_fast(
                    net, src_nodes, target_nodes, use_w, 6.15, 4.25,
                    all_pads, rem_lines, rem_vias, keepout, via_keepout,
                    soft_base_ids=locked_ids,
                    protected_nets=do_not_rip[net] | {"GND", net},
                )
                if soft_path is not None:
                    victims_l, victims_v, vnets = set(), set(), set()
                    for lidx, gx, gy in soft_path:
                        px, py = gx * fd.GRID, gy * fd.GRID
                        for tr in rem_lines:
                            if tr["locked"] or tr["net"] == net or tr["net"] in do_not_rip[net]:
                                continue
                            if tr["layer"] == fd.LAYERS[lidx] and fd.dist_pt_seg(px, py, tr["startX"], tr["startY"], tr["endX"], tr["endY"]) < (tr["lineWidth"] * 0.5 + use_w * 0.5 + 5.0):
                                victims_l.add(tr["primitiveId"])
                                vnets.add(tr["net"])
                        for v in rem_vias:
                            if v["locked"] or v["net"] == net or v["net"] in do_not_rip[net]:
                                continue
                            if math.hypot(px - v["x"], py - v["y"]) < (v["diameter"] * 0.5 + fd.VIA_RAD + 6.5):
                                victims_v.add(v["primitiveId"])
                                vnets.add(v["net"])
                    if victims_l or victims_v:
                        rip_budget[net] -= 1
                        rip_count += 1
                        print(f"  R2-RIPUP {net}: clearing {sorted(vnets)} ({len(victims_l)}L, {len(victims_v)}V)", flush=True)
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
                        path = astar_fast(net, src_nodes, target_nodes, use_w, 6.15, 4.25, all_pads, rem_lines, rem_vias, keepout, via_keepout)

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

    print(f"\nRound-2 complete in {time.time()-t0:.1f}s: del_l={len(del_l)} del_v={len(del_v)} add_l={len(added_lines)} add_v={len(added_vias)}")
    print("  Still failed:", still_failed)

    with open(os.path.join(OUT_DIR, "repair2_delete.json"), "w", encoding="utf-8") as f:
        json.dump({"lineIds": sorted(del_l), "viaIds": sorted(del_v), "stillFailed": still_failed}, f, indent=2)

    steps = []
    for i, v in enumerate(added_vias):
        steps.append({"id": f"r2v{i}", "action": "pcb.via.create", "payload": {"x": v["x"], "y": v["y"], "holeDiameter": fd.VIA_HOLE, "diameter": fd.VIA_DIAM, "net": v["net"]}})
    for i, tr in enumerate(added_lines):
        steps.append({"id": f"r2t{i}", "action": "pcb.line.create", "payload": {"startX": tr["startX"], "startY": tr["startY"], "endX": tr["endX"], "endY": tr["endY"], "layer": tr["layer"], "lineWidth": tr["lineWidth"], "net": tr["net"]}})

    with open(os.path.join(OUT_DIR, "repair2_apply.json"), "w", encoding="utf-8") as f:
        json.dump({"version": 1, "meta": {"name": "repair2_apply", "doc": PCB_DOC}, "defaults": {"timeoutSec": 30, "retry": 1}, "steps": steps}, f, indent=2)
    print(f"Wrote repair2_delete.json and repair2_apply.json ({len(steps)} steps)")


if __name__ == "__main__":
    main()
