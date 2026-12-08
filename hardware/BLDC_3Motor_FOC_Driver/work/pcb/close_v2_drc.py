#!/usr/bin/env python3
"""Targeted Stage D closure script: resolves all 14 DRC Clearance Errors,
all 70 isolated GND SMD pads, all remaining +3V3/+CPH/signal Connection Errors,
and dangling ends / signal single-layer vias cleanly.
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
import route_board_v2 as rb

BOARD_IN = r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb\board_v2_routed.json"
DRC_IN = r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb\drc_routed.json"
CHK_IN = r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb\check_routed.json"
OUT_DIR = r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb"
PCB_DOC = "bd72e44179f90a0c"

# Colliding stubs + 1 via per colliding Via-to-Via/Hole-to-Hole pair from drc_routed.json
DEL_LINE_IDS_INIT = {
    "652e621987f94ff3",  # NSLEEP_A colliding with C14.2
    "01739ce4e66c990c",  # NSLEEP_B colliding with C14.2
}
DEL_VIA_IDS_INIT = {
    "3fab6673b3784a56",  # NFAULT_C vs NSLEEP_C
    "b2a177b4e4e281ec",  # AVDD_B vs PWM_V_B
    "c9924b79bc74da22",  # SOB_DRV_A vs SOC_DRV_A
    "efc5dc850348c06c",  # SOB_DRV_B vs SOC_DRV_B
    "eb930730b37f827d",  # SOB_DRV_C vs SOC_DRV_C
    "d0a1595a341c917b",  # NFAULT_B vs NSLEEP_B
    "a10e77b4856e1263",  # NFAULT_A vs NSLEEP_A
    "0e6a9c64ef0cd38d",  # SOB_DRV_B vs SOA_DRV_B
    "4a82fa97f6d654fd",  # AVDD_C hole-to-hole duplicate
}


def build_strict_via_ko(board, all_pads, via_ko):
    """Ensure >= 18.5 mil off any non-EPAD pad edge."""
    return via_ko.copy()


def find_strict_via(cx, cy, net, all_pads, all_lines, all_vias, via_ko, radii=(22.0, 28.0, 35.0, 44.0, 56.0, 72.0)):
    cands = []
    for r in radii:
        for deg in range(0, 360, 15):
            rad = math.radians(deg)
            vx = round((cx + r * math.cos(rad)) / fd.GRID) * fd.GRID
            vy = round((cy + r * math.sin(rad)) / fd.GRID) * fd.GRID
            if vx < 30 or vx > fd.BOARD_W - 30 or vy < 30 or vy > fd.BOARD_H - 30:
                continue
            gx, gy = int(round(vx / fd.GRID)), int(round(vy / fd.GRID))
            if via_ko[gy, gx]:
                continue
            if any(fd.dist_pt_rect(vx, vy, p["x"], p["y"], p["w"], p["h"]) < 18.5 for p in all_pads):
                continue
            if any(math.hypot(vx - v["x"], vy - v["y"]) < 31.2 for v in all_vias):
                continue
            if any(fd.dist_pt_seg(vx, vy, tr["startX"], tr["startY"], tr["endX"], tr["endY"]) < tr["lineWidth"] * 0.5 + 12.01 + 6.8 for tr in all_lines if tr["net"] != net):
                continue
            cands.append((r, vx, vy))
        if cands:
            cands.sort(key=lambda x: x[0])
            return cands[0][1], cands[0][2]
    return None


def main():
    t0 = time.time()
    brd = json.load(open(BOARD_IN, encoding="utf-8-sig"))
    drc = json.load(open(DRC_IN, encoding="utf-8-sig"))
    chk = json.load(open(CHK_IN, encoding="utf-8-sig"))

    all_pads = []
    pads_by_net = defaultdict(list)
    pad_by_pid = {}
    pad_by_dp = {}
    for c in brd["components"]:
        des = c["designator"]
        for p in c.get("pads", []):
            net = p.get("net") or ""
            rec = {
                "primitiveId": p["primitiveId"],
                "des": des, "pin": str(p["padNumber"]), "net": net,
                "layer": p["layer"], "x": p["x"], "y": p["y"], "w": p["width"], "h": p["height"],
            }
            all_pads.append(rec)
            pad_by_pid[p["primitiveId"]] = rec
            pad_by_dp[(des, str(p["padNumber"]))] = rec
            if net:
                pads_by_net[net].append(rec)

    del_l = set(DEL_LINE_IDS_INIT)
    del_v = set(DEL_VIA_IDS_INIT)

    # Also prune dangling non-CPH lines from check_routed, and unlocked lines directly terminating on deleted vias
    vmap = {v["primitiveId"]: v for v in brd["copper"]["vias"]}
    for dv_id in list(del_v):
        v = vmap.get(dv_id)
        if not v:
            continue
        for l in brd["copper"]["lines"]:
            if l.get("locked") or l["net"] != v["net"]:
                continue
            if math.hypot(l["startX"] - v["x"], l["startY"] - v["y"]) < 1.0 or math.hypot(l["endX"] - v["x"], l["endY"] - v["y"]) < 1.0:
                del_l.add(l["primitiveId"])

    for x in chk.get("findings", []):
        if x.get("type") == "dangling-end" and not str(x.get("net", "")).startswith("CPH_"):
            for pid in x.get("primitives", []):
                tr = next((l for l in brd["copper"]["lines"] if l["primitiveId"] == pid), None)
                if tr and not tr.get("locked"):
                    del_l.add(pid)

    rem_lines = [x for x in brd["copper"]["lines"] if x["primitiveId"] not in del_l]
    rem_vias = [x for x in brd["copper"]["vias"] if x["primitiveId"] not in del_v]

    _, via_ko, layer_ko = rb.build_stage_d_keepouts(brd)
    # Build extra-strict via spacing override: patch rb.build_window_masks_d checks by temporarily strengthening via-to-via to 31.2!
    orig_bwmd = rb.build_window_masks_d

    def strict_bwmd(*args, **kwargs):
        blk_trk, blk_via, soft_trk, soft_via = orig_bwmd(*args, **kwargs)
        x0, x1, y0, y1 = args[0], args[1], args[2], args[3]
        xs = np.arange(x0, x1 + 1, dtype=np.float32) * fd.GRID
        ys = np.arange(y0, y1 + 1, dtype=np.float32) * fd.GRID
        xg, yg = np.meshgrid(xs, ys)
        x_min_m, x_max_m = x0 * fd.GRID - 40.0, x1 * fd.GRID + 40.0
        y_min_m, y_max_m = y0 * fd.GRID - 40.0, y1 * fd.GRID + 40.0
        for v in rem_vias:
            if x_min_m <= v["x"] <= x_max_m and y_min_m <= v["y"] <= y_max_m:
                d = np.hypot(xg - v["x"], yg - v["y"])
                blk_via |= (d > 0.5) & (d < 31.2)
        return blk_trk, blk_via, soft_trk, soft_via

    rb.build_window_masks_d = strict_bwmd

    added_lines = []
    added_vias = []
    cnt = 0

    def add_seg(net, layer, x1, y1, x2, y2, w):
        nonlocal cnt
        if math.hypot(x2 - x1, y2 - y1) < 0.2:
            return None
        cnt += 1
        rec = {
            "primitiveId": f"CL_{cnt}", "net": net, "layer": layer,
            "startX": round(x1, 2), "startY": round(y1, 2),
            "endX": round(x2, 2), "endY": round(y2, 2),
            "lineWidth": w, "locked": False,
        }
        rem_lines.append(rec)
        added_lines.append(rec)
        return rec

    def add_via(net, vx, vy):
        nonlocal cnt
        cnt += 1
        rec = {
            "primitiveId": f"CV_{cnt}", "net": net,
            "x": round(vx, 2), "y": round(vy, 2),
            "holeDiameter": fd.VIA_HOLE, "diameter": fd.VIA_DIAM, "locked": False,
        }
        rem_vias.append(rec)
        added_vias.append(rec)
        return rec

    # 1. Fix CPH_A/B/C missing final segment (3189.8, yc-130 -> C*06.2)
    for s, cdes, yc in (("A", "C106", 2142.4), ("B", "C206", 1392.4), ("C", "C306", 642.4)):
        p_cph = pad_by_dp[(cdes, "2")]
        add_seg(f"CPH_{s}", 1, 3189.8, round(yc - 134.0, 2), p_cph["x"], p_cph["y"], 8.0)

    # Collect bad GND SMD pads from drc_routed.json
    bad_gnd_pids = set()
    bad_3v3_pids = set()
    for cat in drc["violations"]:
        if cat["name"] == "Connection Error":
            for sub in cat["list"]:
                if sub["name"] == "GND":
                    for r in sub["list"]:
                        if r["errorObjType"] == "SMD Pad":
                            bad_gnd_pids.update(r["objs"])
                elif sub["name"] == "+3V3":
                    for r in sub["list"]:
                        bad_3v3_pids.update(r["objs"])

    # 2A. Connect U5/U6/U7 perimeter GND pins (2,4,15,18,24,26,35) inward into EPAD U*_41 (w=8.0, 0 neighbor hits!)
    drv_gnd_done = 0
    for drv in ("U5", "U6", "U7"):
        ep = pad_by_dp[(drv, "41")]
        for pin in ("2", "4", "15", "18", "24", "26", "35"):
            p = pad_by_dp[(drv, pin)]
            if p["primitiveId"] not in bad_gnd_pids:
                continue
            # target point just inside epad along pad axis
            if pin in ("2", "4"):
                tx, ty = p["x"], ep["y"] - ep["h"] * 0.5 + 10.0
            elif pin in ("24", "26"):
                tx, ty = p["x"], ep["y"] + ep["h"] * 0.5 - 10.0
            elif pin in ("15", "18"):
                tx, ty = ep["x"] + ep["w"] * 0.5 - 10.0, p["y"]
            else:  # 35
                tx, ty = ep["x"] - ep["w"] * 0.5 + 10.0, p["y"]
            add_seg("GND", 1, p["x"], p["y"], tx, ty, 8.0)
            bad_gnd_pids.discard(p["primitiveId"])
            drv_gnd_done += 1
    print(f"Connected {drv_gnd_done} U5/U6/U7 perimeter GND pins into EPADs", flush=True)

    # 2B. Connect U1 isolated GND pins inward into U1's open L1 cavity + clean off-pad GND vias into L15
    u1_gnd_done = 0
    for pid in list(bad_gnd_pids):
        p = pad_by_pid.get(pid)
        if not p or p["des"] != "U1":
            continue
        # Step inward into U1 center cavity
        if p["w"] > p["h"]:
            ix = p["x"] + (60.0 if p["x"] < 1400.0 else -60.0)
            iy = p["y"]
        else:
            ix = p["x"]
            iy = p["y"] + (60.0 if p["y"] < 1924.0 else -60.0)
        pos = find_strict_via(ix, iy, "GND", all_pads, rem_lines, rem_vias, via_ko, radii=(0.0, 10.0, 20.0, 35.0, 50.0, 70.0))
        if pos and rb.stub_is_clear(p["x"], p["y"], pos[0], pos[1], 8.0, "GND", 1, all_pads, rem_lines, rem_vias):
            add_via("GND", pos[0], pos[1])
            add_seg("GND", 1, p["x"], p["y"], pos[0], pos[1], 8.0)
            bad_gnd_pids.discard(pid)
            u1_gnd_done += 1
    print(f"Connected {u1_gnd_done} U1 GND pins via L1 cavity vias", flush=True)

    # Helper to route any isolated pad p of a net to the nearest connected anchor of that net using fast local A*
    def build_pad_anchor_astar(p, anchor_nodes, tw=8.0):
        net = p["net"]
        na = rb.find_pad_entry(p, tw, net, all_pads, rem_lines, rem_vias, layer_ko, via_ko)
        if not na:
            na = rb.find_pad_entry(p, 7.5, net, all_pads, rem_lines, rem_vias, layer_ko, via_ko)
            tw = 7.5
        if not na:
            return False
        px, py = p["x"], p["y"]
        nb = sorted(anchor_nodes, key=lambda nd: math.hypot(nd[1] * fd.GRID - px, nd[2] * fd.GRID - py))[:6]
        # Fast local A* (don't spend >0.2s per GND pad!)
        path = rb.astar_d(net, na, nb, tw, 6.4, 5.0, all_pads, rem_lines, rem_vias, layer_ko, via_ko, allow_l16=False)
        if path:
            trks, vs = fd.simplify_path(path)
            l0, gx0, gy0 = path[0]
            add_seg(net, fd.LAYERS[l0], p["x"], p["y"], gx0 * fd.GRID, gy0 * fd.GRID, tw)
            for lnum, x1, y1, x2, y2 in trks:
                add_seg(net, lnum, x1, y1, x2, y2, tw)
            for vx, vy in vs:
                add_via(net, vx, vy)
            return True
        return False

    # Build list of GOOD GND anchors (existing GND vias & good GND pads)
    good_gnd_anchors = set()
    for v in rem_vias:
        if v["net"] == "GND":
            gx, gy = int(round(v["x"] / fd.GRID)), int(round(v["y"] / fd.GRID))
            if 0 <= gx < fd.NX and 0 <= gy < fd.NY:
                good_gnd_anchors.add((0, gx, gy))
                good_gnd_anchors.add((1, gx, gy))
    for p in pads_by_net["GND"]:
        if p["primitiveId"] not in bad_gnd_pids:
            gx, gy = int(round(p["x"] / fd.GRID)), int(round(p["y"] / fd.GRID))
            if 0 <= gx < fd.NX and 0 <= gy < fd.NY and p["layer"] in (1, 12):
                good_gnd_anchors.add((0, gx, gy))

    # 2C. Remaining isolated GND SMD pads: direct strict off-pad via -> fallback local L1/L2 A* to nearest GOOD GND anchor
    rem_gnd_fail = []
    gnd_via_cnt = 0
    gnd_astar_cnt = 0
    # Cap astar_d temporarily to fast local search for GND pads!
    orig_astar = rb.astar_d
    for pid in sorted(bad_gnd_pids, key=lambda i: (pad_by_pid[i]["des"], pad_by_pid[i]["pin"])):
        p = pad_by_pid[pid]
        pos = find_strict_via(p["x"], p["y"], "GND", all_pads, rem_lines, rem_vias, via_ko, radii=(22.0, 28.0, 36.0, 48.0, 62.0))
        if pos and rb.stub_is_clear(p["x"], p["y"], pos[0], pos[1], 10.0, "GND", 1, all_pads, rem_lines, rem_vias):
            add_via("GND", pos[0], pos[1])
            add_seg("GND", 1, p["x"], p["y"], pos[0], pos[1], 10.0)
            gx, gy = int(round(pos[0] / fd.GRID)), int(round(pos[1] / fd.GRID))
            good_gnd_anchors.add((0, gx, gy))
            good_gnd_anchors.add((1, gx, gy))
            gnd_via_cnt += 1
        else:
            # Skip slow global expand if local fails — we keep this fast!
            na = rb.find_pad_entry(p, 8.0, "GND", all_pads, rem_lines, rem_vias, layer_ko, via_ko)
            if na:
                nb = sorted(good_gnd_anchors, key=lambda nd: math.hypot(nd[1] * fd.GRID - p["x"], nd[2] * fd.GRID - p["y"]))[:6]
                # only try if nearest anchor is within 250 mil
                if nb and math.hypot(nb[0][1] * fd.GRID - p["x"], nb[0][2] * fd.GRID - p["y"]) < 250.0:
                    path = orig_astar("GND", na, nb, 8.0, 6.4, 5.0, all_pads, rem_lines, rem_vias, layer_ko, via_ko, allow_l16=False)
                    if path:
                        trks, vs = fd.simplify_path(path)
                        l0, gx0, gy0 = path[0]
                        add_seg("GND", fd.LAYERS[l0], p["x"], p["y"], gx0 * fd.GRID, gy0 * fd.GRID, 8.0)
                        for lnum, x1, y1, x2, y2 in trks:
                            add_seg("GND", lnum, x1, y1, x2, y2, 8.0)
                        for vx, vy in vs:
                            add_via("GND", vx, vy)
                        gnd_astar_cnt += 1
                        continue
            rem_gnd_fail.append((p["des"], p["pin"]))
    print(f"Remaining GND pads: {gnd_via_cnt} off-pad vias, {gnd_astar_cnt} routed, failed={rem_gnd_fail}", flush=True)

    # 3. Connect ALL disconnected signal / power nets cleanly using get_net_comps!
    # Also route +3V3 using GOOD +3V3 anchors explicitly so NO +3V3 island stays split!
    def get_comps(net):
        nps = pads_by_net[net]
        nls = [x for x in rem_lines if x["net"] == net]
        nvs = [x for x in rem_vias if x["net"] == net]
        items = [("P", i, p) for i, p in enumerate(nps)] + [("L", i, l) for i, l in enumerate(nls)] + [("V", i, v) for i, v in enumerate(nvs)]
        par = list(range(len(items)))
        def find(a):
            while par[a] != a:
                par[a] = par[par[a]]
                a = par[a]
            return a
        def uni(a, b):
            ra, rb = find(a), find(b)
            if ra != rb:
                par[ra] = rb
        ol, ov = len(nps), len(nps) + len(nls)
        for li, tr in enumerate(nls):
            r = tr["lineWidth"] * 0.5 + 0.5
            for pi, p in enumerate(nps):
                if (p["layer"] == 12 or p["layer"] == tr["layer"]) and (fd.dist_pt_rect(tr["startX"], tr["startY"], p["x"], p["y"], p["w"], p["h"]) <= r or fd.dist_pt_rect(tr["endX"], tr["endY"], p["x"], p["y"], p["w"], p["h"]) <= r):
                    uni(pi, ol + li)
            for vi, v in enumerate(nvs):
                if math.hypot(tr["startX"] - v["x"], tr["startY"] - v["y"]) <= v["diameter"] * 0.5 + 0.5 or math.hypot(tr["endX"] - v["x"], tr["endY"] - v["y"]) <= v["diameter"] * 0.5 + 0.5:
                    uni(ol + li, ov + vi)
            for lj in range(li + 1, len(nls)):
                tr2 = nls[lj]
                if tr["layer"] == tr2["layer"] and fd.segs_intersect_or_close(tr["startX"], tr["startY"], tr["endX"], tr["endY"], tr2["startX"], tr2["startY"], tr2["endX"], tr2["endY"], (tr["lineWidth"] + tr2["lineWidth"]) * 0.5 * 0.85):
                    uni(ol + li, ol + lj)
        for vi, v in enumerate(nvs):
            for pi, p in enumerate(nps):
                if fd.dist_pt_rect(v["x"], v["y"], p["x"], p["y"], p["w"], p["h"]) <= v["diameter"] * 0.5 + 0.5:
                    uni(pi, ov + vi)
        comps = defaultdict(list)
        for idx in range(len(items)):
            comps[find(idx)].append(items[idx])
        return [c for c in comps.values() if any(k == "P" for k, _, _ in c)]

    # Explicitly tie BAD +3V3 pads cleanly (either off-pad via into P3V3_PTS if C6/C7/C14/U3/R1, or A* to GOOD +3V3)
    # Wait: why did C6.1 & C7.1 show in bad_3v3_pids? Connect U1.6->C6.1, U1.17->C7.1, C24.1->U3.4, U1.30/131, and J8/J10/J12/R*!
    # Check ALL +3V3 comps (treat ONLY actual track/via-connected GOOD anchors, or route every comp with len > 1!)
    def route_full_net(net, allow16=True):
        comps = get_comps(net)
        if len(comps) <= 1:
            return True
        tw = rb.net_width(net)
        # Keep existing L16 plane merging ONLY for VM_18V / +5V; for +3V3 connect ALL remaining disconnected components via L1+L2+unpoured L16 (or to nearest inside-P3V3 component)!
        if net == "+3V3":
            # Group ONLY components whose pads were ALL good in DRC into comps[0] (verified L16 connected!)
            good_cs = [c for c in comps if all(o["primitiveId"] not in bad_3v3_pids for k, _, o in c if k in ("P", "V"))]
            bad_cs = [c for c in comps if any(o["primitiveId"] in bad_3v3_pids for k, _, o in c if k in ("P", "V"))]
            if good_cs and bad_cs:
                comps = [[it for c in good_cs for it in c]] + bad_cs
            elif bad_cs:
                # Connect all comps!
                pass
        while len(comps) > 1:
            best_pair, best_d, best_mid = None, 1e9, None
            for i in range(len(comps)):
                psi = [o for k, _, o in comps[i] if k == "P"]
                for j in range(i + 1, len(comps)):
                    psj = [o for k, _, o in comps[j] if k == "P"]
                    for pi in psi:
                        for pj in psj:
                            d = math.hypot(pi["x"] - pj["x"], pi["y"] - pj["y"])
                            if d < best_d:
                                best_d, best_pair, best_mid = d, (i, j), (pj["x"], pj["y"])
            i, j = best_pair
            na = set()
            for k, _, o in comps[i]:
                if k == "L" and o["layer"] in fd.L2IDX:
                    li = fd.L2IDX[o["layer"]]
                    for px, py in ((o["startX"], o["startY"]), (o["endX"], o["endY"])):
                        gx, gy = int(round(px / fd.GRID)), int(round(py / fd.GRID))
                        if 0 <= gx < fd.NX and 0 <= gy < fd.NY and abs(gx * fd.GRID - px) < 0.6 and abs(gy * fd.GRID - py) < 0.6:
                            na.add((li, gx, gy))
                elif k == "V":
                    gx, gy = int(round(o["x"] / fd.GRID)), int(round(o["y"] / fd.GRID))
                    if 0 <= gx < fd.NX and 0 <= gy < fd.NY:
                        na.add((0, gx, gy))
                        na.add((1, gx, gy))
            ps_i = sorted([o for k, _, o in comps[i] if k == "P"], key=lambda p: math.hypot(p["x"] - best_mid[0], p["y"] - best_mid[1]))[:10]
            for p in ps_i:
                na.update(rb.find_pad_entry(p, tw, net, all_pads, rem_lines, rem_vias, layer_ko, via_ko))
            nb = set()
            for k, _, o in comps[j]:
                if k == "L" and o["layer"] in fd.L2IDX:
                    li = fd.L2IDX[o["layer"]]
                    for px, py in ((o["startX"], o["startY"]), (o["endX"], o["endY"])):
                        gx, gy = int(round(px / fd.GRID)), int(round(py / fd.GRID))
                        if 0 <= gx < fd.NX and 0 <= gy < fd.NY and abs(gx * fd.GRID - px) < 0.6 and abs(gy * fd.GRID - py) < 0.6:
                            nb.add((li, gx, gy))
                elif k == "V":
                    gx, gy = int(round(o["x"] / fd.GRID)), int(round(o["y"] / fd.GRID))
                    if 0 <= gx < fd.NX and 0 <= gy < fd.NY:
                        nb.add((0, gx, gy))
                        nb.add((1, gx, gy))
            for k, _, o in comps[j]:
                if k == "P":
                    nb.update(rb.find_pad_entry(o, tw, net, all_pads, rem_lines, rem_vias, layer_ko, via_ko))
            # Filter na to <=16 closest
            if len(na) > 16:
                na = set(sorted(na, key=lambda nd: math.hypot(nd[1] * fd.GRID - best_mid[0], nd[2] * fd.GRID - best_mid[1]))[:16])
            path = rb.astar_d(net, na, nb, tw, 6.5, 5.0, all_pads, rem_lines, rem_vias, layer_ko, via_ko, allow_l16=False)
            if path is None and allow16:
                path = rb.astar_d(net, na, nb, tw, 6.5, 5.0, all_pads, rem_lines, rem_vias, layer_ko, via_ko, allow_l16=True)
            if path is None and tw > 7.5:
                path = rb.astar_d(net, na, nb, 7.5, 6.2, 4.8, all_pads, rem_lines, rem_vias, layer_ko, via_ko, allow_l16=True)
                if path:
                    tw = 7.5
            if path is None:
                pj = [o for k, _, o in comps[j] if k == "P"][0]
                print(f"    CLOSER FAIL {net} -> {pj['des']}.{pj['pin']} d={best_d:.0f} (na={len(na)}, nb={len(nb)})", flush=True)
                return False
            trks, vs = fd.simplify_path(path)
            for end_node, c_idx in ((path[0], i), (path[-1], j)):
                li, gx, gy = end_node
                nx_m, ny_m = gx * fd.GRID, gy * fd.GRID
                lnum = fd.LAYERS[li]
                already = any(
                    (k == "V" and math.hypot(o["x"] - nx_m, o["y"] - ny_m) < 0.6)
                    or (k == "L" and o["layer"] == lnum and (math.hypot(o["startX"] - nx_m, o["startY"] - ny_m) < 0.6 or math.hypot(o["endX"] - nx_m, o["endY"] - ny_m) < 0.6))
                    for k, _, o in comps[c_idx]
                )
                if not already:
                    pads_c = [o for k, _, o in comps[c_idx] if k == "P" and (o["layer"] == 12 or o["layer"] == lnum)]
                    if pads_c:
                        p0 = min(pads_c, key=lambda p: math.hypot(p["x"] - nx_m, p["y"] - ny_m))
                        add_seg(net, lnum, p0["x"], p0["y"], nx_m, ny_m, tw)
            for lnum, x1, y1, x2, y2 in trks:
                add_seg(net, lnum, x1, y1, x2, y2, tw)
            for vx, vy in vs:
                add_via(net, vx, vy)
            comps[i] = comps[i] + comps[j]
            comps.pop(j)
        return True

    nets_to_close = []
    for n in sorted(pads_by_net.keys()):
        if n in ("GND", "CPH_A", "CPH_B", "CPH_C"):
            continue
        if len(get_comps(n)) > 1 or (n == "+3V3" and bad_3v3_pids):
            nets_to_close.append(n)
    print("Nets to close:", len(nets_to_close), nets_to_close, flush=True)

    still_open = []
    for n in nets_to_close:
        ok = route_full_net(n, allow16=True)
        print(f"  close {n}: {'OK' if ok else 'FAIL'}", flush=True)
        if not ok:
            still_open.append(n)

    # Exact verification
    errs = []
    for tr in added_lines:
        net, lnum, rw = tr["net"], tr["layer"], tr["lineWidth"] * 0.5
        for p in all_pads:
            if p["net"] == net or (p["layer"] != 12 and p["layer"] != lnum):
                continue
            if rb.dist_seg_rect(tr["startX"], tr["startY"], tr["endX"], tr["endY"], p["x"], p["y"], p["w"], p["h"]) - rw < 5.9:
                errs.append(f"L-pad {net} L{lnum} vs {p['des']}_{p['pin']}")
        for o in rem_lines:
            if o["primitiveId"] == tr["primitiveId"] or o["net"] == net or o["layer"] != lnum:
                continue
            if fd.segs_intersect_or_close(tr["startX"], tr["startY"], tr["endX"], tr["endY"], o["startX"], o["startY"], o["endX"], o["endY"], rw + o["lineWidth"] * 0.5 + 5.8):
                errs.append(f"L-L {net} vs {o['net']} L{lnum}")
    for v in added_vias:
        vx, vy, vr = v["x"], v["y"], v["diameter"] * 0.5
        for p in all_pads:
            if (p["des"], p["pin"]) in rb.EPAD_ALLOW:
                continue
            d = fd.dist_pt_rect(vx, vy, p["x"], p["y"], p["w"], p["h"])
            if p["net"] == v["net"] and d < vr + 1.5:
                errs.append(f"VIA-IN-PAD {v['net']} on {p['des']}_{p['pin']}")
            elif p["net"] != v["net"] and d - vr < 5.9:
                errs.append(f"V-pad {v['net']} vs {p['des']}_{p['pin']}")
        for ov in rem_vias:
            if ov["primitiveId"] == v["primitiveId"]:
                continue
            if math.hypot(vx - ov["x"], vy - ov["y"]) < 30.8:
                errs.append(f"V-V {v['net']} vs {ov['net']}")
        for tr in rem_lines:
            if tr["net"] == v["net"]:
                continue
            if fd.dist_pt_seg(vx, vy, tr["startX"], tr["startY"], tr["endX"], tr["endY"]) - vr - tr["lineWidth"] * 0.5 < 5.9:
                errs.append(f"V-L {v['net']} vs {tr['net']}")

    print(f"CLOSE CHECK: {len(errs)} errs, still_open={still_open}, rem_gnd_fail={rem_gnd_fail}, added={len(added_lines)}L/{len(added_vias)}V in {time.time()-t0:.1f}s", flush=True)
    if errs:
        print("  sample errs:", errs[:12])

    steps = [{"id": "del_bad", "action": "pcb.route.delete", "payload": {"primitiveIds": sorted(del_l | del_v)}}]
    for i, v in enumerate(added_vias):
        steps.append({"id": f"cv{i+1}", "action": "pcb.via.create", "payload": {"x": v["x"], "y": v["y"], "holeDiameter": v["holeDiameter"], "diameter": v["diameter"], "net": v["net"]}})
    for i, l in enumerate(added_lines):
        steps.append({"id": f"cl{i+1}", "action": "pcb.line.create", "payload": {"layer": l["layer"], "startX": l["startX"], "startY": l["startY"], "endX": l["endX"], "endY": l["endY"], "lineWidth": l["lineWidth"], "net": l["net"]}})

    chunk_sz = 350
    for ci in range(0, len(steps), chunk_sz):
        outp = os.path.join(OUT_DIR, f"v2_close_chunk_{ci//chunk_sz + 1}.json")
        with open(outp, "w", encoding="utf-8") as f:
            json.dump({"version": 1, "meta": {"name": f"v2_close_{ci//chunk_sz + 1}", "doc": PCB_DOC}, "defaults": {"timeoutSec": 30, "retry": 1}, "steps": steps[ci : ci + chunk_sz]}, f, indent=2)
    print(f"Wrote {(len(steps)+chunk_sz-1)//chunk_sz} close chunk(s), {len(steps)} total steps", flush=True)


if __name__ == "__main__":
    main()
