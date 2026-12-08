#!/usr/bin/env python3
"""Deterministic U5-Clone Pass 3 Closure on board_p2.json + drc_p2.json:
1. Connects C6.2 GND via strict off-pad via (1220, 1405).
2. Stamps U5's proven 0-DRC fanout template cleanly onto U6 (-750 y) and U7 (-1500 y)
   after clearing colliding local front stubs/vias, and locks stamped primitives.
3. Bridges remaining open endpoints of HALL1_A, NFAULT_C, MODE_C, PWM_W_C,
   PWM_U_B, PWM_V_B, PWM_W_B, AVDD_B, AVDD_C with fast A* (ZERO ping-pong).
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

WORK_DIR = r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb"
BOARD_IN = os.path.join(WORK_DIR, "board_p2.json")
DRC_IN = os.path.join(WORK_DIR, "drc_p2.json")
PCB_DOC = "bd72e44179f90a0c"

STAGE_C_NET_PREFIXES = ("MOT_", "FB_BK", "SW_BK", "CPL", "CPH", "CP_")
PROT_NETS = {"VM_18V", "+5V", "BUCK_SW", "CANH", "CANL", "HSE_IN", "HSE_OUT", "GND"}
PWR_LV_NETS = {"+3V3", "+3V3_A", "AVDD_A", "AVDD_B", "AVDD_C"}


def is_protected_net(net):
    return net in PROT_NETS or net.startswith(STAGE_C_NET_PREFIXES)


def is_in_pour3(x, y):
    return (
        (480 <= x <= 1390 and 1220 <= y <= 2720)
        or (1390 <= x <= 1610 and 1380 <= y <= 2720)
        or (1610 <= x <= 2180 and 680 <= y <= 2720)
    )


def seg_in_box(l, x0, x1, y0, y1):
    return (
        x0 <= min(l["startX"], l["endX"])
        and max(l["startX"], l["endX"]) <= x1
        and y0 <= min(l["startY"], l["endY"])
        and max(l["startY"], l["endY"]) <= y1
    )


def main():
    t0 = time.time()
    brd = json.load(open(BOARD_IN, encoding="utf-8-sig"))
    drc = json.load(open(DRC_IN, encoding="utf-8-sig"))

    all_pads = []
    pads_by_net = defaultdict(list)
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
            pad_by_dp[(des, str(p["padNumber"]))] = rec
            if net:
                pads_by_net[net].append(rec)

    orig_line_ids = {l["primitiveId"] for l in brd["copper"]["lines"]}
    orig_via_ids = {v["primitiveId"] for v in brd["copper"]["vias"]}
    del_orig_l = set()
    del_orig_v = set()

    rem_lines = [dict(x) for x in brd["copper"]["lines"]]
    rem_vias = [dict(x) for x in brd["copper"]["vias"]]

    drc_open_nets = set()
    bad_gnd_pids = set()
    for v in drc.get("violations", []):
        if v.get("rule") == "Connection Error":
            net = v.get("net")
            if net:
                drc_open_nets.add(net)
            if net == "GND" and v.get("objType") == "SMD Pad":
                bad_gnd_pids.update(v.get("objs", []))

    print(f"Pass 3 Det open nets ({len(drc_open_nets)}): {sorted(drc_open_nets)}, bad GND pads={len(bad_gnd_pids)}", flush=True)

    def endpoint_connected(tr, ex, ey, lines_of_net, vias_of_net, pads_of_net):
        lnum = tr["layer"]
        for p in pads_of_net:
            if (p["layer"] == 12 or p["layer"] == lnum) and fd.dist_pt_rect(ex, ey, p["x"], p["y"], p["w"], p["h"]) <= tr["lineWidth"] * 0.5 + 0.5:
                return True
        for v in vias_of_net:
            if math.hypot(ex - v["x"], ey - v["y"]) <= v["diameter"] * 0.5 + 0.5:
                return True
        for o in lines_of_net:
            if o["primitiveId"] == tr["primitiveId"] or o["layer"] != lnum:
                continue
            if fd.dist_pt_seg(ex, ey, o["startX"], o["startY"], o["endX"], o["endY"]) <= (tr["lineWidth"] + o["lineWidth"]) * 0.5 + 0.5:
                return True
        return False

    def prune_dangling_for_nets(nets_to_prune):
        pruned_cnt = 0
        for net in nets_to_prune:
            if is_protected_net(net):
                continue
            while True:
                nls = [l for l in rem_lines if l["net"] == net]
                nvs = [v for v in rem_vias if v["net"] == net]
                nps = pads_by_net[net]
                removed_any = False
                for tr in nls:
                    if tr.get("locked"):
                        continue
                    c1 = endpoint_connected(tr, tr["startX"], tr["startY"], nls, nvs, nps)
                    c2 = endpoint_connected(tr, tr["endX"], tr["endY"], nls, nvs, nps)
                    if not (c1 and c2):
                        rem_lines[:] = [x for x in rem_lines if x["primitiveId"] != tr["primitiveId"]]
                        if tr["primitiveId"] in orig_line_ids:
                            del_orig_l.add(tr["primitiveId"])
                        pruned_cnt += 1
                        removed_any = True
                        break
                if not removed_any:
                    break
        return pruned_cnt

    # 1. Clear U6 bottom front box (AVDD_B, PWM_U_B, PWM_V_B, PWM_W_B inside x=3055..3215, y=1480..1588)
    #    and U7 bottom-left box (AVDD_C, PWM_W_C, MODE_C inside x=3040..3128, y=705..820)
    #    Keep C207.2/C307.2 connected stubs outside or restamp cleanly!
    for l in list(rem_lines):
        if l.get("locked"):
            continue
        if l["net"] in ("AVDD_B", "PWM_U_B", "PWM_V_B", "PWM_W_B") and l["layer"] == 1 and seg_in_box(l, 3055, 3215, 1480, 1588):
            rem_lines.remove(l)
            del_orig_l.add(l["primitiveId"])
        elif l["net"] == "AVDD_B" and l["layer"] == 16 and seg_in_box(l, 3110, 3210, 1510, 1585):
            rem_lines.remove(l)
            del_orig_l.add(l["primitiveId"])
        elif l["net"] in ("AVDD_C", "PWM_W_C") and l["layer"] == 1 and seg_in_box(l, 3060, 3128, 730, 822):
            rem_lines.remove(l)
            del_orig_l.add(l["primitiveId"])
        elif l["net"] == "PWM_V_C" and l["layer"] == 1 and seg_in_box(l, 3122, 3148, 732, 838):
            rem_lines.remove(l)
            del_orig_l.add(l["primitiveId"])
        elif l["net"] == "AVDD_C" and l["layer"] == 16 and seg_in_box(l, 3060, 3170, 745, 815):
            rem_lines.remove(l)
            del_orig_l.add(l["primitiveId"])
        elif l["net"] == "MODE_C" and l["layer"] == 1 and seg_in_box(l, 3040, 3065, 705, 765):
            rem_lines.remove(l)
            del_orig_l.add(l["primitiveId"])

    for v in list(rem_vias):
        if v.get("locked"):
            continue
        if v["net"] == "AVDD_B" and 3120 <= v["x"] <= 3210 and 1510 <= v["y"] <= 1580:
            rem_vias.remove(v)
            del_orig_v.add(v["primitiveId"])
        elif v["net"] == "PWM_W_B" and 3070 <= v["x"] <= 3105 and 1510 <= v["y"] <= 1535:
            rem_vias.remove(v)
            del_orig_v.add(v["primitiveId"])
        elif v["net"] == "PWM_V_B" and 3125 <= v["x"] <= 3145 and 1550 <= v["y"] <= 1585:
            rem_vias.remove(v)
            del_orig_v.add(v["primitiveId"])
        elif v["net"] == "AVDD_C" and 3095 <= v["x"] <= 3120 and 765 <= v["y"] <= 790:
            rem_vias.remove(v)
            del_orig_v.add(v["primitiveId"])

    p_cnt = prune_dangling_for_nets(drc_open_nets | {"AVDD_B", "AVDD_C", "MODE_C", "PWM_U_B", "PWM_V_B", "PWM_W_B", "PWM_W_C"})
    print(f"Cleared U6/U7 front boxes & pruned {p_cnt} dangling stub lines", flush=True)

    _, via_ko, layer_ko = rb.build_stage_d_keepouts(brd)

    base_protected_ids = {l["primitiveId"] for l in rem_lines if l.get("locked") or is_protected_net(l["net"])}
    base_protected_ids |= {v["primitiveId"] for v in rem_vias if v.get("locked") or is_protected_net(v["net"])}
    for v in rem_vias:
        if v["net"] == "+3V3" and is_in_pour3(v["x"], v["y"]):
            base_protected_ids.add(v["primitiveId"])
    for c in brd["components"]:
        if c["designator"] in ("U2", "U5", "U6", "U7"):
            for p in c.get("pads", []):
                if (c["designator"], str(p["padNumber"])) in rb.EPAD_ALLOW:
                    for v in rem_vias:
                        if fd.dist_pt_rect(v["x"], v["y"], p["x"], p["y"], p["width"], p["height"]) < 5.0:
                            base_protected_ids.add(v["primitiveId"])

    added_lines = []
    added_vias = []
    cnt = 0

    def add_seg(net, layer, x1, y1, x2, y2, w, protect=False):
        nonlocal cnt
        if math.hypot(x2 - x1, y2 - y1) < 0.2:
            return None
        cnt += 1
        rec = {
            "primitiveId": f"D3L_{cnt}", "net": net, "layer": layer,
            "startX": round(x1, 2), "startY": round(y1, 2),
            "endX": round(x2, 2), "endY": round(y2, 2),
            "lineWidth": w, "locked": False,
        }
        rem_lines.append(rec)
        added_lines.append(rec)
        if protect:
            base_protected_ids.add(rec["primitiveId"])
        return rec

    def add_via(net, vx, vy, protect=False):
        nonlocal cnt
        for ov in rem_vias:
            if ov["net"] == net and math.hypot(ov["x"] - vx, ov["y"] - vy) < 0.6:
                if protect:
                    base_protected_ids.add(ov["primitiveId"])
                return ov
        cnt += 1
        rec = {
            "primitiveId": f"D3V_{cnt}", "net": net,
            "x": round(vx, 2), "y": round(vy, 2),
            "holeDiameter": fd.VIA_HOLE, "diameter": fd.VIA_DIAM, "locked": False,
        }
        rem_vias.append(rec)
        added_vias.append(rec)
        if protect:
            base_protected_ids.add(rec["primitiveId"])
        return rec

    # 2. Stamp U5's proven 0-DRC fanout template cleanly onto U7 and U6!
    # --- U7 (-1500 from U5) ---
    # MODE_C: U7.33 (3046.1, 711.3) -> (3015, 710) -> (3015, 790) via
    add_seg("MODE_C", 1, 3046.1, 711.3, 3015, 710, 7.5, protect=True)
    add_seg("MODE_C", 1, 3015, 710, 3015, 790, 7.5, protect=True)
    # AVDD_C: U7.32 (3071.7, 736.9) -> C307.2 (3097.6, 825)
    add_seg("AVDD_C", 1, 3071.7, 736.9, 3070, 785, 10.0, protect=True)
    add_seg("AVDD_C", 1, 3070, 785, 3070, 795, 10.0, protect=True)
    add_seg("AVDD_C", 1, 3070, 795, 3100, 825, 10.0, protect=True)
    add_seg("AVDD_C", 1, 3100, 825, 3097.6, 825, 10.0, protect=True)
    # AVDD_C: U7.30 (3111.1, 736.9) -> C307.2 & via (3165, 805)
    add_seg("AVDD_C", 1, 3111.1, 736.9, 3110, 735, 8.0, protect=True)
    add_seg("AVDD_C", 1, 3110, 735, 3110, 755, 8.0, protect=True)
    add_seg("AVDD_C", 1, 3110, 755, 3120, 765, 8.0, protect=True)
    add_seg("AVDD_C", 1, 3120, 765, 3120, 785, 8.0, protect=True)
    add_seg("AVDD_C", 1, 3120, 785, 3110, 795, 8.0, protect=True)
    add_seg("AVDD_C", 1, 3110, 795, 3110, 820, 8.0, protect=True)
    add_seg("AVDD_C", 1, 3110, 820, 3100, 825, 8.0, protect=True)
    # PWM_W_C: U7.31 (3091.4, 736.9) -> (3090, 765) -> (3095, 775) via
    add_seg("PWM_W_C", 1, 3091.4, 736.9, 3090, 765, 6.2, protect=True)
    add_seg("PWM_W_C", 1, 3090, 765, 3095, 775, 6.2, protect=True)
    add_via("PWM_W_C", 3095, 775, protect=True)
    # PWM_V_C: U7.29 (3130.8, 736.9) -> U5-clone path -> existing via (3135, 835)
    add_seg("PWM_V_C", 1, 3130.8, 736.9, 3130, 745, 6.2, protect=True)
    add_seg("PWM_V_C", 1, 3130, 745, 3135, 750, 6.2, protect=True)
    add_seg("PWM_V_C", 1, 3135, 750, 3135, 790, 6.2, protect=True)
    add_seg("PWM_V_C", 1, 3135, 790, 3130, 795, 6.2, protect=True)
    add_seg("PWM_V_C", 1, 3130, 795, 3130, 830, 6.2, protect=True)
    add_seg("PWM_V_C", 1, 3130, 830, 3135, 835, 6.2, protect=True)

    # --- U6 (-750 from U5) ---
    # AVDD_B: U6.32 -> C207.2
    add_seg("AVDD_B", 1, 3071.7, 1486.9, 3070, 1535, 10.0, protect=True)
    add_seg("AVDD_B", 1, 3070, 1535, 3070, 1545, 10.0, protect=True)
    add_seg("AVDD_B", 1, 3070, 1545, 3100, 1575, 10.0, protect=True)
    add_seg("AVDD_B", 1, 3100, 1575, 3097.6, 1575, 10.0, protect=True)
    # AVDD_B: U6.30 -> C207.2 & (3165, 1570) via
    add_seg("AVDD_B", 1, 3111.1, 1486.9, 3110, 1485, 8.0, protect=True)
    add_seg("AVDD_B", 1, 3110, 1485, 3110, 1505, 8.0, protect=True)
    add_seg("AVDD_B", 1, 3110, 1505, 3120, 1515, 8.0, protect=True)
    add_seg("AVDD_B", 1, 3120, 1515, 3120, 1535, 8.0, protect=True)
    add_seg("AVDD_B", 1, 3120, 1535, 3110, 1545, 8.0, protect=True)
    add_seg("AVDD_B", 1, 3110, 1545, 3110, 1570, 8.0, protect=True)
    add_seg("AVDD_B", 1, 3110, 1570, 3100, 1575, 8.0, protect=True)
    add_seg("AVDD_B", 1, 3110, 1570, 3120, 1580, 10.0, protect=True)
    add_seg("AVDD_B", 1, 3120, 1580, 3150, 1580, 10.0, protect=True)
    add_seg("AVDD_B", 1, 3150, 1580, 3160, 1570, 10.0, protect=True)
    add_seg("AVDD_B", 1, 3160, 1570, 3165, 1570, 10.0, protect=True)
    add_via("AVDD_B", 3165, 1570, protect=True)
    # AVDD_B: U6.28 & U6.25 -> (3165, 1570) via (Note U6.28: 3150.5, 1486.9 -> 3160, 1545 -> 3160, 1570)
    add_seg("AVDD_B", 1, 3150.5, 1486.9, 3150, 1535, 10.0, protect=True)
    add_seg("AVDD_B", 1, 3150, 1535, 3155, 1535, 10.0, protect=True)
    add_seg("AVDD_B", 1, 3155, 1535, 3160, 1540, 10.0, protect=True)
    add_seg("AVDD_B", 1, 3160, 1540, 3160, 1570, 10.0, protect=True)
    add_seg("AVDD_B", 1, 3209.5, 1486.9, 3210, 1515, 10.0, protect=True)
    add_seg("AVDD_B", 1, 3210, 1515, 3210, 1525, 10.0, protect=True)
    add_seg("AVDD_B", 1, 3210, 1525, 3190, 1545, 10.0, protect=True)
    add_seg("AVDD_B", 1, 3190, 1545, 3160, 1545, 10.0, protect=True)
    # Also connect C207.2 (3097.6, 1575) down-left to existing AVDD_B via (3090, 1650) on L1 just in case
    # Wait: check if C207.2 -> (3090, 1650) is ALREADY connected (earlier U6L showed 3100,1575->3097.6,1575? No, C207.2 was connected to R202.2 via A*!)
    # PWM_W_B: U6.31 (3091.4, 1486.9) -> (3090, 1515) -> (3095, 1525) via
    add_seg("PWM_W_B", 1, 3091.4, 1486.9, 3090, 1515, 6.2, protect=True)
    add_seg("PWM_W_B", 1, 3090, 1515, 3095, 1525, 6.2, protect=True)
    add_via("PWM_W_B", 3095, 1525, protect=True)
    # PWM_V_B: U6.29 (3130.8, 1486.9) -> (3130, 1495) -> (3135, 1500) -> (3135, 1540) -> (3130, 1545) -> (3130, 1550) -> (3135, 1555) via
    add_seg("PWM_V_B", 1, 3130.8, 1486.9, 3130, 1495, 6.2, protect=True)
    add_seg("PWM_V_B", 1, 3130, 1495, 3135, 1500, 6.2, protect=True)
    add_seg("PWM_V_B", 1, 3135, 1500, 3135, 1540, 6.2, protect=True)
    add_seg("PWM_V_B", 1, 3135, 1540, 3130, 1545, 6.2, protect=True)
    add_seg("PWM_V_B", 1, 3130, 1545, 3130, 1550, 6.2, protect=True)
    add_seg("PWM_V_B", 1, 3130, 1550, 3135, 1555, 6.2, protect=True)
    add_via("PWM_V_B", 3135, 1555, protect=True)
    # PWM_U_B: U6.27 (3170.2, 1486.9) -> (3170, 1515) -> (3175, 1520) via (dist to 3135,1555 = 53 mil, dist to 3165,1570 = 51 mil, dist to 3210,1550 NFAULT_B = 46 mil!)
    add_seg("PWM_U_B", 1, 3170.2, 1486.9, 3170, 1515, 6.2, protect=True)
    add_seg("PWM_U_B", 1, 3170, 1515, 3175, 1520, 6.2, protect=True)
    add_via("PWM_U_B", 3175, 1520, protect=True)

    # 3. Connect C6.2 GND via clean off-pad via (1220, 1405)
    if pad_by_dp[("C6", "2")]["primitiveId"] in bad_gnd_pids:
        add_via("GND", 1220.0, 1405.0, protect=True)
        add_seg("GND", 1, 1181.6, 1407.0, 1220.0, 1405.0, 10.0, protect=True)
        print("  Connected C6.2 GND via off-pad via (1220.0, 1405.0)", flush=True)

    # 4. Now setup fast A* for remaining bridge routes on L2/L16 & non-U6/U7 nets
    orig_bwmd = rb.build_window_masks_d

    def strict_bwmd(*args, **kwargs):
        blk_trk, blk_via, soft_trk, soft_via = orig_bwmd(*args, **kwargs)
        x0, x1, y0, y1 = args[0], args[1], args[2], args[3]
        x_min_m, x_max_m = x0 * fd.GRID - 35.0, x1 * fd.GRID + 35.0
        y_min_m, y_max_m = y0 * fd.GRID - 35.0, y1 * fd.GRID + 35.0
        local_vs = [(v["x"], v["y"]) for v in rem_vias if x_min_m <= v["x"] <= x_max_m and y_min_m <= v["y"] <= y_max_m]
        if local_vs:
            xs = np.arange(x0, x1 + 1, dtype=np.float32) * fd.GRID
            ys = np.arange(y0, y1 + 1, dtype=np.float32) * fd.GRID
            xg, yg = np.meshgrid(xs, ys)
            for vx, vy in local_vs:
                d2 = (xg - vx) ** 2 + (yg - vy) ** 2
                blk_via |= (d2 > 0.25) & (d2 < 31.6 * 31.6)
        return blk_trk, blk_via, soft_trk, soft_via

    rb.build_window_masks_d = strict_bwmd

    def fast_astar_d(
        net, src_nodes, tgt_nodes, track_w, clr_pad_via, clr_trk,
        soft_base_ids=None, protected_nets=None, ripup_penalty=45, allow_l16=False,
    ):
        import heapq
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
        span = max(max(xs) - min(xs), max(ys) - min(ys))
        nl_choices = (0, 1, 2) if allow_l16 else (0, 1)
        if span <= 60:
            win_steps = ((25, 14000), (65, 38000))
            h_base = 1.85
        elif span <= 140:
            win_steps = ((35, 30000), (95, 75000))
            h_base = 1.95
        else:
            win_steps = ((45, 70000), (130, 180000))
            h_base = 2.15
        MOVES = [(1, 0, 5), (-1, 0, 5), (0, 1, 5), (0, -1, 5), (1, 1, 7), (1, -1, 7), (-1, 1, 7), (-1, -1, 7)]
        VIA_COST = 28
        t_arr = list(target_set)
        tx_min, tx_max = min(t[1] for t in t_arr), max(t[1] for t in t_arr)
        ty_min, ty_max = min(t[2] for t in t_arr), max(t[2] for t in t_arr)
        h_mult = h_base + (0.1 if soft_base_ids is not None else 0.0)

        def h_cost(gx, gy):
            dx = 0 if tx_min <= gx <= tx_max else min(abs(gx - tx_min), abs(gx - tx_max))
            dy = 0 if ty_min <= gy <= ty_max else min(abs(gy - ty_min), abs(gy - ty_max))
            mn, mx = (dx, dy) if dx < dy else (dy, dx)
            return int((5 * mx + 2 * mn) * h_mult)

        for expand, limit in win_steps:
            x0 = max(0, min(xs) - expand)
            x1 = min(fd.NX - 1, max(xs) + expand)
            y0 = max(0, min(ys) - expand)
            y1 = min(fd.NY - 1, max(ys) + expand)
            blk_trk, blk_via, soft_trk, soft_via = strict_bwmd(
                x0, x1, y0, y1, net, track_w, clr_pad_via, clr_trk,
                all_pads, rem_lines, rem_vias, layer_ko, via_ko,
                protected_nets=protected_nets, soft_base_ids=soft_base_ids, allow_l16=allow_l16,
            )
            for l, gx, gy in all_pts:
                if x0 <= gx <= x1 and y0 <= gy <= y1:
                    blk_trk[l, gy - y0, gx - x0] = False
            g_score = {}
            parent = {}
            pq = []
            for s in src_list:
                g_score[s] = 0
                heapq.heappush(pq, (h_cost(s[1], s[2]), 0, s, -1))
            closed = set()
            exp = 0
            found = None
            while pq and exp < limit:
                _, g, cur, pdir = heapq.heappop(pq)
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
                    dir_bias = 1 if (l == 0 and dy != 0) or (l == 1 and dx != 0) else (8 if l == 2 else 0)
                    soft_pen = ripup_penalty if (soft_trk is not None and soft_trk[l, ny - y0, nx - x0]) else 0
                    nxt = (l, nx, ny)
                    if nxt in closed:
                        continue
                    ng = g + mc + bend_pen + dir_bias + soft_pen
                    if ng < g_score.get(nxt, 1 << 30):
                        g_score[nxt] = ng
                        parent[nxt] = cur
                        heapq.heappush(pq, (ng + h_cost(nx, ny), ng, nxt, d_idx))
                if not blk_via[sy, sx]:
                    vsoft = ripup_penalty if (soft_via is not None and soft_via[sy, sx]) else 0
                    for nl in nl_choices:
                        if nl == l or blk_trk[nl, sy, sx]:
                            continue
                        nxt = (nl, gx, gy)
                        if nxt in closed:
                            continue
                        ng = g + VIA_COST + vsoft
                        if ng < g_score.get(nxt, 1 << 30):
                            g_score[nxt] = ng
                            parent[nxt] = cur
                            heapq.heappush(pq, (ng + h_cost(gx, gy), ng, nxt, -1))
            if found is not None:
                path = [found]
                c = found
                while c in parent:
                    c = parent[c]
                    path.append(c)
                path.reverse()
                return path
        return None

    rb.astar_d = lambda net, src_nodes, tgt_nodes, track_w, clr_pad_via, clr_trk, ap, al, av, lk, vk, soft_base_ids=None, protected_nets=None, ripup_penalty=55, allow_l16=False: fast_astar_d(
        net, src_nodes, tgt_nodes, track_w, clr_pad_via, clr_trk, soft_base_ids=soft_base_ids, protected_nets=protected_nets, ripup_penalty=ripup_penalty, allow_l16=allow_l16
    )

    displaced_nets = []

    def evict_collisions(new_segs, new_vs, own_net, tw):
        ev_l, ev_v = set(), set()
        evicted_nets = set()
        rw = tw * 0.5
        for lnum, x1, y1, x2, y2 in new_segs:
            for o in rem_lines:
                if o["net"] != own_net and o["layer"] == lnum and not o.get("locked") and o["primitiveId"] not in base_protected_ids and not is_protected_net(o["net"]):
                    if fd.segs_intersect_or_close(x1, y1, x2, y2, o["startX"], o["startY"], o["endX"], o["endY"], rw + o["lineWidth"] * 0.5 + 6.0):
                        ev_l.add(o["primitiveId"])
                        evicted_nets.add(o["net"])
            for v in rem_vias:
                if v["net"] != own_net and not v.get("locked") and v["primitiveId"] not in base_protected_ids and not is_protected_net(v["net"]):
                    if fd.dist_pt_seg(v["x"], v["y"], x1, y1, x2, y2) < max(rw + v["diameter"] * 0.5 + 6.2, rw + v["holeDiameter"] * 0.5 + 7.2):
                        ev_v.add(v["primitiveId"])
                        evicted_nets.add(v["net"])
        for vx, vy in new_vs:
            for o in rem_lines:
                if o["net"] != own_net and o["primitiveId"] not in base_protected_ids and not is_protected_net(o["net"]):
                    if fd.dist_pt_seg(vx, vy, o["startX"], o["startY"], o["endX"], o["endY"]) < max(fd.VIA_RAD + o["lineWidth"] * 0.5 + 6.2, fd.VIA_HOLE * 0.5 + o["lineWidth"] * 0.5 + 7.2):
                        ev_l.add(o["primitiveId"])
                        evicted_nets.add(o["net"])
            for v in rem_vias:
                if v["net"] != own_net and not v.get("locked") and v["primitiveId"] not in base_protected_ids and not is_protected_net(v["net"]):
                    if math.hypot(vx - v["x"], vy - v["y"]) < 31.6:
                        ev_v.add(v["primitiveId"])
                        evicted_nets.add(v["net"])
        for pid in ev_l:
            if pid in orig_line_ids:
                del_orig_l.add(pid)
        for pid in ev_v:
            if pid in orig_via_ids:
                del_orig_v.add(pid)
        rem_lines[:] = [x for x in rem_lines if x["primitiveId"] not in ev_l]
        added_lines[:] = [x for x in added_lines if x["primitiveId"] not in ev_l]
        rem_vias[:] = [x for x in rem_vias if x["primitiveId"] not in ev_v]
        added_vias[:] = [x for x in added_vias if x["primitiveId"] not in ev_v]
        if evicted_nets:
            prune_dangling_for_nets(evicted_nets)
            for en in sorted(evicted_nets):
                if en not in displaced_nets and en != own_net:
                    displaced_nets.append(en)

    def get_comps_strict(net):
        nls = [x for x in rem_lines if x["net"] == net]
        nvs = [x for x in rem_vias if x["net"] == net]
        nps = pads_by_net[net]
        items = [("P", i, p) for i, p in enumerate(nps)] + [("L", i, l) for i, l in enumerate(nls)] + [("V", i, v) for i, v in enumerate(nvs)]
        par = list(range(len(items)))

        def find(a):
            while par[a] != a:
                par[a] = par[par[a]]
                a = par[a]
            return a

        def uni(a, b):
            ra, rb_ = find(a), find(b)
            if ra != rb_:
                par[ra] = rb_

        ol, ov = len(nps), len(nps) + len(nls)
        for li, tr in enumerate(nls):
            r = tr["lineWidth"] * 0.5 + 0.1
            for pi, p in enumerate(nps):
                if (p["layer"] == 12 or p["layer"] == tr["layer"]) and (
                    fd.dist_pt_rect(tr["startX"], tr["startY"], p["x"], p["y"], p["w"], p["h"]) <= r
                    or fd.dist_pt_rect(tr["endX"], tr["endY"], p["x"], p["y"], p["w"], p["h"]) <= r
                ):
                    uni(pi, ol + li)
            for vi, v in enumerate(nvs):
                if math.hypot(tr["startX"] - v["x"], tr["startY"] - v["y"]) <= v["diameter"] * 0.5 + 0.1 or math.hypot(tr["endX"] - v["x"], tr["endY"] - v["y"]) <= v["diameter"] * 0.5 + 0.1:
                    uni(ol + li, ov + vi)
            for lj in range(li + 1, len(nls)):
                tr2 = nls[lj]
                if tr["layer"] == tr2["layer"] and fd.segs_intersect_or_close(
                    tr["startX"], tr["startY"], tr["endX"], tr["endY"],
                    tr2["startX"], tr2["startY"], tr2["endX"], tr2["endY"],
                    0.25,
                ):
                    uni(ol + li, ol + lj)
        for vi, v in enumerate(nvs):
            for pi, p in enumerate(nps):
                if fd.dist_pt_rect(v["x"], v["y"], p["x"], p["y"], p["w"], p["h"]) <= v["diameter"] * 0.5 + 0.1:
                    uni(pi, ov + vi)
        comps = defaultdict(list)
        for idx in range(len(items)):
            comps[find(idx)].append(items[idx])
        return [c for c in comps.values() if any(k in ("P", "V") for k, _, _ in c)]

    def comp_nodes(comp, net, tw, ref_x=None, ref_y=None):
        ns = set()
        pads_in = []
        for k, _, o in comp:
            if k == "L" and o["layer"] in fd.L2IDX:
                li = fd.L2IDX[o["layer"]]
                for px, py in ((o["startX"], o["startY"]), (o["endX"], o["endY"])):
                    gx, gy = int(round(px / fd.GRID)), int(round(py / fd.GRID))
                    if 0 <= gx < fd.NX and 0 <= gy < fd.NY and abs(gx * fd.GRID - px) < 0.6 and abs(gy * fd.GRID - py) < 0.6:
                        ns.add((li, gx, gy))
            elif k == "V":
                gx, gy = int(round(o["x"] / fd.GRID)), int(round(o["y"] / fd.GRID))
                if 0 <= gx < fd.NX and 0 <= gy < fd.NY:
                    ns.add((0, gx, gy))
                    ns.add((1, gx, gy))
                    ns.add((2, gx, gy))
            elif k == "P":
                pads_in.append(o)
        if ref_x is not None and len(pads_in) > 6:
            pads_in = sorted(pads_in, key=lambda o: math.hypot(o["x"] - ref_x, o["y"] - ref_y))[:6]
        for o in pads_in:
            ns.update(rb.find_pad_entry(o, tw, net, all_pads, rem_lines, rem_vias, layer_ko, via_ko))
        return ns

    def route_net_resilient(net, allow16=True, allow_ripup=True):
        comps = get_comps_strict(net)
        if len(comps) <= 1:
            return []
        base_tw = max(8.0, rb.net_width(net)) if net in PWR_LV_NETS else rb.net_width(net)
        min_tw = 8.0 if net in PWR_LV_NETS else 6.2
        schedule = [(base_tw, False, False), (base_tw, allow16, False)]
        if min_tw != base_tw:
            schedule.append((min_tw, allow16, False))
        if allow_ripup:
            schedule.append((min_tw, allow16, True))

        blocked_pairs = set()
        fail_counts = defaultdict(int)
        while len(comps) > 1:
            pairs = []
            for i in range(len(comps)):
                if fail_counts[id(comps[i])] >= 3:
                    continue
                psi = [(o["x"], o["y"]) for k, _, o in comps[i] if k in ("P", "V")]
                if not psi:
                    continue
                for j in range(i + 1, len(comps)):
                    if (i, j) in blocked_pairs or fail_counts[id(comps[j])] >= 3:
                        continue
                    psj = [(o["x"], o["y"]) for k, _, o in comps[j] if k in ("P", "V")]
                    if not psj:
                        continue
                    best_p = min(((math.hypot(x1 - x2, y1 - y2), x1, y1, x2, y2) for x1, y1 in psi for x2, y2 in psj), key=lambda t: t[0])
                    pairs.append((best_p[0], i, j, best_p[1], best_p[2], best_p[3], best_p[4]))
            if not pairs:
                break
            pairs.sort(key=lambda x: x[0])
            merged = False
            for d_pair, i, j, cx_i, cy_i, cx_j, cy_j in pairs[:2]:
                c_i, c_j = comps[i], comps[j]
                routed = False
                pair_sched = schedule if d_pair <= 500.0 else [s for s in ((min_tw, allow16, False), (min_tw, allow16, allow_ripup)) if (not s[2] or allow_ripup)]
                for tw, use16, use_rip in pair_sched:
                    na_all = comp_nodes(c_i, net, tw, cx_j, cy_j)
                    nb_all = comp_nodes(c_j, net, tw, cx_i, cy_i)
                    if not na_all and use_rip:
                        for k, _, o in c_i:
                            if k == "P":
                                na_all.add((0 if o["layer"] in (1, 12) else 1, int(round(o["x"] / fd.GRID)), int(round(o["y"] / fd.GRID))))
                    if not nb_all and use_rip:
                        for k, _, o in c_j:
                            if k == "P":
                                nb_all.add((0 if o["layer"] in (1, 12) else 1, int(round(o["x"] / fd.GRID)), int(round(o["y"] / fd.GRID))))
                    if not na_all or not nb_all:
                        continue
                    na = set(sorted(na_all, key=lambda nd: math.hypot(nd[1] * fd.GRID - cx_j, nd[2] * fd.GRID - cy_j))[:18])
                    nb = set(sorted(nb_all, key=lambda nd: math.hypot(nd[1] * fd.GRID - cx_i, nd[2] * fd.GRID - cy_i))[:18])
                    soft_ids = base_protected_ids if use_rip else None
                    path = fast_astar_d(
                        net, na, nb, tw, 7.0, 5.2,
                        soft_base_ids=soft_ids, protected_nets=PROT_NETS, ripup_penalty=45, allow_l16=use16,
                    )
                    if path is not None:
                        trks, vs = fd.simplify_path(path)
                        new_segs = []
                        for end_node, comp_ref in ((path[0], c_i), (path[-1], c_j)):
                            li, gx, gy = end_node
                            nx_m, ny_m = gx * fd.GRID, gy * fd.GRID
                            lnum = fd.LAYERS[li]
                            already = any(
                                (k == "V" and math.hypot(o["x"] - nx_m, o["y"] - ny_m) < 0.6)
                                or (k == "L" and o["layer"] == lnum and (math.hypot(o["startX"] - nx_m, o["startY"] - ny_m) < 0.6 or math.hypot(o["endX"] - nx_m, o["endY"] - ny_m) < 0.6))
                                for k, _, o in comp_ref
                            )
                            if not already:
                                pads_c = [o for k, _, o in comp_ref if k == "P" and (o["layer"] == 12 or o["layer"] == lnum)]
                                if pads_c:
                                    p0 = min(pads_c, key=lambda p: math.hypot(p["x"] - nx_m, p["y"] - ny_m))
                                    new_segs.append((lnum, p0["x"], p0["y"], nx_m, ny_m))
                        new_segs.extend(trks)
                        if use_rip:
                            evict_collisions(new_segs, vs, net, tw)
                        for lnum, x1, y1, x2, y2 in new_segs:
                            seg = add_seg(net, lnum, x1, y1, x2, y2, tw, protect=True)
                            if seg:
                                c_i.append(("L", -1, seg))
                        for vx, vy in vs:
                            vi = add_via(net, vx, vy, protect=True)
                            c_i.append(("V", -1, vi))
                        comps[i] = c_i + c_j
                        comps.pop(j)
                        blocked_pairs.clear()
                        routed = True
                        merged = True
                        break
                if routed:
                    break
                blocked_pairs.add((i, j))
                if i != 0:
                    fail_counts[id(c_i)] += 1
                fail_counts[id(c_j)] += 1
            if not merged:
                break
        if len(comps) <= 1:
            return []
        return [f"{o['des']}.{o['pin']}" if k == "P" else f"V({o['x']},{o['y']})" for c in comps[1:] for k, _, o in c if k in ("P", "V")]

    # Close all affected nets cleanly (every bridged segment/via is protected once routed!)
    targets = sorted((drc_open_nets | {"AVDD_B", "AVDD_C", "PWM_U_B", "PWM_V_B", "PWM_W_B", "PWM_W_C", "MODE_C"}) - {"GND"})
    open_after = {}
    for n in targets:
        f = route_net_resilient(n, allow16=True, allow_ripup=True)
        print(f"  route {n}: {'OK' if not f else 'FAIL ' + str(f[:5])}", flush=True)
        if f:
            open_after[n] = f

    iters = 0
    while displaced_nets and iters < 30:
        iters += 1
        dn = displaced_nets.pop(0)
        if dn == "GND":
            continue
        f = route_net_resilient(dn, allow16=True, allow_ripup=True)
        print(f"  reroute displaced {dn}: {'OK' if not f else 'FAIL ' + str(f[:5])}", flush=True)
        if f:
            open_after[dn] = f
        elif dn in open_after:
            del open_after[dn]

    # Exact offline DRC clearance check on all added copper
    errs = []
    for tr in added_lines:
        net, lnum, rw = tr["net"], tr["layer"], tr["lineWidth"] * 0.5
        if net in PWR_LV_NETS and tr["lineWidth"] < 7.99:
            errs.append(f"PHYS {net} w={tr['lineWidth']}")
        for p in all_pads:
            if p["net"] == net or (p["layer"] != 12 and p["layer"] != lnum):
                continue
            if rb.dist_seg_rect(tr["startX"], tr["startY"], tr["endX"], tr["endY"], p["x"], p["y"], p["w"], p["h"]) - rw < 5.9:
                errs.append(f"L-pad {net} L{lnum} vs {p['des']}_{p['pin']}")
        for o in rem_lines:
            if o["primitiveId"] == tr["primitiveId"] or o["net"] == net or o["layer"] != lnum:
                continue
            if fd.segs_intersect_or_close(tr["startX"], tr["startY"], tr["endX"], tr["endY"], o["startX"], o["startY"], o["endX"], o["endY"], rw + o["lineWidth"] * 0.5 + 4.5):
                errs.append(f"L-L {net} vs {o['net']} L{lnum}")
    for v in added_vias:
        vx, vy, vr, hr = v["x"], v["y"], v["diameter"] * 0.5, v["holeDiameter"] * 0.5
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
            d = fd.dist_pt_seg(vx, vy, tr["startX"], tr["startY"], tr["endX"], tr["endY"]) - tr["lineWidth"] * 0.5
            if d - vr < 5.9 or d - hr < 6.8:
                errs.append(f"V-L {v['net']} vs {tr['net']}")

    l15_cnt = sum(1 for l in rem_lines if l["layer"] == 15)
    print(
        f"PASS3 DET CHECK: {len(errs)} errs, l15_lines={l15_cnt}, "
        f"open_after={open_after}, del_L={len(del_orig_l)}, del_V={len(del_orig_v)}, "
        f"add_L={len(added_lines)}, add_V={len(added_vias)} in {time.time()-t0:.1f}s",
        flush=True,
    )
    if errs:
        print("  sample errs:", errs[:15], flush=True)

    steps = []
    del_ids = sorted(del_orig_l | del_orig_v)
    if del_ids:
        steps.append({"id": "del_p3d", "action": "pcb.route.delete", "payload": {"primitiveIds": del_ids}})
    for i, v in enumerate(added_vias):
        steps.append({"id": f"d3v{i+1}", "action": "pcb.via.create", "payload": {"x": v["x"], "y": v["y"], "holeDiameter": v["holeDiameter"], "diameter": v["diameter"], "net": v["net"]}})
    for i, l in enumerate(added_lines):
        steps.append({"id": f"d3l{i+1}", "action": "pcb.line.create", "payload": {"layer": l["layer"], "startX": l["startX"], "startY": l["startY"], "endX": l["endX"], "endY": l["endY"], "lineWidth": l["lineWidth"], "net": l["net"]}})

    outp = os.path.join(WORK_DIR, "v2_close_pass3_det.json")
    with open(outp, "w", encoding="utf-8") as f:
        json.dump({"version": 1, "meta": {"name": "v2_close_pass3_det", "doc": PCB_DOC}, "defaults": {"timeoutSec": 30, "retry": 1}, "steps": steps}, f, indent=2)
    print(f"Wrote v2_close_pass3_det.json, {len(steps)} total steps", flush=True)


if __name__ == "__main__":
    main()
