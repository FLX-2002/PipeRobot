#!/usr/bin/env python3
"""Final Stage D DRC closure script:
1. Removes 1 via per overlapping GND Hole-to-Hole pair (0 Clearance Errors).
2. Cleans dangling-end lines & truly dead-end signal single-layer vias safely.
3. Connects all remaining disconnected GND SMD pads (U7.35 -> EPAD, U1 cavity, off-pad via / L1+L2 A*).
4. Routes every disconnected +3V3 island independently & closes all remaining signal nets
   with local Stage-D soft rip-up + immediate re-route (Stage C nets & pours stay sacred).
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
BOARD_IN = os.path.join(WORK_DIR, "board_live_check.json")
DRC_IN = os.path.join(WORK_DIR, "drc_after_rebuild.json")
CHK_IN = os.path.join(WORK_DIR, "check_closed.json")
PCB_DOC = "bd72e44179f90a0c"

# 1 via from each of the 3 GND Hole-to-Hole pairs
DEL_OVERLAP_VIAS = {
    "a4245097e12130db",  # pair with 428b3580ba8cf558 at (1580, 1850)
    "0961750af50a0d33",  # pair with 9e1677de42841aec at (2860, 1135)
    "013a4b2802591a93",  # pair with ae173af92f752d1d at (2930, 1065)
}

STAGE_C_NET_PREFIXES = (
    "MOT_", "FB_BK", "SW_BK", "CPL", "CPH", "CP_",
)
PROT_NETS = {
    "VM_18V", "+5V", "BUCK_SW", "CANH", "CANL", "HSE_IN", "HSE_OUT", "GND",
}


def is_protected_net(net):
    return net in PROT_NETS or net.startswith(STAGE_C_NET_PREFIXES)


def is_in_pour3(x, y):
    return (480 <= x <= 1390 and 1220 <= y <= 2720) or (1390 <= x <= 1610 and 1380 <= y <= 2720) or (1610 <= x <= 2180 and 680 <= y <= 2720)


def find_strict_via(cx, cy, net, all_pads, all_lines, all_vias, via_ko, radii=(22.0, 28.0, 35.0, 44.0, 56.0, 72.0, 90.0)):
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
            if any(fd.dist_pt_rect(vx, vy, p["x"], p["y"], p["w"], p["h"]) < 18.8 for p in all_pads):
                continue
            if any(math.hypot(vx - v["x"], vy - v["y"]) < 31.6 for v in all_vias):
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

    orig_line_ids = {l["primitiveId"] for l in brd["copper"]["lines"]}
    orig_via_ids = {v["primitiveId"] for v in brd["copper"]["vias"]}

    del_orig_l = set()
    del_orig_v = set(DEL_OVERLAP_VIAS)

    rem_lines = [dict(x) for x in brd["copper"]["lines"]]
    rem_vias = [dict(x) for x in brd["copper"]["vias"] if x["primitiveId"] not in del_orig_v]

    def get_comps(net, lines_src=None, vias_src=None):
        nls = [x for x in (lines_src if lines_src is not None else rem_lines) if x["net"] == net]
        nvs = [x for x in (vias_src if vias_src is not None else rem_vias) if x["net"] == net]
        nps = pads_by_net[net]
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
                if (p["layer"] == 12 or p["layer"] == tr["layer"]) and (
                    fd.dist_pt_rect(tr["startX"], tr["startY"], p["x"], p["y"], p["w"], p["h"]) <= r
                    or fd.dist_pt_rect(tr["endX"], tr["endY"], p["x"], p["y"], p["w"], p["h"]) <= r
                ):
                    uni(pi, ol + li)
            for vi, v in enumerate(nvs):
                if math.hypot(tr["startX"] - v["x"], tr["startY"] - v["y"]) <= v["diameter"] * 0.5 + 0.5 or math.hypot(tr["endX"] - v["x"], tr["endY"] - v["y"]) <= v["diameter"] * 0.5 + 0.5:
                    uni(ol + li, ov + vi)
            for lj in range(li + 1, len(nls)):
                tr2 = nls[lj]
                if tr["layer"] == tr2["layer"] and fd.segs_intersect_or_close(
                    tr["startX"], tr["startY"], tr["endX"], tr["endY"],
                    tr2["startX"], tr2["startY"], tr2["endX"], tr2["endY"],
                    (tr["lineWidth"] + tr2["lineWidth"]) * 0.5 * 0.85,
                ):
                    uni(ol + li, ol + lj)
        for vi, v in enumerate(nvs):
            for pi, p in enumerate(nps):
                if fd.dist_pt_rect(v["x"], v["y"], p["x"], p["y"], p["w"], p["h"]) <= v["diameter"] * 0.5 + 0.5:
                    uni(pi, ov + vi)
        comps = defaultdict(list)
        for idx in range(len(items)):
            comps[find(idx)].append(items[idx])
        return [c for c in comps.values() if any(k == "P" for k, _, _ in c)]

    # Safe dangling-end cleanup: remove iteratively if safe (or if net is already in DRC open list)
    drc_open_nets = set()
    bad_gnd_pids = set()
    bad_3v3_objs = set()
    for v in drc.get("violations", []):
        if v.get("rule") == "Connection Error":
            net = v.get("net")
            if net:
                drc_open_nets.add(net)
            if net == "GND" and v.get("objType") == "SMD Pad":
                bad_gnd_pids.update(v.get("objs", []))
            elif net == "+3V3":
                bad_3v3_objs.update(v.get("objs", []))

    print(f"Initial DRC open nets: {sorted(drc_open_nets)}, bad GND SMD pads: {len(bad_gnd_pids)}, bad +3V3 objs: {len(bad_3v3_objs)}", flush=True)

    # Iteratively prune true dangling lines (keep already-good nets connected!)
    dangle_ids = [f["primitives"][0] for f in chk.get("findings", []) if f.get("type") == "dangling-end" and f.get("primitives")]
    for pid in dangle_ids:
        tr = next((l for l in rem_lines if l["primitiveId"] == pid), None)
        if not tr or tr.get("locked"):
            continue
        net = tr["net"]
        test_lines = [l for l in rem_lines if l["primitiveId"] != pid]
        if net in drc_open_nets or len(get_comps(net, test_lines, rem_vias)) <= 1:
            rem_lines = test_lines
            del_orig_l.add(pid)
            print(f"  Pruned dangling line {pid} ({net})", flush=True)

    # Prune signal single-layer-vias when safe or zero-touch
    sv_ids = [
        f["primitives"][0]
        for f in chk.get("findings", [])
        if f.get("type") == "single-layer-via" and f.get("net") not in ("GND", "+3V3", "+5V", "VM_18V") and f.get("primitives")
    ]
    for vid in sv_ids:
        v = next((x for x in rem_vias if x["primitiveId"] == vid), None)
        if not v or v.get("locked"):
            continue
        net = v["net"]
        test_vias = [x for x in rem_vias if x["primitiveId"] != vid]
        # Also remove any stub lines that end ONLY at this via if net in drc_open_nets
        if len(get_comps(net, rem_lines, test_vias)) <= 1 or net in drc_open_nets:
            rem_vias = test_vias
            del_orig_v.add(vid)
            print(f"  Pruned single-layer via {vid} ({net})", flush=True)

    # Prune any lines now dangling after deleting those vias on open nets
    for l in list(rem_lines):
        if l.get("locked") or l["net"] not in drc_open_nets or l["net"] in ("GND", "+3V3"):
            continue
        # If line endpoint touches a deleted via and nothing else on same net/layer, prune it
        for pid_v in del_orig_v:
            orig_v = next((x for x in brd["copper"]["vias"] if x["primitiveId"] == pid_v), None)
            if not orig_v or orig_v["net"] != l["net"]:
                continue
            if math.hypot(l["startX"] - orig_v["x"], l["startY"] - orig_v["y"]) < 1.5 or math.hypot(l["endX"] - orig_v["x"], l["endY"] - orig_v["y"]) < 1.5:
                rem_lines = [x for x in rem_lines if x["primitiveId"] != l["primitiveId"]]
                del_orig_l.add(l["primitiveId"])
                break

    _, via_ko, layer_ko = rb.build_stage_d_keepouts(brd)

    # Vectorized strict via-to-via spacing override (31.6 mil) + fast adaptive A* wrapper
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
            win_steps = ((25, 12000), (65, 35000))
            h_base = 1.85
        elif span <= 140:
            win_steps = ((35, 30000), (95, 75000))
            h_base = 1.95
        else:
            win_steps = ((45, 70000), (130, 180000))
            h_base = 2.15
        MOVES = [(1, 0, 5), (-1, 0, 5), (0, 1, 5), (0, -1, 5), (1, 1, 7), (1, -1, 7), (-1, 1, 7), (-1, -1, 7)]
        VIA_COST = 22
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

    added_lines = []
    added_vias = []
    cnt = 0
    displaced_nets = []

    def add_seg(net, layer, x1, y1, x2, y2, w):
        nonlocal cnt
        if math.hypot(x2 - x1, y2 - y1) < 0.2:
            return None
        cnt += 1
        rec = {
            "primitiveId": f"CFL_{cnt}", "net": net, "layer": layer,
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
            "primitiveId": f"CFV_{cnt}", "net": net,
            "x": round(vx, 2), "y": round(vy, 2),
            "holeDiameter": fd.VIA_HOLE, "diameter": fd.VIA_DIAM, "locked": False,
        }
        rem_vias.append(rec)
        added_vias.append(rec)
        return rec

    def evict_collisions(new_segs, new_vs, own_net, tw):
        ev_l, ev_v = set(), set()
        rw = tw * 0.5
        for lnum, x1, y1, x2, y2 in new_segs:
            for o in rem_lines:
                if o["net"] != own_net and o["layer"] == lnum and not o.get("locked") and o["primitiveId"] not in base_protected_ids and not is_protected_net(o["net"]):
                    if fd.segs_intersect_or_close(x1, y1, x2, y2, o["startX"], o["startY"], o["endX"], o["endY"], rw + o["lineWidth"] * 0.5 + 5.9):
                        ev_l.add(o["primitiveId"])
                        if o["net"] not in displaced_nets:
                            displaced_nets.append(o["net"])
            for v in rem_vias:
                if v["net"] != own_net and not v.get("locked") and v["primitiveId"] not in base_protected_ids and not is_protected_net(v["net"]):
                    if fd.dist_pt_seg(v["x"], v["y"], x1, y1, x2, y2) < rw + v["diameter"] * 0.5 + 6.4:
                        ev_v.add(v["primitiveId"])
                        if v["net"] not in displaced_nets:
                            displaced_nets.append(v["net"])
        for vx, vy in new_vs:
            for o in rem_lines:
                if o["net"] != own_net and not o.get("locked") and o["primitiveId"] not in base_protected_ids and not is_protected_net(o["net"]):
                    if fd.dist_pt_seg(vx, vy, o["startX"], o["startY"], o["endX"], o["endY"]) < fd.VIA_RAD + o["lineWidth"] * 0.5 + 6.4:
                        ev_l.add(o["primitiveId"])
                        if o["net"] not in displaced_nets:
                            displaced_nets.append(o["net"])
            for v in rem_vias:
                if v["net"] != own_net and not v.get("locked") and v["primitiveId"] not in base_protected_ids and not is_protected_net(v["net"]):
                    if math.hypot(vx - v["x"], vy - v["y"]) < 31.6:
                        ev_v.add(v["primitiveId"])
                        if v["net"] not in displaced_nets:
                            displaced_nets.append(v["net"])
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

    # Build exclusion set (IDs that must NEVER be soft-ripped): Stage C + EPAD vias + POUR3 +3V3 vias + GND copper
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

    def collect_strict_vias(cx, cy, net, allow_soft_line=False, radii=(25.0, 35.0, 45.0, 60.0, 80.0, 100.0)):
        out = []
        seen = set()
        for r in radii:
            for deg in range(0, 360, 20):
                rad = math.radians(deg)
                vx = round((cx + r * math.cos(rad)) / fd.GRID) * fd.GRID
                vy = round((cy + r * math.sin(rad)) / fd.GRID) * fd.GRID
                if (vx, vy) in seen or vx < 30 or vx > fd.BOARD_W - 30 or vy < 30 or vy > fd.BOARD_H - 30:
                    continue
                seen.add((vx, vy))
                gx, gy = int(round(vx / fd.GRID)), int(round(vy / fd.GRID))
                if via_ko[gy, gx]:
                    continue
                if any(fd.dist_pt_rect(vx, vy, p["x"], p["y"], p["w"], p["h"]) < 18.8 for p in all_pads):
                    continue
                if any(math.hypot(vx - v["x"], vy - v["y"]) < 31.6 for v in rem_vias):
                    continue
                bad_line = False
                for tr in rem_lines:
                    if tr["net"] == net:
                        continue
                    if fd.dist_pt_seg(vx, vy, tr["startX"], tr["startY"], tr["endX"], tr["endY"]) < tr["lineWidth"] * 0.5 + 12.01 + 6.8:
                        if not allow_soft_line or tr.get("locked") or is_protected_net(tr["net"]):
                            bad_line = True
                            break
                if not bad_line:
                    out.append((r, vx, vy))
        out.sort(key=lambda x: x[0])
        return [(vx, vy) for _, vx, vy in out[:12]]

    # Step A: Connect remaining disconnected GND SMD pads
    for drv in ("U5", "U6", "U7"):
        ep = pad_by_dp[(drv, "41")]
        for pin in ("2", "4", "15", "18", "24", "26", "35"):
            p = pad_by_dp[(drv, pin)]
            if p["primitiveId"] not in bad_gnd_pids:
                continue
            if pin in ("2", "4"):
                tx, ty = p["x"], ep["y"] - ep["h"] * 0.5 + 10.0
            elif pin in ("24", "26"):
                tx, ty = p["x"], ep["y"] + ep["h"] * 0.5 - 10.0
            elif pin in ("15", "18"):
                tx, ty = ep["x"] + ep["w"] * 0.5 - 10.0, p["y"]
            else:
                tx, ty = ep["x"] - ep["w"] * 0.5 + 10.0, p["y"]
            add_seg("GND", 1, p["x"], p["y"], tx, ty, 8.0)
            bad_gnd_pids.discard(p["primitiveId"])
            print(f"  Connected {drv}.{pin} GND directly to EPAD", flush=True)

    good_gnd_anchors = set()
    for v in rem_vias:
        if v["net"] == "GND":
            gx, gy = int(round(v["x"] / fd.GRID)), int(round(v["y"] / fd.GRID))
            if 0 <= gx < fd.NX and 0 <= gy < fd.NY:
                good_gnd_anchors.add((0, gx, gy))
                good_gnd_anchors.add((1, gx, gy))
    for p in pads_by_net["GND"]:
        if p["primitiveId"] not in bad_gnd_pids and p["layer"] in (1, 12):
            gx, gy = int(round(p["x"] / fd.GRID)), int(round(p["y"] / fd.GRID))
            if 0 <= gx < fd.NX and 0 <= gy < fd.NY:
                good_gnd_anchors.add((0, gx, gy))

    still_gnd_fail = []
    for pid in sorted(bad_gnd_pids, key=lambda i: (pad_by_pid[i]["des"], pad_by_pid[i]["pin"])):
        p = pad_by_pid[pid]
        done = False
        if p["des"] == "U1":
            if p["w"] > p["h"]:
                ix = p["x"] + (60.0 if p["x"] < 1400.0 else -60.0)
                iy = p["y"]
            else:
                ix = p["x"]
                iy = p["y"] + (60.0 if p["y"] < 1924.0 else -60.0)
            pos = find_strict_via(ix, iy, "GND", all_pads, rem_lines, rem_vias, via_ko, radii=(0.0, 10.0, 20.0, 35.0, 50.0, 75.0))
            if pos and rb.stub_is_clear(p["x"], p["y"], pos[0], pos[1], 8.0, "GND", 1, all_pads, rem_lines, rem_vias):
                add_via("GND", pos[0], pos[1])
                add_seg("GND", 1, p["x"], p["y"], pos[0], pos[1], 8.0)
                gx, gy = int(round(pos[0] / fd.GRID)), int(round(pos[1] / fd.GRID))
                good_gnd_anchors.add((0, gx, gy))
                good_gnd_anchors.add((1, gx, gy))
                done = True
                print(f"  Connected U1.{p['pin']} GND via cavity via {pos}", flush=True)
        if not done:
            pos = find_strict_via(p["x"], p["y"], "GND", all_pads, rem_lines, rem_vias, via_ko, radii=(22.0, 28.0, 35.0, 45.0, 58.0, 75.0, 95.0))
            if pos and rb.stub_is_clear(p["x"], p["y"], pos[0], pos[1], 10.0, "GND", 1, all_pads, rem_lines, rem_vias):
                add_via("GND", pos[0], pos[1])
                add_seg("GND", 1, p["x"], p["y"], pos[0], pos[1], 10.0)
                gx, gy = int(round(pos[0] / fd.GRID)), int(round(pos[1] / fd.GRID))
                good_gnd_anchors.add((0, gx, gy))
                good_gnd_anchors.add((1, gx, gy))
                done = True
                print(f"  Connected {p['des']}.{p['pin']} GND via off-pad via {pos}", flush=True)
        if not done:
            # Try A* to existing good GND anchors OR clean candidate off-pad via spots!
            for use_rip in (False, True):
                if done:
                    break
                soft_ids = base_protected_ids if use_rip else None
                cand_vias = collect_strict_vias(p["x"], p["y"], "GND", allow_soft_line=use_rip)
                cand_nodes = {}
                for vx, vy in cand_vias:
                    gx, gy = int(round(vx / fd.GRID)), int(round(vy / fd.GRID))
                    for li in (0, 1):
                        cand_nodes[(li, gx, gy)] = (vx, vy)
                for tw in (8.0, 6.2):
                    na = rb.find_pad_entry(p, tw, "GND", all_pads, rem_lines, rem_vias, layer_ko, via_ko)
                    if not na and use_rip:
                        gx, gy = int(round(p["x"] / fd.GRID)), int(round(p["y"] / fd.GRID))
                        na = [(0, gx, gy)]
                    if not na:
                        continue
                    nb_list = sorted(good_gnd_anchors, key=lambda nd: math.hypot(nd[1] * fd.GRID - p["x"], nd[2] * fd.GRID - p["y"]))[:16]
                    nb = set(nb_list) | set(cand_nodes.keys())
                    path = fast_astar_d(
                        "GND", na, nb, tw, 6.0, 5.0,
                        soft_base_ids=soft_ids, protected_nets=PROT_NETS, ripup_penalty=35, allow_l16=False,
                    )
                    if path:
                        trks, vs = fd.simplify_path(path)
                        l0, gx0, gy0 = path[0]
                        new_segs = [(fd.LAYERS[l0], p["x"], p["y"], gx0 * fd.GRID, gy0 * fd.GRID)] + trks
                        end_nd = path[-1]
                        if end_nd in cand_nodes:
                            vs = list(vs) + [cand_nodes[end_nd]]
                        if use_rip:
                            evict_collisions(new_segs, vs, "GND", tw)
                        for lnum, x1, y1, x2, y2 in new_segs:
                            add_seg("GND", lnum, x1, y1, x2, y2, tw)
                        for vx, vy in vs:
                            add_via("GND", vx, vy)
                            gx, gy = int(round(vx / fd.GRID)), int(round(vy / fd.GRID))
                            good_gnd_anchors.add((0, gx, gy))
                            good_gnd_anchors.add((1, gx, gy))
                        done = True
                        print(f"  Connected {p['des']}.{p['pin']} GND via {'soft-' if use_rip else ''}A* (w={tw}, end={'newVia' if end_nd in cand_nodes else 'anchor'})", flush=True)
                        break
        if not done:
            still_gnd_fail.append((p["des"], p["pin"]))
    print(f"GND pads finished: remaining failed = {still_gnd_fail}", flush=True)

    # Helper to route all disconnected components of a net WITHOUT aborting on a single blocked island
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
            elif k == "P":
                pads_in.append(o)
        if ref_x is not None and len(pads_in) > 6:
            pads_in = sorted(pads_in, key=lambda o: math.hypot(o["x"] - ref_x, o["y"] - ref_y))[:6]
        for o in pads_in:
            ns.update(rb.find_pad_entry(o, tw, net, all_pads, rem_lines, rem_vias, layer_ko, via_ko))
        return ns

    def route_net_resilient(net, allow16=True, allow_ripup=True):
        comps = get_comps(net)
        if net == "+3V3":
            master = []
            others = []
            for c in comps:
                has_p3_via = any((k == "V" and is_in_pour3(o["x"], o["y"])) or (k == "P" and o["layer"] == 12 and is_in_pour3(o["x"], o["y"])) for k, _, o in c)
                has_bad = any(o["primitiveId"] in bad_3v3_objs for k, _, o in c if k in ("P", "V"))
                if has_p3_via and not has_bad:
                    master.extend(c)
                else:
                    others.append(c)
            if not master:
                master = others.pop(0) if others else []
            good_p3_vias = [v for v in rem_vias if v["net"] == "+3V3" and is_in_pour3(v["x"], v["y"]) and v["primitiveId"] not in bad_3v3_objs]
            for gv in good_p3_vias:
                if not any(k == "V" and o["primitiveId"] == gv["primitiveId"] for k, _, o in master):
                    master.append(("V", -1, gv))
            comps = [master] + others

        if len(comps) <= 1:
            return []

        base_tw = rb.net_width(net)
        min_tw = 8.0 if net == "+3V3" else 6.2
        schedule = [
            (base_tw, False, False),
            (base_tw, allow16, False),
            (min_tw, allow16, False),
        ]
        if allow_ripup:
            schedule.append((min_tw, allow16, True))

        # Greedy closest-pair merge; cap total failed pair attempts per net to avoid combinatorial hang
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
                        net, na, nb, tw, 6.0, 5.0,
                        soft_base_ids=soft_ids, protected_nets=PROT_NETS, ripup_penalty=40, allow_l16=use16,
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
                            seg = add_seg(net, lnum, x1, y1, x2, y2, tw)
                            if seg:
                                c_i.append(("L", -1, seg))
                        for vx, vy in vs:
                            vi = add_via(net, vx, vy)
                            c_i.append(("V", -1, vi))
                        comps[i] = c_i + c_j
                        comps.pop(j)
                        blocked_pairs.clear()
                        routed = True
                        merged = True
                        if net == "+3V3":
                            print(f"    +3V3 merged d={d_pair:.0f}, rem_comps={len(comps)}", flush=True)
                        break
                if routed:
                    break
                blocked_pairs.add((i, j))
                if i != 0:
                    fail_counts[id(c_i)] += 1
                fail_counts[id(c_j)] += 1
                if net == "+3V3":
                    print(f"    +3V3 pair fail ({i},{j}) d={d_pair:.0f}", flush=True)
            if not merged:
                break
        if len(comps) <= 1:
            return []
        return [f"{o['des']}.{o['pin']}" for c in comps[1:] for k, _, o in c if k == "P"]

    # Step B: Route remaining signal nets first (so signals get best escapes near U1/U6/J*), then +3V3, then displaced nets!
    target_nets = sorted(n for n in drc_open_nets if n not in ("GND", "+3V3"))
    print("Closing signal nets:", target_nets, flush=True)
    open_after = {}
    for n in target_nets:
        f = route_net_resilient(n, allow16=True, allow_ripup=True)
        print(f"  signal {n}: {'OK' if not f else 'FAIL ' + str(f)}", flush=True)
        if f:
            open_after[n] = f

    if "+3V3" in drc_open_nets:
        f3 = route_net_resilient("+3V3", allow16=True, allow_ripup=True)
        print(f"  power +3V3: {'OK' if not f3 else 'FAIL ' + str(f3)}", flush=True)
        if f3:
            open_after["+3V3"] = f3

    # Re-route any nets evicted by local soft rip-up!
    iters = 0
    while displaced_nets and iters < 30:
        iters += 1
        dn = displaced_nets.pop(0)
        if dn == "GND":
            continue
        f = route_net_resilient(dn, allow16=True, allow_ripup=True)
        print(f"  reroute displaced {dn}: {'OK' if not f else 'FAIL ' + str(f)}", flush=True)
        if f:
            open_after[dn] = f
        elif dn in open_after:
            del open_after[dn]

    # Exact offline DRC clearance check on all new + existing copper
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

    # Verify ZERO L15 lines
    l15_cnt = sum(1 for l in rem_lines if l["layer"] == 15)
    print(
        f"FINAL CHECK: {len(errs)} clearance errs, l15_lines={l15_cnt}, gnd_fail={still_gnd_fail}, "
        f"open_after={open_after}, del_L={len(del_orig_l)}, del_V={len(del_orig_v)}, "
        f"add_L={len(added_lines)}, add_V={len(added_vias)} in {time.time()-t0:.1f}s",
        flush=True,
    )
    if errs:
        print("  sample errs:", errs[:12], flush=True)

    steps = []
    del_ids = sorted(del_orig_l | del_orig_v)
    if del_ids:
        steps.append({"id": "del_bad", "action": "pcb.route.delete", "payload": {"primitiveIds": del_ids}})
    for i, v in enumerate(added_vias):
        steps.append({"id": f"cfv{i+1}", "action": "pcb.via.create", "payload": {"x": v["x"], "y": v["y"], "holeDiameter": v["holeDiameter"], "diameter": v["diameter"], "net": v["net"]}})
    for i, l in enumerate(added_lines):
        steps.append({"id": f"cfl{i+1}", "action": "pcb.line.create", "payload": {"layer": l["layer"], "startX": l["startX"], "startY": l["startY"], "endX": l["endX"], "endY": l["endY"], "lineWidth": l["lineWidth"], "net": l["net"]}})

    chunk_sz = 350
    num_chunks = max(1, (len(steps) + chunk_sz - 1) // chunk_sz)
    for ci in range(0, max(1, len(steps)), chunk_sz):
        outp = os.path.join(WORK_DIR, f"v2_close_final_{ci//chunk_sz + 1}.json")
        with open(outp, "w", encoding="utf-8") as f:
            json.dump({"version": 1, "meta": {"name": f"v2_close_final_{ci//chunk_sz + 1}", "doc": PCB_DOC}, "defaults": {"timeoutSec": 30, "retry": 1}, "steps": steps[ci : ci + chunk_sz]}, f, indent=2)
    print(f"Wrote {num_chunks} playbook chunk(s), {len(steps)} total steps", flush=True)


if __name__ == "__main__":
    main()
