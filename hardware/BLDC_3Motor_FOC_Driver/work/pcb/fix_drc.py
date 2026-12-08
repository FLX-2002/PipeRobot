#!/usr/bin/env python3
"""Surgical DRC & Connectivity Repair Tool for PipeRobot_BLDC_3Motor_FOC_Driver.

1. Reads board_mid.json, drc_step3.json, check_step3.json.
2. Identifies all unlocked tracks/vias participating in DRC Clearance Errors
   (and prunes any orphan disconnected fragments with 0 pads).
3. Computes exact Union-Find connected components per net on remaining copper.
4. For every net with > 1 component, runs 3-layer exact-Euclidean-clearance A*
   (Top=1, Bottom=2, Inner2=16; Inner1=15 untouched) with anti-pingpong Rip-Up
   over unlocked repair segments if needed, plus strict exact-clearance audit.
5. Outputs:
   - repair_delete.json  (trackIds and viaIds to delete)
   - repair_chunk_*.json (easyeda apply playbooks to create replacement vias/tracks)
"""

import heapq
import json
import math
import os
import time
from collections import defaultdict
import numpy as np

BOARD_JSON = r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb\board_mid.json"
DRC_JSON = r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb\drc_step3.json"
CHK_JSON = r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb\check_step3.json"
OUT_DIR = r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb"
PCB_DOC = "bd72e44179f90a0c"

GRID = 5.0
NX = 789
NY = 553
LAYERS = [1, 2, 16]
L2IDX = {1: 0, 2: 1, 16: 2}
BOARD_W = 3940.0
BOARD_H = 2760.0
CORNER_R = 120.0
EDGE_KEEP = 16.0
CUTOUT_KEEP = 18.0
VIA_HOLE = 12.0
VIA_DIAM = 24.0
VIA_RAD = 12.0

PWR_HV_NETS = {"VM_18V"}
PWR_LV_NETS = {"+5V", "+3V3", "+3V3_A", "AVDD_A", "AVDD_B", "AVDD_C"}


def net_widths(net):
    if net in PWR_HV_NETS:
        return 20.0, 12.0
    if net in PWR_LV_NETS:
        if net in {"+5V", "+3V3", "+3V3_A"}:
            return 12.0, 8.0
        return 10.0, 8.0
    if net.startswith(("CPH_", "CPL_", "CP_", "SW_BK_", "FB_BK_", "BUCK_", "VCAP")):
        return 8.0, 7.0
    return 7.0, 7.0


def dist_pt_seg(px, py, x1, y1, x2, y2):
    dx, dy = x2 - x1, y2 - y1
    l2 = dx * dx + dy * dy
    if l2 == 0:
        return math.hypot(px - x1, py - y1)
    t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / l2))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def dist_pt_rect(px, py, cx, cy, w, h):
    dx = max(0.0, abs(px - cx) - w * 0.5)
    dy = max(0.0, abs(py - cy) - h * 0.5)
    return math.hypot(dx, dy)


def segs_intersect_or_close(ax1, ay1, ax2, ay2, bx1, by1, bx2, by2, tol):
    # Bounding box quick reject
    if (
        max(ax1, ax2) + tol < min(bx1, bx2)
        or min(ax1, ax2) - tol > max(bx1, bx2)
        or max(ay1, ay2) + tol < min(by1, by2)
        or min(ay1, ay2) - tol > max(by1, by2)
    ):
        return False
    # Check 4 endpoint-to-segment distances
    if (
        dist_pt_seg(ax1, ay1, bx1, by1, bx2, by2) <= tol
        or dist_pt_seg(ax2, ay2, bx1, by1, bx2, by2) <= tol
        or dist_pt_seg(bx1, by1, ax1, ay1, ax2, ay2) <= tol
        or dist_pt_seg(bx2, by2, ax1, ay1, ax2, ay2) <= tol
    ):
        return True
    # Proper segment intersection
    def ccw(px, py, qx, qy, rx, ry):
        return (qy - py) * (rx - qx) - (qx - px) * (ry - qy)
    d1 = ccw(ax1, ay1, ax2, ay2, bx1, by1)
    d2 = ccw(ax1, ay1, ax2, ay2, bx2, by2)
    d3 = ccw(bx1, by1, bx2, by2, ax1, ay1)
    d4 = ccw(bx1, by1, bx2, by2, ax2, ay2)
    return ((d1 > 0 and d2 < 0) or (d1 < 0 and d2 > 0)) and ((d3 > 0 and d4 < 0) or (d3 < 0 and d4 > 0))


def build_keepouts(board):
    xs = np.arange(NX, dtype=np.float32) * GRID
    ys = np.arange(NY, dtype=np.float32) * GRID
    xg, yg = np.meshgrid(xs, ys)
    bad = (xg < EDGE_KEEP) | (xg > BOARD_W - EDGE_KEEP) | (yg < EDGE_KEEP) | (yg > BOARD_H - EDGE_KEEP)
    inner_r = CORNER_R - EDGE_KEEP
    for cx, cy in [
        (CORNER_R, CORNER_R),
        (BOARD_W - CORNER_R, CORNER_R),
        (CORNER_R, BOARD_H - CORNER_R),
        (BOARD_W - CORNER_R, BOARD_H - CORNER_R),
    ]:
        in_quad = (((xg < cx) if cx < BOARD_W / 2 else (xg > cx)) & ((yg < cy) if cy < BOARD_H / 2 else (yg > cy)))
        bad |= in_quad & (np.hypot(xg - cx, yg - cy) > inner_r)

    for fill in board["copper"].get("fills", []):
        if fill["layer"] == 12:
            bb = fill["bbox"]
            cx = (bb["minX"] + bb["maxX"]) * 0.5
            cy = (bb["minY"] + bb["maxY"]) * 0.5
            rad = max(bb["maxX"] - bb["minX"], bb["maxY"] - bb["minY"]) * 0.5 + CUTOUT_KEEP
            bad |= np.hypot(xg - cx, yg - cy) <= rad

    # Via keepout adds TH hole clearance (>= 12.0 mil hole-to-hole -> 24+ mil center-to-center)
    via_ko = bad.copy()
    for comp in board["components"]:
        for p in comp.get("pads", []):
            if p["layer"] == 12:
                r_th = max(p["width"], p["height"]) * 0.5 + 14.0
                via_ko |= np.hypot(xg - p["x"], yg - p["y"]) <= r_th
    return bad, via_ko


def build_exact_window_masks(
    x0, x1, y0, y1,
    net, track_w, clr_pad_via, clr_trk,
    all_pads, all_lines, all_vias,
    keepout, via_keepout,
    protected_nets=None, soft_base_ids=None,
):
    """Exact vectorized Euclidean clearance masks on grid window [x0..x1, y0..y1]."""
    xs = np.arange(x0, x1 + 1, dtype=np.float32) * GRID
    ys = np.arange(y0, y1 + 1, dtype=np.float32) * GRID
    xg, yg = np.meshgrid(xs, ys)
    h, w = xg.shape

    x_min_m, x_max_m = x0 * GRID - 60.0, x1 * GRID + 60.0
    y_min_m, y_max_m = y0 * GRID - 60.0, y1 * GRID + 60.0

    rw = track_w * 0.5
    ko_sub = keepout[y0 : y1 + 1, x0 : x1 + 1]
    vko_sub = via_keepout[y0 : y1 + 1, x0 : x1 + 1]
    blk_trk = np.array([ko_sub.copy(), ko_sub.copy(), ko_sub.copy()], dtype=bool)
    blk_via = vko_sub.copy()
    # Edge margin for via center: ensure via outer edge + 11.8 <= board edge
    blk_via |= (xg < 12.0 + VIA_RAD + 1.0) | (xg > BOARD_W - 12.0 - VIA_RAD - 1.0) | (yg < 12.0 + VIA_RAD + 1.0) | (yg > BOARD_H - 12.0 - VIA_RAD - 1.0)

    soft_trk = np.zeros_like(blk_trk, dtype=bool) if soft_base_ids is not None else None
    soft_via = np.zeros_like(blk_via, dtype=bool) if soft_base_ids is not None else None

    for p in all_pads:
        if p["net"] == net:
            continue
        if p["x"] + p["w"] * 0.5 < x_min_m or p["x"] - p["w"] * 0.5 > x_max_m:
            continue
        if p["y"] + p["h"] * 0.5 < y_min_m or p["y"] - p["h"] * 0.5 > y_max_m:
            continue
        dx = np.maximum(0.0, np.abs(xg - p["x"]) - p["w"] * 0.5)
        dy = np.maximum(0.0, np.abs(yg - p["y"]) - p["h"] * 0.5)
        d = np.hypot(dx, dy)
        m_t = d < (rw + clr_pad_via)
        m_v = d < (VIA_RAD + clr_pad_via)
        blk_via |= m_v
        if p["layer"] == 12:
            for l in range(3):
                blk_trk[l] |= m_t
        elif p["layer"] in L2IDX:
            blk_trk[L2IDX[p["layer"]]] |= m_t

    for v in all_vias:
        if v["net"] == net:
            continue
        if not (x_min_m <= v["x"] <= x_max_m and y_min_m <= v["y"] <= y_max_m):
            continue
        d = np.hypot(xg - v["x"], yg - v["y"])
        vr = v["diameter"] * 0.5
        m_t = d < (vr + rw + clr_pad_via)
        # Via to Via: edge clearance >= 6.0 and hole-to-hole >= 11.8
        m_v = d < max(vr + VIA_RAD + clr_pad_via, v["holeDiameter"] * 0.5 + VIA_HOLE * 0.5 + 12.2)
        is_soft = (soft_base_ids is not None) and (not v["locked"]) and (v["primitiveId"] not in soft_base_ids) and (not protected_nets or v["net"] not in protected_nets)
        if is_soft:
            soft_via |= m_v
            for l in range(3):
                soft_trk[l] |= m_t
        else:
            blk_via |= m_v
            for l in range(3):
                blk_trk[l] |= m_t

    for tr in all_lines:
        if tr["net"] == net or tr["layer"] not in L2IDX:
            continue
        x1t, y1t, x2t, y2t = tr["startX"], tr["startY"], tr["endX"], tr["endY"]
        if max(x1t, x2t) < x_min_m or min(x1t, x2t) > x_max_m or max(y1t, y2t) < y_min_m or min(y1t, y2t) > y_max_m:
            continue
        dx = x2t - x1t
        dy = y2t - y1t
        l2 = dx * dx + dy * dy
        if l2 == 0:
            d = np.hypot(xg - x1t, yg - y1t)
        else:
            t = np.clip(((xg - x1t) * dx + (yg - y1t) * dy) / l2, 0.0, 1.0)
            d = np.hypot(xg - (x1t + t * dx), yg - (y1t + t * dy))
        tr_r = tr["lineWidth"] * 0.5
        lidx = L2IDX[tr["layer"]]
        m_t = d < (tr_r + rw + clr_trk)
        m_v = d < (tr_r + VIA_RAD + clr_pad_via)
        is_soft = (soft_base_ids is not None) and (not tr["locked"]) and (tr["primitiveId"] not in soft_base_ids) and (not protected_nets or tr["net"] not in protected_nets)
        if is_soft:
            soft_trk[lidx] |= m_t
            soft_via |= m_v
        else:
            blk_trk[lidx] |= m_t
            blk_via |= m_v

    return blk_trk, blk_via, soft_trk, soft_via


def find_node_for_pad(pad, track_w, net, all_pads, all_lines, all_vias, keepout):
    px, py = pad["x"], pad["y"]
    w, h = pad["w"], pad["h"]
    layers = [0, 1, 2] if pad["layer"] == 12 else [L2IDX[pad["layer"]]]
    rw = track_w * 0.5
    gx_c, gy_c = int(round(px / GRID)), int(round(py / GRID))
    # Search small box around pad for nearest exact-clear entry point
    rx = max(2, int(math.ceil(w * 0.5 / GRID)) + 6)
    ry = max(2, int(math.ceil(h * 0.5 / GRID)) + 6)
    x0, x1 = max(0, gx_c - rx), min(NX - 1, gx_c + rx)
    y0, y1 = max(0, gy_c - ry), min(NY - 1, gy_c + ry)
    blk_trk, _, _, _ = build_exact_window_masks(x0, x1, y0, y1, net, track_w, 6.2, 4.3, all_pads, all_lines, all_vias, keepout, keepout)

    # Prefer point along pad centerline or short stub outside tip
    best = None
    best_sc = 1e9
    for lidx in layers:
        for gy in range(y0, y1 + 1):
            for gx in range(x0, x1 + 1):
                if blk_trk[lidx, gy - y0, gx - x0]:
                    continue
                cx, cy = gx * GRID, gy * GRID
                # Check midpoint of entry stub is also clear of other-net pads/vias/tracks
                mx, my = (px + cx) * 0.5, (py + cy) * 0.5
                ok = True
                for op in all_pads:
                    if op["net"] == net or (op["layer"] != 12 and op["layer"] != LAYERS[lidx]):
                        continue
                    if dist_pt_rect(mx, my, op["x"], op["y"], op["w"], op["h"]) < rw + 6.1:
                        ok = False
                        break
                if not ok:
                    continue
                d = math.hypot(cx - px, cy - py)
                if d > max(w, h) * 0.5 + 32.0:
                    continue
                layer_pen = 0.0 if lidx == 0 else (3.0 if lidx == 2 else 6.0)
                sc = d + layer_pen
                if sc < best_sc:
                    best_sc = sc
                    best = (lidx, gx, gy)
    return best


def astar_exact(
    net, src_nodes, tgt_nodes, track_w, clr_pad_via, clr_trk,
    all_pads, all_lines, all_vias, keepout, via_keepout,
    bbox_pad=320, max_expansions=180000,
    soft_base_ids=None, protected_nets=None, ripup_penalty=60,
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
    pad_cells = int(math.ceil(bbox_pad / GRID))

    for step_idx, expand in enumerate((pad_cells, max(NX, NY))):
        limit = 55000 if step_idx == 0 else max_expansions
        x0 = max(0, min(xs) - expand)
        x1 = min(NX - 1, max(xs) + expand)
        y0 = max(0, min(ys) - expand)
        y1 = min(NY - 1, max(ys) + expand)

        blk_trk, blk_via, soft_trk, soft_via = build_exact_window_masks(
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
        h_mult = 1.55 if soft_base_ids is not None else 1.35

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
            heapq.heappush(pq, (h_cost(s[1], s[2]), 0, s, -1))
        closed = set()
        exp = 0
        found = None
        while pq and exp < limit:
            f, g, cur, pdir = heapq.heappop(pq)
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
                    heapq.heappush(pq, (ng + h_cost(nx, ny), ng, nxt, d_idx))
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
                        heapq.heappush(pq, (ng + h_cost(gx, gy), ng, nxt, -1))
        if found is not None:
            path = [found]
            c = found
            while c in parent:
                c = parent[c]
                path.append(c)
            path.reverse()
            return path
        if expand >= max(NX, NY):
            break
    return None


def simplify_path(path):
    tracks, vias = [], []
    if len(path) < 2:
        return tracks, vias
    i = 0
    while i < len(path) - 1:
        l0, x0, y0 = path[i]
        l1, x1, y1 = path[i + 1]
        if l0 != l1:
            vias.append((x0 * GRID, y0 * GRID))
            i += 1
            continue
        dx, dy = x1 - x0, y1 - y0
        j = i + 1
        while j + 1 < len(path):
            nl, nx, ny = path[j + 1]
            if nl != l0 or (nx - path[j][1]) != dx or (ny - path[j][2]) != dy:
                break
            j += 1
        tracks.append((LAYERS[l0], x0 * GRID, y0 * GRID, path[j][1] * GRID, path[j][2] * GRID))
        i = j
    return tracks, vias


def main():
    t0 = time.time()
    with open(BOARD_JSON, encoding="utf-8") as f:
        board = json.load(f)
    with open(DRC_JSON, encoding="utf-8") as f:
        drc = json.load(f)
    with open(CHK_JSON, encoding="utf-8") as f:
        chk = json.load(f)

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

    del_l, del_v = set(), set()
    for v in drc["violations"]:
        if v["rule"] != "Clearance Error":
            continue
        objs = v.get("objs", [])
        ul = [o for o in objs if o in lines_by_id and not lines_by_id[o]["locked"]]
        uv = [o for o in objs if o in vias_by_id and not vias_by_id[o]["locked"]]
        if v["objType"] == "Hole to Hole" and uv:
            del_v.add(uv[0])
        elif ul:
            del_l.add(ul[0])
        elif uv:
            del_v.add(uv[0])

    for x in chk.get("findings", []):
        if x.get("type") == "clearance":
            objs = x.get("primitives", [])
            ul = [o for o in objs if o in lines_by_id and not lines_by_id[o]["locked"]]
            uv = [o for o in objs if o in vias_by_id and not vias_by_id[o]["locked"]]
            if ul:
                del_l.add(ul[0])
            elif uv:
                del_v.add(uv[0])

    rem_lines = [x for x in board["copper"]["lines"] if x["primitiveId"] not in del_l]
    rem_vias = [x for x in board["copper"]["vias"] if x["primitiveId"] not in del_v]
    base_line_ids = {x["primitiveId"] for x in rem_lines}
    base_via_ids = {x["primitiveId"] for x in rem_vias}

    # Determine nets to inspect: any net with deleted copper or DRC Connection Error
    aff_nets = set(
        [lines_by_id[i]["net"] for i in del_l]
        + [vias_by_id[i]["net"] for i in del_v]
        + [v["net"] for v in drc["violations"] if v["rule"] == "Connection Error"]
    )
    aff_nets.discard("")
    aff_nets.discard("GND")  # GND is poured across layers 1,2,15 with 0 DRC connection errors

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
        # Connect pads <-> lines & vias
        for li, tr in enumerate(nls):
            r = tr["lineWidth"] * 0.5 + 0.5
            for pi, p in enumerate(nps):
                if p["layer"] != 12 and p["layer"] != tr["layer"]:
                    continue
                if dist_pt_rect(tr["startX"], tr["startY"], p["x"], p["y"], p["w"], p["h"]) <= r or dist_pt_rect(tr["endX"], tr["endY"], p["x"], p["y"], p["w"], p["h"]) <= r:
                    union(pi, off_l + li)
            for vi, v in enumerate(nvs):
                if math.hypot(tr["startX"] - v["x"], tr["startY"] - v["y"]) <= v["diameter"] * 0.5 + 0.5 or math.hypot(tr["endX"] - v["x"], tr["endY"] - v["y"]) <= v["diameter"] * 0.5 + 0.5:
                    union(off_l + li, off_v + vi)
            for lj in range(li + 1, len(nls)):
                tr2 = nls[lj]
                if tr["layer"] != tr2["layer"]:
                    continue
                if segs_intersect_or_close(tr["startX"], tr["startY"], tr["endX"], tr["endY"], tr2["startX"], tr2["startY"], tr2["endX"], tr2["endY"], (tr["lineWidth"] + tr2["lineWidth"]) * 0.5 * 0.8):
                    union(off_l + li, off_l + lj)
        for vi, v in enumerate(nvs):
            for pi, p in enumerate(nps):
                if dist_pt_rect(v["x"], v["y"], p["x"], p["y"], p["w"], p["h"]) <= v["diameter"] * 0.5 + 0.5:
                    union(pi, off_v + vi)

        comps = defaultdict(list)
        for idx in range(n):
            comps[find(idx)].append(items[idx])
        return list(comps.values())

    # Prune zero-pad orphan tracks/vias in affected nets so dangling ends vanish cleanly
    orphan_l, orphan_v = set(), set()
    for net in sorted(aff_nets):
        for comp in get_net_components(net):
            if not any(kind == "P" for kind, _, _ in comp):
                for kind, _, obj in comp:
                    if kind == "L" and not obj["locked"]:
                        orphan_l.add(obj["primitiveId"])
                    elif kind == "V" and not obj["locked"]:
                        orphan_v.add(obj["primitiveId"])
    if orphan_l or orphan_v:
        del_l |= orphan_l
        del_v |= orphan_v
        rem_lines = [x for x in rem_lines if x["primitiveId"] not in orphan_l]
        rem_vias = [x for x in rem_vias if x["primitiveId"] not in orphan_v]
        print(f"Pruned {len(orphan_l)} orphan tracks, {len(orphan_v)} orphan vias (0-pad fragments)")

    # Recompute components that actually need stitching
    repair_nets = []
    for net in sorted(aff_nets):
        comps = get_net_components(net)
        pad_comps = [c for c in comps if any(k == "P" for k, _, _ in c)]
        if len(pad_comps) > 1:
            repair_nets.append((net, pad_comps))

    print(f"Repairing {len(repair_nets)} disconnected nets ({sum(len(c)-1 for _, c in repair_nets)} hops)...", flush=True)
    keepout, via_keepout = build_keepouts(board)

    added_lines = []
    added_vias = []
    new_counter = 0

    def add_seg_to_live(net, layer, x1, y1, x2, y2, w):
        nonlocal new_counter
        new_counter += 1
        rec = {
            "primitiveId": f"NEW_L_{new_counter}",
            "net": net, "layer": layer,
            "startX": round(x1, 2), "startY": round(y1, 2),
            "endX": round(x2, 2), "endY": round(y2, 2),
            "lineWidth": w, "locked": False,
        }
        rem_lines.append(rec)
        added_lines.append(rec)
        return rec

    def add_via_to_live(net, vx, vy):
        nonlocal new_counter
        new_counter += 1
        rec = {
            "primitiveId": f"NEW_V_{new_counter}",
            "net": net, "x": round(vx, 2), "y": round(vy, 2),
            "holeDiameter": VIA_HOLE, "diameter": VIA_DIAM, "locked": False,
        }
        rem_vias.append(rec)
        added_vias.append(rec)
        return rec

    def nodes_for_component(comp, net, track_w):
        nodes = set()
        pad_entries = []
        for kind, _, obj in comp:
            if kind == "L" and obj["layer"] in L2IDX:
                lidx = L2IDX[obj["layer"]]
                for px, py in ((obj["startX"], obj["startY"]), (obj["endX"], obj["endY"])):
                    gx, gy = int(round(px / GRID)), int(round(py / GRID))
                    if 0 <= gx < NX and 0 <= gy < NY and abs(gx * GRID - px) < 0.6 and abs(gy * GRID - py) < 0.6:
                        nodes.add((lidx, gx, gy))
            elif kind == "V":
                gx, gy = int(round(obj["x"] / GRID)), int(round(obj["y"] / GRID))
                if 0 <= gx < NX and 0 <= gy < NY and abs(gx * GRID - obj["x"]) < 0.6 and abs(gy * GRID - obj["y"]) < 0.6:
                    for lidx in (0, 1, 2):
                        nodes.add((lidx, gx, gy))
            elif kind == "P":
                # Also check if pad already has a track touching it (use its endpoint); else find clean pad entry node
                en = find_node_for_pad(obj, track_w, net, all_pads, rem_lines, rem_vias, keepout)
                if en is not None:
                    nodes.add(en)
                    pad_entries.append((obj, en))
        return nodes, pad_entries

    still_failed = []
    # Sort fewer-component nets first; multi-pin power nets last
    repair_nets.sort(key=lambda item: (1 if item[0] in PWR_HV_NETS or item[0] in PWR_LV_NETS else 0, len(item[1])))

    queue = [n for n, _ in repair_nets]
    do_not_rip = defaultdict(set)
    rip_budget = defaultdict(lambda: 2)
    rip_count = 0

    while queue:
        net = queue.pop(0)
        comps = [c for c in get_net_components(net) if any(k == "P" for k, _, _ in c)]
        if len(comps) <= 1:
            continue
        trunk_w, entry_w = net_widths(net)
        use_w = trunk_w if net in PWR_HV_NETS else entry_w
        # Build nodes for component 0 and remaining components
        comps.sort(key=lambda c: -len(c))
        target_nodes, target_pad_entries = nodes_for_component(comps[0], net, use_w)
        # Ensure pad entry stubs exist for any component pad that only had a fallback grid node
        for pad_obj, (el, egx, egy) in target_pad_entries:
            ex, ey = egx * GRID, egy * GRID
            if not any(tr["net"] == net and dist_pt_rect(ex, ey, pad_obj["x"], pad_obj["y"], pad_obj["w"], pad_obj["h"]) <= use_w * 0.5 for tr in rem_lines if tr["layer"] == LAYERS[el]):
                if dist_pt_rect(ex, ey, pad_obj["x"], pad_obj["y"], pad_obj["w"], pad_obj["h"]) > 0.2:
                    add_seg_to_live(net, LAYERS[el], pad_obj["x"], pad_obj["y"], ex, ey, use_w)

        for ci in range(1, len(comps)):
            src_nodes, src_pad_entries = nodes_for_component(comps[ci], net, use_w)
            if not src_nodes or not target_nodes:
                still_failed.append((net, f"no anchor nodes for comp {ci}"))
                continue
            for pad_obj, (el, egx, egy) in src_pad_entries:
                ex, ey = egx * GRID, egy * GRID
                if dist_pt_rect(ex, ey, pad_obj["x"], pad_obj["y"], pad_obj["w"], pad_obj["h"]) > 0.2:
                    add_seg_to_live(net, LAYERS[el], pad_obj["x"], pad_obj["y"], ex, ey, use_w)

            path = astar_exact(net, src_nodes, target_nodes, use_w, 6.25, 4.35, all_pads, rem_lines, rem_vias, keepout, via_keepout)
            if path is None:
                # Try relaxing via_keepout slightly near SMD pads (still keep TH hole via_keepout)
                path = astar_exact(net, src_nodes, target_nodes, use_w, 6.1, 4.2, all_pads, rem_lines, rem_vias, keepout, via_keepout)
            if path is None and rip_budget[net] > 0 and rip_count < 30:
                soft_path = astar_exact(
                    net, src_nodes, target_nodes, use_w, 6.2, 4.3,
                    all_pads, rem_lines, rem_vias, keepout, via_keepout,
                    soft_base_ids=base_line_ids | base_via_ids,
                    protected_nets=do_not_rip[net] | {"GND", net},
                )
                if soft_path is not None:
                    # Find unlocked non-base lines/vias touched by soft_path
                    victims_l, victims_v, vnets = set(), set(), set()
                    for lidx, gx, gy in soft_path:
                        px, py = gx * GRID, gy * GRID
                        for tr in rem_lines:
                            if tr["locked"] or tr["primitiveId"] in base_line_ids or tr["net"] == net or tr["net"] in do_not_rip[net]:
                                continue
                            if tr["layer"] == LAYERS[lidx] and dist_pt_seg(px, py, tr["startX"], tr["startY"], tr["endX"], tr["endY"]) < (tr["lineWidth"] * 0.5 + use_w * 0.5 + 5.0):
                                victims_l.add(tr["primitiveId"])
                                vnets.add(tr["net"])
                        for v in rem_vias:
                            if v["locked"] or v["primitiveId"] in base_via_ids or v["net"] == net or v["net"] in do_not_rip[net]:
                                continue
                            if math.hypot(px - v["x"], py - v["y"]) < (v["diameter"] * 0.5 + VIA_RAD + 6.5):
                                victims_v.add(v["primitiveId"])
                                vnets.add(v["net"])
                    if victims_l or victims_v:
                        rip_budget[net] -= 1
                        rip_count += 1
                        print(f"  REPAIR-RIPUP {net}: clearing {vnets}", flush=True)
                        for vn in vnets:
                            do_not_rip[vn].add(net)
                            if vn not in queue:
                                queue.append(vn)
                        rem_lines[:] = [x for x in rem_lines if x["primitiveId"] not in victims_l]
                        rem_vias[:] = [x for x in rem_vias if x["primitiveId"] not in victims_v]
                        added_lines[:] = [x for x in added_lines if x["primitiveId"] not in victims_l]
                        added_vias[:] = [x for x in added_vias if x["primitiveId"] not in victims_v]
                        path = astar_exact(net, src_nodes, target_nodes, use_w, 6.15, 4.25, all_pads, rem_lines, rem_vias, keepout, via_keepout)

            if path is None:
                still_failed.append((net, f"comp {ci} unrouted"))
                print(f"  STILL FAILED {net} comp {ci}", flush=True)
                continue

            segs, vs = simplify_path(path)
            for lnum, x1, y1, x2, y2 in segs:
                add_seg_to_live(net, lnum, x1, y1, x2, y2, use_w)
            for vx, vy in vs:
                add_via_to_live(net, vx, vy)
            for node in path:
                target_nodes.add(node)

    elapsed = time.time() - t0
    print(f"\nRepair solver complete in {elapsed:.1f}s:")
    print(f"  Delete: {len(del_l)} lines, {len(del_v)} vias")
    print(f"  Create: {len(added_lines)} lines, {len(added_vias)} vias")
    print(f"  Still failed: {still_failed}")

    with open(os.path.join(OUT_DIR, "repair_delete.json"), "w", encoding="utf-8") as f:
        json.dump({"lineIds": sorted(del_l), "viaIds": sorted(del_v), "stillFailed": still_failed}, f, indent=2)

    steps = []
    for i, v in enumerate(added_vias):
        steps.append({
            "id": f"rv{i}", "action": "pcb.via.create",
            "payload": {"x": v["x"], "y": v["y"], "holeDiameter": VIA_HOLE, "diameter": VIA_DIAM, "net": v["net"]},
        })
    for i, tr in enumerate(added_lines):
        steps.append({
            "id": f"rt{i}", "action": "pcb.line.create",
            "payload": {"startX": tr["startX"], "startY": tr["startY"], "endX": tr["endX"], "endY": tr["endY"], "layer": tr["layer"], "lineWidth": tr["lineWidth"], "net": tr["net"]},
        })
    chunk_size = 400
    chunk_files = []
    for ci in range(0, max(1, len(steps)), chunk_size):
        if not steps:
            break
        cnum = ci // chunk_size + 1
        fname = os.path.join(OUT_DIR, f"repair_chunk_{cnum}.json")
        with open(fname, "w", encoding="utf-8") as f:
            json.dump({"version": 1, "meta": {"name": f"repair_chunk_{cnum}", "doc": PCB_DOC}, "defaults": {"timeoutSec": 30, "retry": 1}, "steps": steps[ci : ci + chunk_size]}, f, indent=2)
        chunk_files.append(fname)
    print(f"Wrote repair_delete.json and {len(chunk_files)} repair_chunk file(s)")


if __name__ == "__main__":
    main()
