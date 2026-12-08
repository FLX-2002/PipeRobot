#!/usr/bin/env python3
"""Offline 3-layer A* PCB router for PipeRobot_BLDC_3Motor_FOC_Driver.

Routes all unrouted >=2-pin nets (excluding GND and already-locked critical nets)
across Layer 1 (Top), Layer 2 (Bottom), and Layer 16 (Inner2), leaving Layer 15 (Inner1)
completely unobstructed for a solid GND reference plane.

Outputs:
  - route_chunk_*.json  (easyeda apply playbooks)
  - route_report.json   (summary of routed nets, segments, vias, any warnings)
"""

import heapq
import json
import math
import os
import sys
import time
from collections import defaultdict
import numpy as np

BOARD_JSON = r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb\board_pre_route.json"
OUT_DIR = r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb"
PCB_DOC = "bd72e44179f90a0c"

GRID = 5.0
NX = 789   # 0..3940 -> indices 0..788
NY = 553   # 0..2760 -> indices 0..552
LAYERS = [1, 2, 16]  # 0=Top(1), 1=Bottom(2), 2=Inner2(16)
L2IDX = {1: 0, 2: 1, 16: 2}

BOARD_W = 3940.0
BOARD_H = 2760.0
CORNER_R = 120.0
EDGE_KEEP = 22.0  # >11.8 mil Board Outline->Track/Via rule + via radius margin
CUTOUT_KEEP = 18.0  # slot/cutout margin

VIA_HOLE = 12.0
VIA_DIAM = 24.0
VIA_RAD = 12.0

PWR_HV_NETS = {"VM_18V"}
PWR_LV_NETS = {"+5V", "+3V3", "+3V3_A", "AVDD_A", "AVDD_B", "AVDD_C"}


def net_widths(net):
    """Return (trunk_width, entry_width) in mil respecting net-class min rules."""
    if net in PWR_HV_NETS:
        return 20.0, 12.0
    if net in PWR_LV_NETS:
        if net in {"+5V", "+3V3", "+3V3_A"}:
            return 12.0, 8.0
        return 10.0, 8.0
    if net.startswith(("CPH_", "CPL_", "CP_", "SW_BK_", "FB_BK_", "BUCK_", "VCAP")):
        return 8.0, 7.0
    return 7.0, 7.0


def dist_point_to_seg(px, py, x1, y1, x2, y2):
    dx, dy = x2 - x1, y2 - y1
    l2 = dx * dx + dy * dy
    if l2 == 0:
        return math.hypot(px - x1, py - y1)
    t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / l2))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def dist_point_to_rect(px, py, cx, cy, w, h):
    dx = max(0.0, abs(px - cx) - w * 0.5)
    dy = max(0.0, abs(py - cy) - h * 0.5)
    return math.hypot(dx, dy)


def build_board_keepout():
    """Return boolean mask (NY, NX) where True = outside safe copper area."""
    xs = np.arange(NX, dtype=np.float32) * GRID
    ys = np.arange(NY, dtype=np.float32) * GRID
    xg, yg = np.meshgrid(xs, ys)
    # Inset rectangle
    bad = (xg < EDGE_KEEP) | (xg > BOARD_W - EDGE_KEEP) | (yg < EDGE_KEEP) | (yg > BOARD_H - EDGE_KEEP)
    # Rounded corners (radius CORNER_R around centers inset by CORNER_R)
    inner_r = CORNER_R - EDGE_KEEP
    for cx, cy in [
        (CORNER_R, CORNER_R),
        (BOARD_W - CORNER_R, CORNER_R),
        (CORNER_R, BOARD_H - CORNER_R),
        (BOARD_W - CORNER_R, BOARD_H - CORNER_R),
    ]:
        # Outside inner square toward corner
        in_quad = (
            ((xg < cx) if cx < BOARD_W / 2 else (xg > cx))
            & ((yg < cy) if cy < BOARD_H / 2 else (yg > cy))
        )
        dist = np.hypot(xg - cx, yg - cy)
        bad |= in_quad & (dist > inner_r)
    return bad


def paint_rect(arr, lidx, cx, cy, w, h, val, pad_extra=1.0):
    x0 = max(0, int(math.ceil((cx - w * 0.5 - pad_extra) / GRID)))
    x1 = min(NX - 1, int(math.floor((cx + w * 0.5 + pad_extra) / GRID)))
    y0 = max(0, int(math.ceil((cy - h * 0.5 - pad_extra) / GRID)))
    y1 = min(NY - 1, int(math.floor((cy + h * 0.5 + pad_extra) / GRID)))
    if x1 < x0:
        x0 = x1 = max(0, min(NX - 1, int(round(cx / GRID))))
    if y1 < y0:
        y0 = y1 = max(0, min(NY - 1, int(round(cy / GRID))))
    if lidx is None:
        arr[:, y0 : y1 + 1, x0 : x1 + 1] = val
    else:
        arr[lidx, y0 : y1 + 1, x0 : x1 + 1] = val


def paint_seg(arr, lidx, x1, y1, x2, y2, radius, val):
    gx0 = max(0, int(math.floor((min(x1, x2) - radius) / GRID)))
    gx1 = min(NX - 1, int(math.ceil((max(x1, x2) + radius) / GRID)))
    gy0 = max(0, int(math.floor((min(y1, y2) - radius) / GRID)))
    gy1 = min(NY - 1, int(math.ceil((max(y1, y2) + radius) / GRID)))
    r2 = radius * radius
    dx = x2 - x1
    dy = y2 - y1
    l2 = dx * dx + dy * dy
    for gy in range(gy0, gy1 + 1):
        py = gy * GRID
        for gx in range(gx0, gx1 + 1):
            px = gx * GRID
            if l2 == 0:
                d2 = (px - x1) ** 2 + (py - y1) ** 2
            else:
                t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / l2))
                d2 = (px - (x1 + t * dx)) ** 2 + (py - (y1 + t * dy)) ** 2
            if d2 <= r2:
                if lidx is None:
                    arr[:, gy, gx] = val
                else:
                    arr[lidx, gy, gx] = val


def paint_disk(arr, lidx, cx, cy, radius, val):
    paint_seg(arr, lidx, cx, cy, cx, cy, radius, val)


def dilate_2d(mask, rad_cells):
    """Fast pure-NumPy 2D binary disk dilation."""
    if rad_cells <= 0:
        return mask
    h, w = mask.shape
    out = np.zeros_like(mask, dtype=bool)
    r2 = rad_cells * rad_cells + 0.25
    for dy in range(-rad_cells, rad_cells + 1):
        for dx in range(-rad_cells, rad_cells + 1):
            if dx * dx + dy * dy > r2:
                continue
            ys_src = max(0, -dy)
            ye_src = min(h, h - dy)
            xs_src = max(0, -dx)
            xe_src = min(w, w - dx)
            ys_dst = max(0, dy)
            ye_dst = min(h, h + dy)
            xs_dst = max(0, dx)
            xe_dst = min(w, w + dx)
            out[ys_dst:ye_dst, xs_dst:xe_dst] |= mask[ys_src:ye_src, xs_src:xe_src]
    return out


def pad_clear_of_other_copper(px, py, layer, net_id, r_need, all_pads, copper_vias, copper_lines):
    """Exact geometric check that point (px, py) with radius r_need clears all other-net pads/vias/lines."""
    for p in all_pads:
        if p["net_id"] == net_id:
            continue
        if p["layer"] != 12 and p["layer"] != layer:
            continue
        if dist_point_to_rect(px, py, p["x"], p["y"], p["w"], p["h"]) < r_need:
            return False
    for v in copper_vias:
        if v["net_id"] == net_id:
            continue
        if math.hypot(px - v["x"], py - v["y"]) < (v["r"] + r_need):
            return False
    for tr in copper_lines:
        if tr["net_id"] == net_id or tr["layer"] != layer:
            continue
        if dist_point_to_seg(px, py, tr["x1"], tr["y1"], tr["x2"], tr["y2"]) < (tr["r"] + r_need):
            return False
    return True


def find_pad_entry(pad, entry_w, all_pads, copper_vias, copper_lines, keepout, stagger_idx=0):
    """Find best clean grid node (layer_idx, gx, gy) to anchor a pad entry segment."""
    net_id = pad["net_id"]
    px, py = pad["x"], pad["y"]
    w, h = pad["w"], pad["h"]
    layers = [0, 1, 2] if pad["layer"] == 12 else [L2IDX[pad["layer"]]]
    r_need = entry_w * 0.5 + 6.4

    # Spatial pre-filter within 160 mil for 100x speedup
    margin = max(w, h) * 0.5 + 140.0
    local_pads = [p for p in all_pads if p["net_id"] != net_id and abs(p["x"] - px) <= margin + p["w"] * 0.5 and abs(p["y"] - py) <= margin + p["h"] * 0.5]
    local_vias = [v for v in copper_vias if v["net_id"] != net_id and abs(v["x"] - px) <= margin + v["r"] and abs(v["y"] - py) <= margin + v["r"]]
    local_lines = [tr for tr in copper_lines if tr["net_id"] != net_id and max(tr["x1"], tr["x2"]) >= px - margin - tr["r"] and min(tr["x1"], tr["x2"]) <= px + margin + tr["r"] and max(tr["y1"], tr["y2"]) >= py - margin - tr["r"] and min(tr["y1"], tr["y2"]) <= py + margin + tr["r"]]

    # Check if elongated SMD fine-pitch pad (QFP / QFN); escape outward along major axis!
    is_elongated = (pad["layer"] != 12) and (max(w, h) >= 18.0 and min(w, h) <= 15.0)
    if is_elongated:
        lidx = layers[0]
        lnum = LAYERS[lidx]
        if w > h:
            ux = 1.0 if px >= pad["comp_x"] else -1.0
            uy = 0.0
            tip = w * 0.5
        else:
            ux = 0.0
            uy = 1.0 if py >= pad["comp_y"] else -1.0
            tip = h * 0.5
        pref_offsets = [10.0, 15.0, 20.0, 25.0]
        gx_axis = int(round(px / GRID))
        gy_axis = int(round(py / GRID))
        for r_try in (r_need, entry_w * 0.5 + 6.05):
            for off in pref_offsets:
                tx = px + ux * (tip + off)
                ty = py + uy * (tip + off)
                gx = gx_axis if ux == 0 else int(round(tx / GRID))
                gy = gy_axis if uy == 0 else int(round(ty / GRID))
                if not (0 <= gx < NX and 0 <= gy < NY) or keepout[gy, gx]:
                    continue
                cx, cy = gx * GRID, gy * GRID
                ok = True
                for t in (0.65, 0.85, 1.0):
                    sx = px + (cx - px) * t
                    sy = py + (cy - py) * t
                    if not pad_clear_of_other_copper(sx, sy, lnum, net_id, r_try, local_pads, local_vias, local_lines):
                        ok = False
                        break
                if ok:
                    return lidx, gx, gy

    cands = []
    gx_c = int(round(px / GRID))
    gy_c = int(round(py / GRID))
    rx = max(1, int(math.ceil(w * 0.5 / GRID)) + 6)
    ry = max(1, int(math.ceil(h * 0.5 / GRID)) + 6)
    for lidx in layers:
        lnum = LAYERS[lidx]
        best = None
        best_score = 1e9
        for dy in range(-ry, ry + 1):
            gy = gy_c + dy
            if gy < 0 or gy >= NY:
                continue
            for dx in range(-rx, rx + 1):
                gx = gx_c + dx
                if gx < 0 or gx >= NX:
                    continue
                if keepout[gy, gx]:
                    continue
                cx, cy = gx * GRID, gy * GRID
                ok = True
                for t in (0.35, 0.7, 1.0):
                    sx = px + (cx - px) * t
                    sy = py + (cy - py) * t
                    if not pad_clear_of_other_copper(sx, sy, lnum, net_id, r_need, local_pads, local_vias, local_lines):
                        ok = False
                        break
                if not ok:
                    continue
                dist = math.hypot(cx - px, cy - py)
                off_axis = 0.0
                if w > h * 1.5:
                    off_axis = abs(cy - py) * 3.0
                elif h > w * 1.5:
                    off_axis = abs(cx - px) * 3.0
                in_belt_pen = 0.0
                if max(w, h) >= 20.0 and min(w, h) <= 15.0:
                    if w > h * 1.5 and abs(cx - px) < w * 0.5 + 4.0:
                        in_belt_pen = 35.0
                    elif h > w * 1.5 and abs(cy - py) < h * 0.5 + 4.0:
                        in_belt_pen = 35.0
                    ux2, uy2 = px - pad["comp_x"], py - pad["comp_y"]
                    if (cx - px) * ux2 + (cy - py) * uy2 < 0:
                        in_belt_pen += 60.0
                layer_pen = 0.0 if lidx == 0 else (3.0 if lidx == 2 else 6.0)
                score = dist + off_axis + in_belt_pen + layer_pen
                if score < best_score:
                    best_score = score
                    best = (lidx, gx, gy, dist)
        if best is not None and best[3] <= max(w, h) * 0.5 + 45.0:
            cands.append((best_score, best[0], best[1], best[2]))
    if cands:
        cands.sort()
        _, lidx, gx, gy = cands[0]
        return lidx, gx, gy
    r_rel = entry_w * 0.5 + 6.05
    for lidx in layers:
        lnum = LAYERS[lidx]
        best = None
        best_score = 1e9
        for dy in range(-ry - 4, ry + 5):
            gy = gy_c + dy
            if gy < 0 or gy >= NY:
                continue
            for dx in range(-rx - 4, rx + 5):
                gx = gx_c + dx
                if gx < 0 or gx >= NX or keepout[gy, gx]:
                    continue
                cx, cy = gx * GRID, gy * GRID
                if pad_clear_of_other_copper(cx, cy, lnum, net_id, r_rel, local_pads, local_vias, local_lines):
                    dist = math.hypot(cx - px, cy - py)
                    if dist < best_score:
                        best_score = dist
                        best = (lidx, gx, gy)
        if best is not None:
            return best
    return layers[0], max(1, min(NX - 2, gx_c)), max(1, min(NY - 2, gy_c))


def astar_route(
    occ,
    keepout,
    net_id,
    sources,
    targets,
    track_w,
    clr_mil,
    bbox_pad=340,
    max_expansions=140000,
    base_occ=None,
    ripup_penalty=40,
    hard_extra_nids=None,
    via_keepout=None,
):
    """3-layer octile A* from sources to any node in targets."""
    target_set = set(targets)
    src_list = list(sources)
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
        step_limit = 45000 if step_idx == 0 else max_expansions
        x0 = max(0, min(xs) - expand)
        x1 = min(NX - 1, max(xs) + expand)
        y0 = max(0, min(ys) - expand)
        y1 = min(NY - 1, max(ys) + expand)

        r_trk_cells = max(1, int(round((track_w * 0.5 + clr_mil) / GRID)))
        r_via_cells = max(2, int(round((VIA_RAD + clr_mil) / GRID)))

        sub_occ = occ[:, y0 : y1 + 1, x0 : x1 + 1]
        sub_ko = keepout[y0 : y1 + 1, x0 : x1 + 1]
        sub_vko = via_keepout[y0 : y1 + 1, x0 : x1 + 1] if via_keepout is not None else sub_ko

        if base_occ is None:
            other = (sub_occ != 0) & (sub_occ != net_id)
            blk_trk = np.empty_like(other, dtype=bool)
            blk_via = sub_vko.copy()
            for l in range(3):
                blk_trk[l] = sub_ko | dilate_2d(other[l], r_trk_cells)
                blk_via |= dilate_2d(other[l], r_via_cells)
            soft_trk = None
            soft_via = None
        else:
            sub_base = base_occ[:, y0 : y1 + 1, x0 : x1 + 1]
            hard_other = (sub_base != 0) & (sub_base != net_id)
            if hard_extra_nids:
                for hnid in hard_extra_nids:
                    hard_other |= (sub_occ == hnid)
            soft_other = (sub_occ != 0) & (sub_occ != net_id) & (~hard_other)
            blk_trk = np.empty_like(hard_other, dtype=bool)
            soft_trk = np.empty_like(hard_other, dtype=bool)
            blk_via = sub_vko.copy()
            soft_via = np.zeros_like(sub_ko, dtype=bool)
            for l in range(3):
                blk_trk[l] = sub_ko | dilate_2d(hard_other[l], r_trk_cells)
                soft_trk[l] = dilate_2d(soft_other[l], r_trk_cells)
                blk_via |= dilate_2d(hard_other[l], r_via_cells)
                soft_via |= dilate_2d(soft_other[l], r_via_cells)

        # Ensure exact source & target cells are passable on their layer so A* can start/land
        for l, gx, gy in all_pts:
            if y0 <= gy <= y1 and x0 <= gx <= x1:
                blk_trk[l, gy - y0, gx - x0] = False

        t_arr = list(target_set)
        tx_min = min(t[1] for t in t_arr)
        tx_max = max(t[1] for t in t_arr)
        ty_min = min(t[2] for t in t_arr)
        ty_max = max(t[2] for t in t_arr)

        h_mult = 1.65 if base_occ is not None else 1.38

        def h_cost(gx, gy):
            dx = 0 if tx_min <= gx <= tx_max else min(abs(gx - tx_min), abs(gx - tx_max))
            dy = 0 if ty_min <= gy <= ty_max else min(abs(gy - ty_min), abs(gy - ty_max))
            mn, mx = (dx, dy) if dx < dy else (dy, dx)
            return int((5 * mx + 2 * mn) * h_mult)

        MOVES = [
            (1, 0, 5), (-1, 0, 5), (0, 1, 5), (0, -1, 5),
            (1, 1, 7), (1, -1, 7), (-1, 1, 7), (-1, -1, 7),
        ]
        VIA_COST = 20

        g_score = {}
        parent = {}
        pq = []
        for s in src_list:
            g_score[s] = 0
            heapq.heappush(pq, (h_cost(s[1], s[2]), 0, s, -1))

        closed = set()
        expansions = 0
        found = None
        while pq and expansions < step_limit:
            f, g, cur, prev_dir = heapq.heappop(pq)
            if cur in closed:
                continue
            closed.add(cur)
            if cur in target_set:
                found = cur
                break
            expansions += 1
            l, gx, gy = cur
            sx, sy = gx - x0, gy - y0

            for d_idx, (dx, dy, mcost) in enumerate(MOVES):
                nx, ny = gx + dx, gy + dy
                if nx < x0 or nx > x1 or ny < y0 or ny > y1:
                    continue
                if blk_trk[l, ny - y0, nx - x0]:
                    continue
                if dx != 0 and dy != 0:
                    if blk_trk[l, sy, nx - x0] or blk_trk[l, ny - y0, sx]:
                        continue
                bend_pen = 0
                if prev_dir >= 0 and prev_dir != d_idx:
                    pdx, pdy, _ = MOVES[prev_dir]
                    if pdx * dx + pdy * dy < 0:
                        continue
                    bend_pen = 2
                dir_bias = 0
                if l == 0:
                    dir_bias = 2
                elif l == 2 and dy != 0:
                    dir_bias = 1
                elif l == 1 and dx != 0:
                    dir_bias = 1
                soft_pen = ripup_penalty if (soft_trk is not None and soft_trk[l, ny - y0, nx - x0]) else 0
                nxt = (l, nx, ny)
                if nxt in closed:
                    continue
                ng = g + mcost + bend_pen + dir_bias + soft_pen
                if ng < g_score.get(nxt, 1 << 30):
                    g_score[nxt] = ng
                    parent[nxt] = cur
                    heapq.heappush(pq, (ng + h_cost(nx, ny), ng, nxt, d_idx))

            # Layer transition (via)
            if not blk_via[sy, sx]:
                v_soft_pen = ripup_penalty if (soft_via is not None and soft_via[sy, sx]) else 0
                for nl in (0, 1, 2):
                    if nl == l:
                        continue
                    if blk_trk[nl, sy, sx]:
                        continue
                    nxt = (nl, gx, gy)
                    if nxt in closed:
                        continue
                    ng = g + VIA_COST + v_soft_pen
                    if ng < g_score.get(nxt, 1 << 30):
                        g_score[nxt] = ng
                        parent[nxt] = cur
                        heapq.heappush(pq, (ng + h_cost(gx, gy), ng, nxt, -1))

        if found is not None:
            path = [found]
            cur = found
            while cur in parent:
                cur = parent[cur]
                path.append(cur)
            path.reverse()
            return path
        if expand >= max(NX, NY):
            break
    return None


def simplify_path(path):
    """Split a path of (lidx, gx, gy) into simplified tracks and vias."""
    tracks = []
    vias = []
    if len(path) < 2:
        return tracks, vias
    i = 0
    while i < len(path) - 1:
        l0, x0, y0 = path[i]
        l1, x1, y1 = path[i + 1]
        if l0 != l1:
            # Via at (x0, y0)
            vias.append((x0 * GRID, y0 * GRID))
            i += 1
            continue
        dx = x1 - x0
        dy = y1 - y0
        j = i + 1
        while j + 1 < len(path):
            nl, nx, ny = path[j + 1]
            if nl != l0:
                break
            if (nx - path[j][1]) != dx or (ny - path[j][2]) != dy:
                break
            j += 1
        tracks.append((LAYERS[l0], x0 * GRID, y0 * GRID, path[j][1] * GRID, path[j][2] * GRID))
        i = j
    return tracks, vias


def main():
    t0 = time.time()
    with open(BOARD_JSON, encoding="utf-8") as f:
        board = json.load(f)

    # Assign integer net IDs (0 = empty, -1 = obstacle/no-net, >=1 = real net)
    net_to_id = {}
    id_to_net = {}
    def get_nid(name):
        if not name:
            return -1
        if name not in net_to_id:
            nid = len(net_to_id) + 1
            net_to_id[name] = nid
            id_to_net[nid] = name
        return net_to_id[name]

    all_pads = []
    net_pads = defaultdict(list)
    for comp in board["components"]:
        des = comp["designator"]
        for p in comp.get("pads", []):
            net = p.get("net") or ""
            nid = get_nid(net)
            rec = {
                "des": des,
                "pin": p["padNumber"],
                "net": net,
                "net_id": nid,
                "layer": p["layer"],
                "x": p["x"],
                "y": p["y"],
                "w": p["width"],
                "h": p["height"],
                "comp_x": comp["x"],
                "comp_y": comp["y"],
            }
            all_pads.append(rec)
            if net:
                net_pads[net].append(rec)

    copper_lines = []
    routed_nets = set()
    for tr in board["copper"]["lines"]:
        net = tr.get("net") or ""
        if net:
            routed_nets.add(net)
        copper_lines.append({
            "net": net,
            "net_id": get_nid(net),
            "layer": tr["layer"],
            "x1": tr["startX"],
            "y1": tr["startY"],
            "x2": tr["endX"],
            "y2": tr["endY"],
            "r": tr["lineWidth"] * 0.5,
        })

    copper_vias = []
    for v in board["copper"]["vias"]:
        net = v.get("net") or ""
        copper_vias.append({
            "net": net,
            "net_id": get_nid(net),
            "x": v["x"],
            "y": v["y"],
            "r": v["diameter"] * 0.5,
        })

    # Add CANL fix segment just in case board_pre_route snapshot pre-dated it
    if not any(tr["net"] == "CANL" and abs(tr["y1"] - 2480) < 1 and abs(tr["y2"] - 2525) < 1 for tr in copper_lines):
        copper_lines.append({
            "net": "CANL", "net_id": get_nid("CANL"), "layer": 1,
            "x1": 698.6, "y1": 2480.0, "x2": 698.6, "y2": 2525.0, "r": 5.0
        })

    keepout = build_board_keepout()
    # Add M3 cutout fills (layer 12) to keepout
    for fill in board["copper"].get("fills", []):
        if fill["layer"] == 12:
            bb = fill["bbox"]
            cx = (bb["minX"] + bb["maxX"]) * 0.5
            cy = (bb["minY"] + bb["maxY"]) * 0.5
            rad = max(bb["maxX"] - bb["minX"], bb["maxY"] - bb["minY"]) * 0.5 + CUTOUT_KEEP
            gx0 = max(0, int(math.floor((cx - rad) / GRID)))
            gx1 = min(NX - 1, int(math.ceil((cx + rad) / GRID)))
            gy0 = max(0, int(math.floor((cy - rad) / GRID)))
            gy1 = min(NY - 1, int(math.ceil((cy + rad) / GRID)))
            for gy in range(gy0, gy1 + 1):
                for gx in range(gx0, gx1 + 1):
                    if math.hypot(gx * GRID - cx, gy * GRID - cy) <= rad:
                        keepout[gy, gx] = True

    via_keepout = keepout.copy()
    for p in all_pads:
        if p["layer"] != 12 and min(p["w"], p["h"]) <= 15.0 and max(p["w"], p["h"]) >= 18.0:
            x0 = max(0, int(math.floor((p["x"] - p["w"] * 0.5 - 30.0) / GRID)))
            x1 = min(NX - 1, int(math.ceil((p["x"] + p["w"] * 0.5 + 30.0) / GRID)))
            y0 = max(0, int(math.floor((p["y"] - p["h"] * 0.5 - 30.0) / GRID)))
            y1 = min(NY - 1, int(math.ceil((p["y"] + p["h"] * 0.5 + 30.0) / GRID)))
            via_keepout[y0 : y1 + 1, x0 : x1 + 1] = True

    occ = np.zeros((3, NY, NX), dtype=np.int16)
    for p in all_pads:
        lidx = None if p["layer"] == 12 else L2IDX.get(p["layer"])
        paint_rect(occ, lidx, p["x"], p["y"], p["w"], p["h"], p["net_id"])
    for tr in copper_lines:
        lidx = L2IDX.get(tr["layer"])
        if lidx is not None:
            paint_seg(occ, lidx, tr["x1"], tr["y1"], tr["x2"], tr["y2"], tr["r"], tr["net_id"])
    for v in copper_vias:
        paint_disk(occ, None, v["x"], v["y"], v["r"], v["net_id"])

    # Determine target nets
    todo = [n for n, ps in net_pads.items() if len(ps) >= 2 and n not in routed_nets]

    def sort_key(n):
        ps = net_pads[n]
        span = (max(p["x"] for p in ps) - min(p["x"] for p in ps)) + (max(p["y"] for p in ps) - min(p["y"] for p in ps))
        is_pwr = 2 if n in PWR_HV_NETS else (1 if n in PWR_LV_NETS else 0)
        return (is_pwr, len(ps), span)

    todo.sort(key=sort_key)
    print(f"Pre-reserving pad escape stubs for {len(todo)} nets...", flush=True)

    new_tracks = []
    new_vias = []
    failed_nets = []
    net_summary = {}

    # Phase 0: Pre-escape all target pads cleanly so fine-pitch pins never wall each other off
    net_entries = {}
    net_pre_tracks = defaultdict(list)
    for net in todo:
        nid = get_nid(net)
        ps = net_pads[net]
        _, entry_w = net_widths(net)
        entries = []
        for idx_p, p in enumerate(ps):
            pin_num = int(p["pin"]) if p["pin"].isdigit() else idx_p
            lidx, gx, gy = find_pad_entry(p, entry_w, all_pads, copper_vias, copper_lines, keepout, stagger_idx=pin_num)
            ex, ey = gx * GRID, gy * GRID
            entries.append((lidx, gx, gy, p))
            if math.hypot(ex - p["x"], ey - p["y"]) > 0.2:
                net_pre_tracks[net].append((LAYERS[lidx], round(p["x"], 2), round(p["y"], 2), ex, ey, entry_w))
                paint_seg(occ, lidx, p["x"], p["y"], ex, ey, entry_w * 0.5, nid)
                copper_lines.append({"net": net, "net_id": nid, "layer": LAYERS[lidx], "x1": p["x"], "y1": p["y"], "x2": ex, "y2": ey, "r": entry_w * 0.5})
        net_entries[net] = entries

    base_occ = occ.copy()
    routed_segs = {}   # net -> list of (lnum, x1, y1, x2, y2, w)
    routed_vias = {}   # net -> list of (vx, vy)
    ripup_budget = {n: 2 for n in todo}
    do_not_rip = defaultdict(set)
    total_ripups = 0
    max_total_ripups = 55

    def rebuild_occ():
        nonlocal occ
        occ = base_occ.copy()
        for rn, segs in routed_segs.items():
            rnid = get_nid(rn)
            for lnum, x1, y1, x2, y2, rw in segs:
                paint_seg(occ, L2IDX[lnum], x1, y1, x2, y2, rw * 0.5, rnid)
        for rn, vs in routed_vias.items():
            rnid = get_nid(rn)
            for vx, vy in vs:
                paint_disk(occ, None, vx, vy, VIA_RAD, rnid)

    def find_victims(path, my_nid, track_w, clr_mil=6.4, protected_nids=None):
        r_trk_c = max(1, int(round((track_w * 0.5 + clr_mil) / GRID))) + 1
        r_via_c = max(2, int(round((VIA_RAD + clr_mil) / GRID))) + 1
        victims = set()
        for idx_p, (l, gx, gy) in enumerate(path):
            xlo, xhi = max(0, gx - r_trk_c), min(NX - 1, gx + r_trk_c)
            ylo, yhi = max(0, gy - r_trk_c), min(NY - 1, gy + r_trk_c)
            patch = occ[l, ylo : yhi + 1, xlo : xhi + 1]
            bpatch = base_occ[l, ylo : yhi + 1, xlo : xhi + 1]
            for nid in np.unique(patch[(patch > 0) & (patch != my_nid) & (bpatch == 0)]):
                if protected_nids and int(nid) in protected_nids:
                    continue
                vname = id_to_net.get(int(nid))
                if vname and vname in routed_segs:
                    victims.add(vname)
            if idx_p + 1 < len(path) and path[idx_p + 1][0] != l:
                vxlo, vxhi = max(0, gx - r_via_c), min(NX - 1, gx + r_via_c)
                vylo, vyhi = max(0, gy - r_via_c), min(NY - 1, gy + r_via_c)
                vpatch = occ[:, vylo : vyhi + 1, vxlo : vxhi + 1]
                vbpatch = base_occ[:, vylo : vyhi + 1, vxlo : vxhi + 1]
                for nid in np.unique(vpatch[(vpatch > 0) & (vpatch != my_nid) & (vbpatch == 0)]):
                    if protected_nids and int(nid) in protected_nids:
                        continue
                    vname = id_to_net.get(int(nid))
                    if vname and vname in routed_segs:
                        victims.add(vname)
        return victims

    print(f"Routing {len(todo)} nets (with anti-pingpong Rip-Up & Reroute)...", flush=True)
    queue = list(todo)
    processed = 0
    while queue:
        net = queue.pop(0)
        processed += 1
        nid = get_nid(net)
        ps = net_pads[net]
        trunk_w, entry_w = net_widths(net)
        entries = net_entries[net]
        routed_segs[net] = []
        routed_vias[net] = []

        connected_nodes = {(entries[0][0], entries[0][1], entries[0][2])}
        remaining = list(range(1, len(entries)))
        net_ok = True
        while remaining:
            best_i = None
            best_d = 1e18
            for ri in remaining:
                el, egx, egy, _ = entries[ri]
                for cl, cgx, cgy in connected_nodes:
                    d = abs(egx - cgx) + abs(egy - cgy) + (0 if el == cl else 6)
                    if d < best_d:
                        best_d = d
                        best_i = ri
            remaining.remove(best_i)
            el, egx, egy, _ = entries[best_i]
            src = {(el, egx, egy)}
            if (el, egx, egy) in connected_nodes:
                continue

            path = None
            used_w = trunk_w
            for clr_try in (7.5, 6.4):
                path = astar_route(occ, keepout, nid, src, connected_nodes, trunk_w, clr_try, via_keepout=via_keepout)
                if path is not None:
                    break
            if path is None and entry_w < trunk_w:
                path = astar_route(occ, keepout, nid, src, connected_nodes, entry_w, 6.3, via_keepout=via_keepout)
                if path is not None:
                    used_w = entry_w

            if path is None and ripup_budget[net] > 0 and total_ripups < max_total_ripups:
                used_w_soft = trunk_w if net in PWR_HV_NETS else entry_w
                prot_nids = {get_nid(pn) for pn in do_not_rip[net]}
                soft_path = astar_route(occ, keepout, nid, src, connected_nodes, used_w_soft, 6.4, base_occ=base_occ, ripup_penalty=40, hard_extra_nids=prot_nids, via_keepout=via_keepout)
                if soft_path is not None:
                    victims = find_victims(soft_path, nid, used_w_soft, 6.4, protected_nids=prot_nids)
                    if victims:
                        ripup_budget[net] -= 1
                        total_ripups += 1
                        print(f"  RIPUP {net}: clearing {len(victims)} blocking net(s): {sorted(victims)}", flush=True)
                        for vn in victims:
                            do_not_rip[vn].add(net)
                            routed_segs.pop(vn, None)
                            routed_vias.pop(vn, None)
                            if vn not in queue:
                                queue.append(vn)
                        rebuild_occ()
                        path = astar_route(occ, keepout, nid, src, connected_nodes, used_w_soft, 6.4, max_expansions=220000, via_keepout=via_keepout)
                        used_w = used_w_soft

            if path is None:
                # Relax 30 mil via halo as last resort while keeping strict 6.2 mil clearance
                fb_w = trunk_w if net in PWR_HV_NETS else entry_w
                path = astar_route(occ, keepout, nid, src, connected_nodes, fb_w, 6.2, max_expansions=220000, via_keepout=keepout)
                if path is not None:
                    used_w = fb_w

            if path is None:
                net_ok = False
                print(f"  FAIL {net}: could not connect pad {entries[best_i][3]['des']}_{entries[best_i][3]['pin']} at ({egx*GRID},{egy*GRID})", flush=True)
                continue

            segs, vs = simplify_path(path)
            for lnum, x1, y1, x2, y2 in segs:
                routed_segs[net].append((lnum, x1, y1, x2, y2, used_w))
                paint_seg(occ, L2IDX[lnum], x1, y1, x2, y2, used_w * 0.5, nid)
            for vx, vy in vs:
                routed_vias[net].append((vx, vy))
                paint_disk(occ, None, vx, vy, VIA_RAD, nid)
            for node in path:
                connected_nodes.add(node)

        all_net_tracks = list(net_pre_tracks[net]) + routed_segs[net]
        net_summary[net] = {"ok": net_ok, "pins": len(ps), "tracks": len(all_net_tracks), "vias": len(routed_vias[net])}
        if processed % 15 == 0 or not net_ok:
            print(f"  [{processed} steps, queue={len(queue)}] {net}: tracks={len(all_net_tracks)} vias={len(routed_vias[net])} ok={net_ok}", flush=True)

    failed_nets = [n for n in todo if not net_summary.get(n, {}).get("ok", False)]
    for net in todo:
        for lnum, x1, y1, x2, y2, w in list(net_pre_tracks[net]) + routed_segs.get(net, []):
            new_tracks.append({"net": net, "layer": lnum, "x1": x1, "y1": y1, "x2": x2, "y2": y2, "w": w})
        for vx, vy in routed_vias.get(net, []):
            new_vias.append({"net": net, "x": vx, "y": vy})

    # Deduplicate identical vias at same (net, x, y)
    uniq_vias = []
    seen_v = set()
    for v in new_vias:
        key = (v["net"], v["x"], v["y"])
        if key not in seen_v:
            seen_v.add(key)
            uniq_vias.append(v)

    elapsed = time.time() - t0
    print(f"\nOffline routing complete in {elapsed:.1f}s:")
    print(f"  Nets ok: {len(todo) - len(failed_nets)}/{len(todo)}, Failed: {failed_nets}")
    print(f"  Total new tracks: {len(new_tracks)}, Total new vias: {len(uniq_vias)}")

    # Emit chunked easyeda apply playbooks (vias first, then tracks, 400 steps/chunk)
    steps = []
    for i, v in enumerate(uniq_vias):
        steps.append({
            "id": f"v{i}",
            "action": "pcb.via.create",
            "payload": {
                "x": v["x"],
                "y": v["y"],
                "holeDiameter": VIA_HOLE,
                "diameter": VIA_DIAM,
                "net": v["net"],
            },
        })
    for i, tr in enumerate(new_tracks):
        steps.append({
            "id": f"t{i}",
            "action": "pcb.line.create",
            "payload": {
                "startX": tr["x1"],
                "startY": tr["y1"],
                "endX": tr["x2"],
                "endY": tr["y2"],
                "layer": tr["layer"],
                "lineWidth": tr["w"],
                "net": tr["net"],
            },
        })

    chunk_size = 400
    chunk_files = []
    for ci in range(0, len(steps), chunk_size):
        cnum = ci // chunk_size + 1
        fname = os.path.join(OUT_DIR, f"route_chunk_{cnum}.json")
        pb = {
            "version": 1,
            "meta": {"name": f"route_chunk_{cnum}", "doc": PCB_DOC},
            "defaults": {"timeoutSec": 30, "retry": 1, "continueOnError": False},
            "steps": steps[ci : ci + chunk_size],
        }
        with open(fname, "w", encoding="utf-8") as f:
            json.dump(pb, f, indent=2)
        chunk_files.append(fname)

    report = {
        "totalNets": len(todo),
        "failedNets": failed_nets,
        "tracksCreated": len(new_tracks),
        "viasCreated": len(uniq_vias),
        "chunkFiles": chunk_files,
        "nets": net_summary,
    }
    with open(os.path.join(OUT_DIR, "route_report.json"), "w", encoding="utf-8") as f:
        json.dump(report, f, indent=2)
    print(f"Wrote {len(chunk_files)} playbook chunk(s) to {OUT_DIR}")


if __name__ == "__main__":
    main()
