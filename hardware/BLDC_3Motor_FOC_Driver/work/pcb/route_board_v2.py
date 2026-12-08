#!/usr/bin/env python3
"""Stage D: Clean L1+L2 signal/power routing, off-pad +3V3 & GND stitching,
hard L15/L16 power-plane protection & Y1/EPAD keepouts, L1/L2 GND pours.
"""

import heapq
import json
import math
import os
import sys
import time
from collections import defaultdict
import numpy as np

sys.path.insert(0, r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb")
import fix_drc as fd

IN_BOARD = r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb\board_v2_crit.json"
OUT_DIR = r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb"
PCB_DOC = "bd72e44179f90a0c"

# Exact L16 power pour outlines from build_v2_critical.py (never cut these on L16!)
VM_PTS = [
    (420, 180), (3360, 180), (3360, 520), (3040, 520), (3040, 800), (2880, 800),
    (2880, 1080), (3360, 1080), (3360, 1270), (3040, 1270), (3040, 1550), (2880, 1550),
    (2880, 1830), (3360, 1830), (3360, 2020), (3040, 2020), (3040, 2480), (2350, 2480),
    (2350, 320), (1180, 320), (1180, 1150), (420, 1150),
]
P3V3_PTS = [
    (480, 1220), (1390, 1220), (1390, 1380), (1610, 1380), (1610, 680), (2180, 680),
    (2180, 2720), (480, 2720),
]
P5V_PTS = [(1210, 480), (1590, 480), (1590, 760), (1210, 760)]

EPAD_ALLOW = {("U2", "9"), ("U5", "41"), ("U6", "41"), ("U7", "41")}


def rasterize_polygon(pts, xg, yg, margin=0.0):
    inside = np.zeros(xg.shape, dtype=bool)
    n = len(pts)
    for i in range(n):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % n]
        if y1 == y2:
            continue
        cond_y = (yg > min(y1, y2)) & (yg <= max(y1, y2))
        x_int = x1 + (yg - y1) * (x2 - x1) / (y2 - y1)
        inside ^= cond_y & (xg < x_int)
    if margin > 0:
        for i in range(n):
            x1, y1 = pts[i]
            x2, y2 = pts[(i + 1) % n]
            dx, dy = x2 - x1, y2 - y1
            l2 = dx * dx + dy * dy
            if l2 > 0:
                t = np.clip(((xg - x1) * dx + (yg - y1) * dy) / l2, 0.0, 1.0)
                inside |= np.hypot(xg - (x1 + t * dx), yg - (y1 + t * dy)) <= margin
    return inside


def build_stage_d_keepouts(board):
    bad, via_ko_base = fd.build_keepouts(board)
    xs = np.arange(fd.NX, dtype=np.float32) * fd.GRID
    ys = np.arange(fd.NY, dtype=np.float32) * fd.GRID
    xg, yg = np.meshgrid(xs, ys)

    # Hard non-EPAD via_keepout around EVERY pad except 4 EPAD thermal pads
    via_ko = via_ko_base.copy()
    for comp in board["components"]:
        des = comp["designator"]
        for p in comp.get("pads", []):
            if (des, str(p["padNumber"])) in EPAD_ALLOW:
                continue
            px, py, pw, ph = p["x"], p["y"], p["width"], p["height"]
            dx = np.maximum(0.0, np.abs(xg - px) - pw * 0.5)
            dy = np.maximum(0.0, np.abs(yg - py) - ph * 0.5)
            # Clear >= 18.3 mil off pad edge (12.01 rad + 6.29 mil clearance -> 0 V-pad & 0 VIA-IN-PAD!)
            via_ko |= np.hypot(dx, dy) < 18.3

    # Layer-specific keepouts:
    # Y1 courtyard [1415..1585, 1195..1345] on L1/L2/L16 (keep crystal quiet)
    y1_mask = (xg >= 1415.0) & (xg <= 1585.0) & (yg >= 1195.0) & (yg <= 1345.0)
    # U5/U6/U7 EPAD rectangles + 12 mil on L2 & L16
    epad_mask = np.zeros(xg.shape, dtype=bool)
    for yc in (2142.4, 1392.4, 642.4):
        epad_mask |= (xg >= 3055.0) & (xg <= 3305.0) & (yg >= yc - 85.0) & (yg <= yc + 85.0)
    # L16 power pour polygons (+15 mil margin) so signals NEVER cut L16 pours
    l16_pwr_mask = (
        rasterize_polygon(VM_PTS, xg, yg, 15.0)
        | rasterize_polygon(P3V3_PTS, xg, yg, 15.0)
        | rasterize_polygon(P5V_PTS, xg, yg, 15.0)
    )

    via_ko |= y1_mask | epad_mask
    layer_ko = np.array([
        bad | y1_mask,
        bad | y1_mask | epad_mask,
        bad | y1_mask | epad_mask | l16_pwr_mask,
    ], dtype=bool)
    return bad, via_ko, layer_ko


PAD_BOX_CACHE = {}


def get_pad_boxes(track_w, clr_pad_via, all_pads):
    key = (round(track_w, 2), round(clr_pad_via, 2))
    if key in PAD_BOX_CACHE:
        return PAD_BOX_CACHE[key]
    rw = track_w * 0.5
    pad_t = rw + clr_pad_via + 1.0
    pad_v = fd.VIA_RAD + clr_pad_via + 1.0
    items = []
    for p in all_pads:
        px, py, hw, hh = p["x"], p["y"], p["w"] * 0.5, p["h"] * 0.5
        margin = max(pad_t, pad_v)
        gx0 = max(0, int(math.floor((px - hw - margin) / fd.GRID)))
        gx1 = min(fd.NX - 1, int(math.ceil((px + hw + margin) / fd.GRID)))
        gy0 = max(0, int(math.floor((py - hh - margin) / fd.GRID)))
        gy1 = min(fd.NY - 1, int(math.ceil((py + hh + margin) / fd.GRID)))
        xs = np.arange(gx0, gx1 + 1, dtype=np.float32) * fd.GRID
        ys = np.arange(gy0, gy1 + 1, dtype=np.float32) * fd.GRID
        xg, yg = np.meshgrid(xs, ys)
        dx = np.maximum(0.0, np.abs(xg - px) - hw)
        dy = np.maximum(0.0, np.abs(yg - py) - hh)
        d = np.hypot(dx, dy)
        m_t = d < (rw + clr_pad_via)
        m_v = d < (fd.VIA_RAD + clr_pad_via)
        items.append((p["net"], p["layer"], gx0, gx1, gy0, gy1, m_t, m_v))
    PAD_BOX_CACHE[key] = items
    return items


def build_window_masks_d(
    x0, x1, y0, y1, net, track_w, clr_pad_via, clr_trk,
    all_pads, all_lines, all_vias, layer_ko, via_ko,
    protected_nets=None, soft_base_ids=None, allow_l16=False,
):
    xs = np.arange(x0, x1 + 1, dtype=np.float32) * fd.GRID
    ys = np.arange(y0, y1 + 1, dtype=np.float32) * fd.GRID
    xg, yg = np.meshgrid(xs, ys)
    x_min_m, x_max_m = x0 * fd.GRID - 60.0, x1 * fd.GRID + 60.0
    y_min_m, y_max_m = y0 * fd.GRID - 60.0, y1 * fd.GRID + 60.0

    rw = track_w * 0.5
    blk_trk = layer_ko[:, y0 : y1 + 1, x0 : x1 + 1].copy()
    if not allow_l16:
        blk_trk[2, :, :] = True
    blk_via = via_ko[y0 : y1 + 1, x0 : x1 + 1].copy()
    blk_via |= (xg < 26.0) | (xg > fd.BOARD_W - 26.0) | (yg < 26.0) | (yg > fd.BOARD_H - 26.0)

    soft_trk = np.zeros_like(blk_trk, dtype=bool) if soft_base_ids is not None else None
    soft_via = np.zeros_like(blk_via, dtype=bool) if soft_base_ids is not None else None

    for pnet, player, gx0, gx1, gy0, gy1, m_t, m_v in get_pad_boxes(track_w, clr_pad_via, all_pads):
        if pnet == net:
            continue
        ox0, ox1 = max(x0, gx0), min(x1, gx1)
        oy0, oy1 = max(y0, gy0), min(y1, gy1)
        if ox0 > ox1 or oy0 > oy1:
            continue
        sub_t = m_t[oy0 - gy0 : oy1 - gy0 + 1, ox0 - gx0 : ox1 - gx0 + 1]
        sub_v = m_v[oy0 - gy0 : oy1 - gy0 + 1, ox0 - gx0 : ox1 - gx0 + 1]
        blk_via[oy0 - y0 : oy1 - y0 + 1, ox0 - x0 : ox1 - x0 + 1] |= sub_v
        if player == 12:
            for l in range(3):
                blk_trk[l, oy0 - y0 : oy1 - y0 + 1, ox0 - x0 : ox1 - x0 + 1] |= sub_t
        elif player in fd.L2IDX:
            blk_trk[fd.L2IDX[player], oy0 - y0 : oy1 - y0 + 1, ox0 - x0 : ox1 - x0 + 1] |= sub_t

    for v in all_vias:
        if not (x_min_m <= v["x"] <= x_max_m and y_min_m <= v["y"] <= y_max_m):
            continue
        d = np.hypot(xg - v["x"], yg - v["y"])
        vr = v["diameter"] * 0.5
        # Forbid ANY new via within 26 mil of ANY existing via (except exact reuse < 0.5 on same net!)
        if v["net"] == net:
            blk_via |= (d > 0.5) & (d < 26.0)
            continue
        m_t = d < (vr + rw + clr_pad_via)
        m_v = d < max(vr + fd.VIA_RAD + clr_pad_via, v["holeDiameter"] * 0.5 + fd.VIA_HOLE * 0.5 + 12.5)
        is_soft = (soft_base_ids is not None) and (not v.get("locked", False)) and (v["primitiveId"] not in soft_base_ids) and (not protected_nets or v["net"] not in protected_nets)
        if is_soft:
            soft_via |= m_v
            for l in range(3):
                soft_trk[l] |= m_t
        else:
            blk_via |= m_v
            for l in range(3):
                blk_trk[l] |= m_t

    for tr in all_lines:
        if tr["net"] == net or tr["layer"] not in fd.L2IDX:
            continue
        x1t, y1t, x2t, y2t = tr["startX"], tr["startY"], tr["endX"], tr["endY"]
        if max(x1t, x2t) + 30 < x_min_m or min(x1t, x2t) - 30 > x_max_m or max(y1t, y2t) + 30 < y_min_m or min(y1t, y2t) - 30 > y_max_m:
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
        lidx = fd.L2IDX[tr["layer"]]
        m_t = d < (tr_r + rw + clr_trk)
        m_v = d < (tr_r + fd.VIA_RAD + clr_pad_via)
        is_soft = (soft_base_ids is not None) and (not tr.get("locked", False)) and (tr["primitiveId"] not in soft_base_ids) and (not protected_nets or tr["net"] not in protected_nets)
        if is_soft:
            soft_trk[lidx] |= m_t
            soft_via |= m_v
        else:
            blk_trk[lidx] |= m_t
            blk_via |= m_v

    return blk_trk, blk_via, soft_trk, soft_via


def find_pad_entry(pad, track_w, net, all_pads, all_lines, all_vias, layer_ko, via_ko):
    px, py, w, h = pad["x"], pad["y"], pad["w"], pad["h"]
    layers = [0, 1] if pad["layer"] == 12 else [fd.L2IDX[pad["layer"]]]
    rw = track_w * 0.5
    gx_c, gy_c = int(round(px / fd.GRID)), int(round(py / fd.GRID))
    rx = max(2, int(math.ceil(w * 0.5 / fd.GRID)) + 7)
    ry = max(2, int(math.ceil(h * 0.5 / fd.GRID)) + 7)
    x0, x1 = max(0, gx_c - rx), min(fd.NX - 1, gx_c + rx)
    y0, y1 = max(0, gy_c - ry), min(fd.NY - 1, gy_c + ry)
    blk_trk, _, _, _ = build_window_masks_d(
        x0, x1, y0, y1, net, track_w, 6.5, 5.0,
        all_pads, all_lines, all_vias, layer_ko, via_ko,
    )
    out = []
    for lidx in layers:
        best, best_sc = None, 1e9
        for gy in range(y0, y1 + 1):
            for gx in range(x0, x1 + 1):
                if blk_trk[lidx, gy - y0, gx - x0]:
                    continue
                cx, cy = gx * fd.GRID, gy * fd.GRID
                ok = True
                for op in all_pads:
                    if op["net"] == net or (op["layer"] != 12 and op["layer"] != fd.LAYERS[lidx]):
                        continue
                    for t in (0.25, 0.5, 0.75):
                        sx, sy = px + t * (cx - px), py + t * (cy - py)
                        if fd.dist_pt_rect(sx, sy, op["x"], op["y"], op["w"], op["h"]) < rw + 6.2:
                            ok = False
                            break
                    if not ok:
                        break
                if not ok:
                    continue
                for tr in all_lines:
                    if tr["net"] == net or tr["layer"] != fd.LAYERS[lidx]:
                        continue
                    if fd.segs_intersect_or_close(px, py, cx, cy, tr["startX"], tr["startY"], tr["endX"], tr["endY"], rw + tr["lineWidth"] * 0.5 + 6.0):
                        ok = False
                        break
                if not ok:
                    continue
                d = math.hypot(cx - px, cy - py)
                if d > max(w, h) * 0.5 + 36.0:
                    continue
                sc = d
                if sc < best_sc:
                    best_sc = sc
                    best = (lidx, gx, gy)
        if best is not None:
            out.append(best)
    return out


def astar_d(
    net, src_nodes, tgt_nodes, track_w, clr_pad_via, clr_trk,
    all_pads, all_lines, all_vias, layer_ko, via_ko,
    soft_base_ids=None, protected_nets=None, ripup_penalty=55, allow_l16=False,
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
    nl_choices = (0, 1, 2) if allow_l16 else (0, 1)

    for step_idx, expand in enumerate((40, 110, 220)):
        limit = 15000 if step_idx == 0 else (40000 if step_idx == 1 else 80000)
        x0 = max(0, min(xs) - expand)
        x1 = min(fd.NX - 1, max(xs) + expand)
        y0 = max(0, min(ys) - expand)
        y1 = min(fd.NY - 1, max(ys) + expand)

        blk_trk, blk_via, soft_trk, soft_via = build_window_masks_d(
            x0, x1, y0, y1, net, track_w, clr_pad_via, clr_trk,
            all_pads, all_lines, all_vias, layer_ko, via_ko,
            protected_nets=protected_nets, soft_base_ids=soft_base_ids, allow_l16=allow_l16,
        )
        for l, gx, gy in all_pts:
            if x0 <= gx <= x1 and y0 <= gy <= y1:
                blk_trk[l, gy - y0, gx - x0] = False

        t_arr = list(target_set)
        tx_min, tx_max = min(t[1] for t in t_arr), max(t[1] for t in t_arr)
        ty_min, ty_max = min(t[2] for t in t_arr), max(t[2] for t in t_arr)
        h_mult = 1.85 if soft_base_ids is not None else 1.70

        def h_cost(gx, gy):
            dx = 0 if tx_min <= gx <= tx_max else min(abs(gx - tx_min), abs(gx - tx_max))
            dy = 0 if ty_min <= gy <= ty_max else min(abs(gy - ty_min), abs(gy - ty_max))
            mn, mx = (dx, dy) if dx < dy else (dy, dx)
            return int((5 * mx + 2 * mn) * h_mult)

        MOVES = [(1, 0, 5), (-1, 0, 5), (0, 1, 5), (0, -1, 5), (1, 1, 7), (1, -1, 7), (-1, 1, 7), (-1, -1, 7)]
        VIA_COST = 22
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
        if expand >= max(fd.NX, fd.NY):
            break
    return None


def find_clean_offpad_via(cx, cy, net, all_pads, all_lines, all_vias, via_ko, radius_list=(22.0, 28.0, 35.0, 44.0)):
    """Find a clean off-pad coordinate near (cx, cy) that satisfies exact V-pad, V-V, V-L, and via_ko."""
    cands = []
    for r in radius_list:
        for deg in range(0, 360, 15):
            rad = math.radians(deg)
            vx = round((cx + r * math.cos(rad)) / fd.GRID) * fd.GRID
            vy = round((cy + r * math.sin(rad)) / fd.GRID) * fd.GRID
            if vx < 30 or vx > fd.BOARD_W - 30 or vy < 30 or vy > fd.BOARD_H - 30:
                continue
            gx, gy = int(round(vx / fd.GRID)), int(round(vy / fd.GRID))
            if via_ko[gy, gx]:
                continue
            ok = True
            for p in all_pads:
                d = fd.dist_pt_rect(vx, vy, p["x"], p["y"], p["w"], p["h"])
                if d < 18.3:
                    ok = False
                    break
            if not ok:
                continue
            for v in all_vias:
                if math.hypot(vx - v["x"], vy - v["y"]) < 26.5:
                    ok = False
                    break
            if not ok:
                continue
            for tr in all_lines:
                if tr["net"] == net:
                    continue
                d_c = fd.dist_pt_seg(vx, vy, tr["startX"], tr["startY"], tr["endX"], tr["endY"])
                if d_c < tr["lineWidth"] * 0.5 + 12.01 + 6.5:
                    ok = False
                    break
            if ok:
                cands.append((r, vx, vy))
        if cands:
            cands.sort(key=lambda x: x[0])
            return cands[0][1], cands[0][2]
    return None


def stub_is_clear(x1, y1, x2, y2, w, net, layer, all_pads, all_lines, all_vias):
    rw = w * 0.5
    for p in all_pads:
        if p["net"] == net or (p["layer"] != 12 and p["layer"] != layer):
            continue
        for k in range(1, 10):
            t = k / 10.0
            if fd.dist_pt_rect(x1 + t * (x2 - x1), y1 + t * (y2 - y1), p["x"], p["y"], p["w"], p["h"]) < rw + 6.2:
                return False
    for tr in all_lines:
        if tr["net"] == net or tr["layer"] != layer:
            continue
        if fd.segs_intersect_or_close(x1, y1, x2, y2, tr["startX"], tr["startY"], tr["endX"], tr["endY"], rw + tr["lineWidth"] * 0.5 + 6.0):
            return False
    for v in all_vias:
        if v["net"] == net:
            continue
        if fd.dist_pt_seg(v["x"], v["y"], x1, y1, x2, y2) < rw + v["diameter"] * 0.5 + 6.2:
            return False
    return True


def dist_seg_rect(x1, y1, x2, y2, cx, cy, w, h):
    best = min(fd.dist_pt_rect(x1, y1, cx, cy, w, h), fd.dist_pt_rect(x2, y2, cx, cy, w, h))
    for k in range(1, 16):
        t = k / 16.0
        best = min(best, fd.dist_pt_rect(x1 + t * (x2 - x1), y1 + t * (y2 - y1), cx, cy, w, h))
    return best


def net_width(net):
    if net == "VM_18V":
        return 14.0
    if net in ("+5V",):
        return 16.0
    if net in ("+3V3", "+3V3_A", "AVDD_A", "AVDD_B", "AVDD_C", "VCAP1", "VCAP2", "Q1_GATE"):
        return 10.0
    if net.startswith(("SOA_", "SOB_", "SOC_", "HALL")):
        return 7.5
    return 7.5


def pip(x, y, poly):
    inside = False
    for i in range(len(poly)):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % len(poly)]
        if ((y1 > y) != (y2 > y)) and (x < (x2 - x1) * (y - y1) / (y2 - y1) + x1):
            inside = not inside
    return inside


def main():
    t0 = time.time()
    with open(IN_BOARD, encoding="utf-8-sig") as f:
        board = json.load(f)

    all_pads = []
    pads_by_net = defaultdict(list)
    for c in board["components"]:
        des = c["designator"]
        for p in c.get("pads", []):
            net = p.get("net") or ""
            rec = {
                "des": des, "pin": str(p["padNumber"]), "net": net,
                "layer": p["layer"], "x": p["x"], "y": p["y"], "w": p["width"], "h": p["height"],
            }
            all_pads.append(rec)
            if net:
                pads_by_net[net].append(rec)

    # 1. Cleanup 3 old dangling CPH_A/B/C stubs & duplicate/over-pad VM_18V segment
    del_ids = ["71e79cebac860558", "86170b0221ded7c9", "0adf0fbd941f54ec", "eb736c05ad4dc8d8"]
    rem_lines = [x for x in board["copper"]["lines"] if x["primitiveId"] not in set(del_ids)]
    rem_vias = list(board["copper"]["vias"])

    locked_ids = {x["primitiveId"] for x in rem_lines} | {x["primitiveId"] for x in rem_vias}
    protected_nets = {
        "VM_18V", "VIN_RAW", "VIN_FUSED", "BUCK_SW", "BUCK_BOOT", "BUCK_FB", "BUCK_COMP", "BUCK_RT",
        "+5V", "CANH", "CANL", "HSE_IN", "HSE_OUT",
        "MOT_U_A", "MOT_V_A", "MOT_W_A", "MOT_U_B", "MOT_V_B", "MOT_W_B", "MOT_U_C", "MOT_V_C", "MOT_W_C",
        "SW_BK_A", "SW_BK_B", "SW_BK_C", "FB_BK_A", "FB_BK_B", "FB_BK_C",
        "CPH_A", "CPL_A", "CP_A", "CPH_B", "CPL_B", "CP_B", "CPH_C", "CPL_C", "CP_C", "GND",
    }

    _, via_ko, layer_ko = build_stage_d_keepouts(board)
    added_lines = []
    added_vias = []
    cnt = 0

    def add_seg(net, layer, x1, y1, x2, y2, w):
        nonlocal cnt
        if math.hypot(x2 - x1, y2 - y1) < 0.2:
            return None
        cnt += 1
        rec = {
            "primitiveId": f"DL_{cnt}", "net": net, "layer": layer,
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
            "primitiveId": f"DV_{cnt}", "net": net,
            "x": round(vx, 2), "y": round(vy, 2),
            "holeDiameter": fd.VIA_HOLE, "diameter": fd.VIA_DIAM, "locked": False,
        }
        rem_vias.append(rec)
        added_vias.append(rec)
        return rec

    # Fix replaced VM_18V stub (C17.2=(625, 279.4) -> via (560, 280)) cleanly without crossing C17.2 twice
    add_seg("VM_18V", 1, 625.0, 279.4, 560.0, 280.0, 24.0)

    # 2. Stitch VM_18V pads on L1/L2 (including R10.2 outside vm_pts + ensure every L1 pad inside vm_pts has via to L16)
    def get_net_comps(net):
        nps = pads_by_net[net]
        nls = [x for x in rem_lines if x["net"] == net]
        nvs = [x for x in rem_vias if x["net"] == net]
        items = [("P", i, p) for i, p in enumerate(nps)] + [("L", i, l) for i, l in enumerate(nls)] + [("V", i, v) for i, v in enumerate(nvs)]
        n = len(items)
        par = list(range(n))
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
                if p["layer"] != 12 and p["layer"] != tr["layer"]:
                    continue
                if fd.dist_pt_rect(tr["startX"], tr["startY"], p["x"], p["y"], p["w"], p["h"]) <= r or fd.dist_pt_rect(tr["endX"], tr["endY"], p["x"], p["y"], p["w"], p["h"]) <= r:
                    uni(pi, ol + li)
            for vi, v in enumerate(nvs):
                if math.hypot(tr["startX"] - v["x"], tr["startY"] - v["y"]) <= v["diameter"] * 0.5 + 0.5 or math.hypot(tr["endX"] - v["x"], tr["endY"] - v["y"]) <= v["diameter"] * 0.5 + 0.5:
                    uni(ol + li, ov + vi)
            for lj in range(li + 1, len(nls)):
                tr2 = nls[lj]
                if tr["layer"] != tr2["layer"]:
                    continue
                if fd.segs_intersect_or_close(tr["startX"], tr["startY"], tr["endX"], tr["endY"], tr2["startX"], tr2["startY"], tr2["endX"], tr2["endY"], (tr["lineWidth"] + tr2["lineWidth"]) * 0.5 * 0.85):
                    uni(ol + li, ol + lj)
        for vi, v in enumerate(nvs):
            for pi, p in enumerate(nps):
                if fd.dist_pt_rect(v["x"], v["y"], p["x"], p["y"], p["w"], p["h"]) <= v["diameter"] * 0.5 + 0.5:
                    uni(pi, ov + vi)
        comps = defaultdict(list)
        for idx in range(n):
            comps[find(idx)].append(items[idx])
        return [c for c in comps.values() if any(k == "P" for k, _, _ in c)]

    # Helper to stitch pads inside a L16 pour using off-pad vias
    def stitch_pour_pads(net, poly_pts, via_w=12.0):
        stitched = 0
        for comp in get_net_comps(net):
            # Does this component already contain a via inside poly_pts or a TH pad inside poly_pts?
            has_plane = any(
                (k == "V" and pip(obj["x"], obj["y"], poly_pts))
                or (k == "P" and obj["layer"] == 12 and pip(obj["x"], obj["y"], poly_pts))
                for k, _, obj in comp
            )
            if has_plane:
                continue
            # Find any pad in this component strictly inside poly_pts
            cand_pads = [obj for k, _, obj in comp if k == "P" and obj["layer"] != 12 and pip(obj["x"], obj["y"], poly_pts)]
            for p in cand_pads:
                pos = find_clean_offpad_via(p["x"], p["y"], net, all_pads, rem_lines, rem_vias, via_ko)
                if pos and pip(pos[0], pos[1], poly_pts) and stub_is_clear(p["x"], p["y"], pos[0], pos[1], via_w, net, p["layer"], all_pads, rem_lines, rem_vias):
                    add_via(net, pos[0], pos[1])
                    add_seg(net, p["layer"], p["x"], p["y"], pos[0], pos[1], via_w)
                    stitched += 1
                    break
        print(f"Stitched {stitched} off-pad vias into L16 {net} pour")

    # Connect U3.2 -> U3.4 (+3V3) with 30 mil & add clean off-pad +3V3 vias near U3.4 (avoiding C24.1!)
    u3_2 = next(p for p in pads_by_net["+3V3"] if p["des"] == "U3" and p["pin"] == "2")
    u3_4 = next(p for p in pads_by_net["+3V3"] if p["des"] == "U3" and p["pin"] == "4")
    add_seg("+3V3", 1, u3_2["x"], u3_2["y"], u3_4["x"], u3_4["y"], 30.0)
    for dy_try in (-90.0, 90.0):
        pos = find_clean_offpad_via(u3_4["x"], u3_4["y"] + dy_try, "+3V3", all_pads, rem_lines, rem_vias, via_ko, radius_list=(10.0, 22.0, 35.0, 50.0))
        if pos and pip(pos[0], pos[1], P3V3_PTS) and stub_is_clear(u3_4["x"], u3_4["y"], pos[0], pos[1], 18.0, "+3V3", 1, all_pads, rem_lines, rem_vias):
            add_via("+3V3", pos[0], pos[1])
            add_seg("+3V3", 1, u3_4["x"], u3_4["y"], pos[0], pos[1], 18.0)

    stitch_pour_pads("VM_18V", VM_PTS, via_w=12.0)
    stitch_pour_pads("+3V3", P3V3_PTS, via_w=10.0)

    # Pre-fanout QFP pins (U1, U5, U6, U7) straight outward in staggered lengths BEFORE A* so neighbors never wall off pad mouths!
    def pre_fanout_qfps():
        qfp_centers = {}
        for comp in board["components"]:
            if comp["designator"] in ("U1", "U5", "U6", "U7"):
                qfp_centers[comp["designator"]] = (comp["x"], comp["y"])
        added_stubs = 0
        for p in all_pads:
            des = p["des"]
            if des not in qfp_centers or not p["net"] or p["net"] in protected_nets or p["net"] == "+3V3":
                continue
            if des in ("U5", "U6", "U7") and int(p["pin"]) < 21:
                continue  # Stage C already routed pins 1..20 cleanly
            # Skip if already connected by a line
            if any(l["net"] == p["net"] and l["layer"] == p["layer"] and fd.dist_pt_rect(l["startX"], l["startY"], p["x"], p["y"], p["w"], p["h"]) <= l["lineWidth"] * 0.5 + 1.0 for l in rem_lines):
                continue
            cx, cy = qfp_centers[des]
            if p["w"] > p["h"]:
                dx, dy = (-1.0 if p["x"] < cx else 1.0), 0.0
                tip = p["w"] * 0.5
            else:
                dx, dy = 0.0, (-1.0 if p["y"] < cy else 1.0)
                tip = p["h"] * 0.5
            tw = net_width(p["net"])
            pin_num = int(p["pin"])
            # Alternate short vs long straight escape so adjacent pins exit into distinct channels
            order_extras = (38.0, 18.0, 28.0) if pin_num % 2 == 0 else (18.0, 38.0, 28.0)
            for ext in order_extras:
                ex = round((p["x"] + dx * (tip + ext)) / fd.GRID) * fd.GRID
                ey = round((p["y"] + dy * (tip + ext)) / fd.GRID) * fd.GRID
                gx, gy = int(round(ex / fd.GRID)), int(round(ey / fd.GRID))
                if not (0 <= gx < fd.NX and 0 <= gy < fd.NY) or layer_ko[0, gy, gx]:
                    continue
                if stub_is_clear(p["x"], p["y"], ex, ey, tw, p["net"], 1, all_pads, rem_lines, rem_vias):
                    add_seg(p["net"], 1, p["x"], p["y"], ex, ey, tw)
                    added_stubs += 1
                    break
        print(f"Pre-fanned {added_stubs} straight staggered QFP escape stubs", flush=True)

    pre_fanout_qfps()

    def comp_nodes(comp, net, tw, ref_xy=None, max_pads=12):
        nodes = set()
        items_p = [o for k, _, o in comp if k == "P"]
        items_lv = [(k, o) for k, _, o in comp if k in ("L", "V")]
        if ref_xy is not None and len(items_p) > max_pads:
            items_p = sorted(items_p, key=lambda p: math.hypot(p["x"] - ref_xy[0], p["y"] - ref_xy[1]))[:max_pads]
            items_lv = sorted(
                items_lv,
                key=lambda ko: math.hypot((ko[1]["x"] if ko[0] == "V" else ko[1]["startX"]) - ref_xy[0], (ko[1]["y"] if ko[0] == "V" else ko[1]["startY"]) - ref_xy[1])
            )[:max_pads * 2]
        for k, obj in items_lv:
            if k == "L" and obj["layer"] in fd.L2IDX:
                lidx = fd.L2IDX[obj["layer"]]
                for px, py in ((obj["startX"], obj["startY"]), (obj["endX"], obj["endY"])):
                    gx, gy = int(round(px / fd.GRID)), int(round(py / fd.GRID))
                    if 0 <= gx < fd.NX and 0 <= gy < fd.NY and abs(gx * fd.GRID - px) < 0.6 and abs(gy * fd.GRID - py) < 0.6:
                        nodes.add((lidx, gx, gy))
            elif k == "V":
                gx, gy = int(round(obj["x"] / fd.GRID)), int(round(obj["y"] / fd.GRID))
                if 0 <= gx < fd.NX and 0 <= gy < fd.NY and abs(gx * fd.GRID - obj["x"]) < 0.6 and abs(gy * fd.GRID - obj["y"]) < 0.6:
                    nodes.add((0, gx, gy))
                    nodes.add((1, gx, gy))
        for obj in items_p:
            for nd in find_pad_entry(obj, tw, net, all_pads, rem_lines, rem_vias, layer_ko, via_ko):
                nodes.add(nd)
        return nodes

    def route_net(net, soft_ids=None, allow_l16=False, ripup_victims=False, ripup_pen=300, extra_prot=None):
        comps = get_net_comps(net)
        if len(comps) <= 1:
            return True, set()
        tw = net_width(net)
        prot = protected_nets | (extra_prot or set())
        if net in ("VM_18V", "+3V3", "+5V"):
            poly = VM_PTS if net == "VM_18V" else (P3V3_PTS if net == "+3V3" else P5V_PTS)
            plane_comps, non_plane_comps = [], []
            for c in comps:
                if any((k == "V" and pip(o["x"], o["y"], poly)) or (k == "P" and o["layer"] == 12 and pip(o["x"], o["y"], poly)) for k, _, o in c):
                    plane_comps.append(c)
                else:
                    non_plane_comps.append(c)
            if plane_comps:
                merged = [item for c in plane_comps for item in c]
                comps = [merged] + non_plane_comps
        if len(comps) <= 1:
            return True, set()

        displaced_nets = set()
        while len(comps) > 1:
            best_pair = None
            best_d = 1e9
            best_mid = None
            for i in range(len(comps)):
                psi = [o for k, _, o in comps[i] if k == "P"]
                for j in range(i + 1, len(comps)):
                    psj = [o for k, _, o in comps[j] if k == "P"]
                    for pi in psi:
                        for pj in psj:
                            d = math.hypot(pi["x"] - pj["x"], pi["y"] - pj["y"])
                            if d < best_d:
                                best_d = d
                                best_pair = (i, j)
                                best_mid = (pj["x"], pj["y"])
            i, j = best_pair
            na = comp_nodes(comps[i], net, tw, ref_xy=best_mid)
            nb = comp_nodes(comps[j], net, tw, ref_xy=best_mid)
            t_hop = time.time()
            path = astar_d(
                net, na, nb, tw, 6.4, 5.0,
                all_pads, rem_lines, rem_vias, layer_ko, via_ko,
                soft_base_ids=soft_ids, protected_nets=prot, ripup_penalty=ripup_pen, allow_l16=allow_l16,
            )
            if len(comps) > 8 or path is None:
                pj = [o for k, _, o in comps[j] if k == "P"][0]
                print(f"    hop {net} rem={len(comps)} -> {pj['des']}.{pj['pin']} d={best_d:.0f} {'OK' if path else 'FAIL'} {time.time()-t_hop:.2f}s", flush=True)
            if path is None:
                return False, displaced_nets
            trks, vs = fd.simplify_path(path)
            new_segs = []
            for end_node, c_idx in ((path[0], i), (path[-1], j)):
                lidx, gx, gy = end_node
                nx_m, ny_m = gx * fd.GRID, gy * fd.GRID
                lnum = fd.LAYERS[lidx]
                already = any(
                    (k == "V" and math.hypot(o["x"] - nx_m, o["y"] - ny_m) < 0.6)
                    or (k == "L" and o["layer"] == lnum and (math.hypot(o["startX"] - nx_m, o["startY"] - ny_m) < 0.6 or math.hypot(o["endX"] - nx_m, o["endY"] - ny_m) < 0.6))
                    for k, _, o in comps[c_idx]
                )
                if not already:
                    pads_c = [o for k, _, o in comps[c_idx] if k == "P" and (o["layer"] == 12 or o["layer"] == lnum)]
                    if pads_c:
                        p0 = min(pads_c, key=lambda p: math.hypot(p["x"] - nx_m, p["y"] - ny_m))
                        new_segs.append((lnum, p0["x"], p0["y"], nx_m, ny_m))
            new_segs.extend(trks)

            # If soft rip-up is active, evict collided unlocked Stage D segments/vias of non-protected nets
            if ripup_victims and soft_ids is not None:
                evict_l, evict_v = set(), set()
                rw = tw * 0.5
                for lnum, x1, y1, x2, y2 in new_segs:
                    for o in rem_lines:
                        if o["net"] != net and o["layer"] == lnum and o["primitiveId"] not in locked_ids and o["net"] not in prot:
                            if fd.segs_intersect_or_close(x1, y1, x2, y2, o["startX"], o["startY"], o["endX"], o["endY"], rw + o["lineWidth"] * 0.5 + 5.8):
                                evict_l.add(o["primitiveId"])
                                displaced_nets.add(o["net"])
                    for v in rem_vias:
                        if v["net"] != net and v["primitiveId"] not in locked_ids and v["net"] not in prot:
                            if fd.dist_pt_seg(v["x"], v["y"], x1, y1, x2, y2) < rw + v["diameter"] * 0.5 + 6.4:
                                evict_v.add(v["primitiveId"])
                                displaced_nets.add(o["net"] if False else v["net"])
                for vx, vy in vs:
                    for o in rem_lines:
                        if o["net"] != net and o["primitiveId"] not in locked_ids and o["net"] not in prot:
                            if fd.dist_pt_seg(vx, vy, o["startX"], o["startY"], o["endX"], o["endY"]) < fd.VIA_RAD + o["lineWidth"] * 0.5 + 6.4:
                                evict_l.add(o["primitiveId"])
                                displaced_nets.add(o["net"])
                if evict_l or evict_v:
                    rem_lines[:] = [x for x in rem_lines if x["primitiveId"] not in evict_l]
                    added_lines[:] = [x for x in added_lines if x["primitiveId"] not in evict_l]
                    rem_vias[:] = [x for x in rem_vias if x["primitiveId"] not in evict_v]
                    added_vias[:] = [x for x in added_vias if x["primitiveId"] not in evict_v]

            for lnum, x1, y1, x2, y2 in new_segs:
                add_seg(net, lnum, x1, y1, x2, y2, tw)
            for vx, vy in vs:
                add_via(net, vx, vy)
            comps[i] = comps[i] + comps[j]
            comps.pop(j)
        return True, displaced_nets

    # 3. Order remaining nets: QFP/DRV/Hall/Sense signals BEFORE wide L1 power rails (+3V3_A, AVDD_*, +3V3)
    all_nets = sorted(set(pads_by_net.keys()) - {"GND"} - protected_nets)
    def span(n):
        ps = pads_by_net[n]
        return max(p["x"] for p in ps) - min(p["x"] for p in ps) + max(p["y"] for p in ps) - min(p["y"] for p in ps)

    late_pwr = ["+3V3_A", "AVDD_A", "AVDD_B", "AVDD_C", "+3V3"]
    qfp_prio = [n for n in all_nets if n.startswith(("SOA_DRV_", "SOB_DRV_", "SOC_DRV_", "PWM_", "NSLEEP_", "NFAULT_", "DRVOFF_", "MODE_", "VBUS_ADC"))]
    sense_ext = [n for n in all_nets if n.startswith(("SOA_", "SOB_", "SOC_")) and n not in set(qfp_prio)]
    hall_nets = [n for n in all_nets if n.startswith("HALL")]
    other_sigs = [n for n in all_nets if n not in set(late_pwr) | set(qfp_prio) | set(sense_ext) | set(hall_nets)]
    ordered_nets = (
        ["VM_18V", "+5V"]
        + sorted(qfp_prio, key=span)
        + sorted(sense_ext, key=span)
        + sorted(hall_nets, key=span)
        + sorted(other_sigs, key=span)
        + late_pwr
    )

    failed = []
    for idx_n, n in enumerate(ordered_nets):
        ok, _ = route_net(n)
        print(f"  [{idx_n+1}/{len(ordered_nets)}] {n}: {'OK' if ok else 'FAIL'} ({len(added_lines)} lines, {time.time()-t0:.1f}s)", flush=True)
        if not ok:
            failed.append(n)
    print(f"Pass 1 (L1+L2 strict): routed {len(ordered_nets)-len(failed)}/{len(ordered_nets)}, failed={len(failed)}: {failed}", flush=True)

    # Pass 2: anti-pingpong rip-up-and-reroute (0-victim L1+L2 -> 0-victim L16 -> penalized rip-up with cap)
    failed2 = []
    reroute_queue = list(failed)
    ripup_count = defaultdict(int)
    recently_ripped = set()
    iters = 0
    while reroute_queue and iters < 80:
        iters += 1
        n = reroute_queue.pop(0)
        # Try 0-victim clean route first (L1+L2, then unpoured L16)
        ok, victims = route_net(n, soft_ids=None, allow_l16=False)
        mode = "clean"
        if not ok:
            ok, victims = route_net(n, soft_ids=None, allow_l16=True)
            mode = "L16"
        if not ok and ripup_count[n] < 2:
            ripup_count[n] += 1
            ok, victims = route_net(n, soft_ids=locked_ids, allow_l16=True, ripup_victims=True, ripup_pen=300, extra_prot=recently_ripped)
            if not ok:
                # Fallback without recently_ripped restriction once
                ok, victims = route_net(n, soft_ids=locked_ids, allow_l16=True, ripup_victims=True, ripup_pen=300)
            mode = f"rip#{ripup_count[n]}"
        print(f"  [Pass2 {iters}] {n} ({mode}): {'OK' if ok else 'FAIL'} victims={sorted(victims)}", flush=True)
        if not ok:
            if n not in failed2:
                failed2.append(n)
        else:
            recently_ripped.add(n)
            if len(recently_ripped) > 8:
                recently_ripped.pop()
            for v in sorted(victims):
                if v not in reroute_queue:
                    reroute_queue.append(v)
    for rem_n in reroute_queue:
        if rem_n not in failed2:
            failed2.append(rem_n)
    if failed:
        print(f"Pass 2 (Anti-pingpong + unpoured L16): failed={len(failed2)}: {failed2}", flush=True)

    # 4. Non-pad GND stitching vias across open board grid (L1<->L15<->L2 via pours!)
    gnd_vias = 0
    for gx in range(300, 3700, 320):
        for gy in range(250, 2550, 320):
            vx, vy = float(gx), float(gy)
            grid_x, grid_y = int(round(vx / fd.GRID)), int(round(vy / fd.GRID))
            if via_ko[grid_y, grid_x]:
                pos = find_clean_offpad_via(vx, vy, "GND", all_pads, rem_lines, rem_vias, via_ko, radius_list=(25.0, 45.0, 70.0))
                if not pos:
                    continue
                vx, vy = pos
            else:
                if any(fd.dist_pt_rect(vx, vy, p["x"], p["y"], p["w"], p["h"]) < 18.5 for p in all_pads):
                    continue
                if any(math.hypot(vx - v["x"], vy - v["y"]) < 27.0 for v in rem_vias):
                    continue
                if any(fd.dist_pt_seg(vx, vy, tr["startX"], tr["startY"], tr["endX"], tr["endY"]) < tr["lineWidth"] * 0.5 + 19.0 for tr in rem_lines if tr["net"] != "GND"):
                    continue
            add_via("GND", vx, vy)
            gnd_vias += 1
    print(f"Added {gnd_vias} non-pad L1<->L15<->L2 GND stitching vias")

    # 5. Exact clearance check over all newly added Stage D lines & vias
    errs = []
    for i, tr in enumerate(added_lines):
        net, lnum, rw = tr["net"], tr["layer"], tr["lineWidth"] * 0.5
        for p in all_pads:
            if p["net"] == net or (p["layer"] != 12 and p["layer"] != lnum):
                continue
            if dist_seg_rect(tr["startX"], tr["startY"], tr["endX"], tr["endY"], p["x"], p["y"], p["w"], p["h"]) - rw < 5.9:
                errs.append(f"L-pad {net} L{lnum} vs {p['des']}_{p['pin']}")
        for o in rem_lines:
            if o["primitiveId"] == tr["primitiveId"] or o["net"] == net or o["layer"] != lnum:
                continue
            if fd.segs_intersect_or_close(tr["startX"], tr["startY"], tr["endX"], tr["endY"], o["startX"], o["startY"], o["endX"], o["endY"], rw + o["lineWidth"] * 0.5 + 5.8):
                errs.append(f"L-L {net} vs {o['net']} L{lnum}")
    for v in added_vias:
        vx, vy, vr, vh = v["x"], v["y"], v["diameter"] * 0.5, v["holeDiameter"] * 0.5
        for p in all_pads:
            if (p["des"], p["pin"]) in EPAD_ALLOW:
                continue
            d = fd.dist_pt_rect(vx, vy, p["x"], p["y"], p["w"], p["h"])
            if p["net"] == v["net"] and d < vr + 1.5:
                errs.append(f"VIA-IN-PAD {v['net']} on {p['des']}_{p['pin']} d={d:.1f}")
            elif p["net"] != v["net"] and d - vr < 5.9:
                errs.append(f"V-pad {v['net']} vs {p['des']}_{p['pin']} d={d-vr:.1f}")
        for tr in rem_lines:
            if tr["net"] == v["net"]:
                continue
            d_c = fd.dist_pt_seg(vx, vy, tr["startX"], tr["startY"], tr["endX"], tr["endY"])
            if d_c - vr - tr["lineWidth"] * 0.5 < 5.9:
                errs.append(f"V-L {v['net']}({vx},{vy}) vs {tr['net']}")
    print(f"STAGE D EXACT CHECK: {len(errs)} errors, {len(added_lines)} lines, {len(added_vias)} vias in {time.time()-t0:.1f}s")
    if errs:
        print("  sample errs:", errs[:15])

    # 6. Emit chunked apply playbooks (del old stubs -> add vias & lines -> L1 & L2 GND pours)
    steps = [{"id": "del_stubs", "action": "pcb.route.delete", "payload": {"primitiveIds": del_ids}}]
    for i, v in enumerate(added_vias):
        steps.append({"id": f"dv{i+1}", "action": "pcb.via.create", "payload": {"x": v["x"], "y": v["y"], "holeDiameter": v["holeDiameter"], "diameter": v["diameter"], "net": v["net"]}})
    for i, l in enumerate(added_lines):
        steps.append({"id": f"dl{i+1}", "action": "pcb.line.create", "payload": {"layer": l["layer"], "startX": l["startX"], "startY": l["startY"], "endX": l["endX"], "endY": l["endY"], "lineWidth": l["lineWidth"], "net": l["net"]}})
    steps.append({"id": "pour_L1_GND", "action": "pcb.pour.create", "payload": {"layer": 1, "net": "GND", "points": [[15, 15], [3925, 15], [3925, 2745], [15, 2745]]}})
    steps.append({"id": "pour_L2_GND", "action": "pcb.pour.create", "payload": {"layer": 2, "net": "GND", "points": [[15, 15], [3925, 15], [3925, 2745], [15, 2745]]}})

    chunk_sz = 350
    chunks = []
    for ci in range(0, len(steps), chunk_sz):
        p = os.path.join(OUT_DIR, f"v2_route_chunk_{ci//chunk_sz + 1}.json")
        with open(p, "w", encoding="utf-8") as f:
            json.dump({"version": 1, "meta": {"name": f"v2_route_{ci//chunk_sz+1}", "doc": PCB_DOC}, "defaults": {"timeoutSec": 30, "retry": 1}, "steps": steps[ci : ci + chunk_sz]}, f, indent=2)
        chunks.append(p)
    print(f"Wrote {len(chunks)} playbook chunk(s), {len(steps)} total steps:", chunks)


if __name__ == "__main__":
    main()
