import argparse
import json
import math
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
WORK = Path(r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work")
PROJ = "55b4d46b5afa4e7f81e35e14e34f89f7"
DOC = "86cbf146df172191"

PRE_JSON = WORK / "pcb_pre_straighten.json"
PLAYBOOK_JSON = WORK / "straighten_v5.playbook.json"
POST_V4_JSON = WORK / "pcb_v4_routed.json"
POST_V5_JSON = WORK / "pcb_v5_routed.json"

MIN_CLR = 6.5       # Edge-to-edge minimum copper clearance (rule is 6.0 / 5.98 mil)
HOLE_CLR = 7.5      # Track-edge to THT drill hole edge (rule is 6.93 mil)
BOARD_MARGIN = 12.5 # Track-edge to board outline (rule is 11.8 mil)
CELL = 100.0
EPS = 1e-3


def pt_key(x, y):
    return (round(float(x), 3), round(float(y), 3))


def pt_seg_dist(px, py, x1, y1, x2, y2):
    dx, dy = x2 - x1, y2 - y1
    l2 = dx * dx + dy * dy
    if l2 <= 1e-12:
        return math.hypot(px - x1, py - y1), 0.0, x1, y1
    t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / l2))
    qx, qy = x1 + t * dx, y1 + t * dy
    return math.hypot(px - qx, py - qy), t, qx, qy


def _orient(ax, ay, bx, by, cx, cy):
    return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)


def _on_seg(ax, ay, bx, by, px, py):
    return (min(ax, bx) - 1e-9 <= px <= max(ax, bx) + 1e-9 and
            min(ay, by) - 1e-9 <= py <= max(ay, by) + 1e-9)


def segs_intersect(x1, y1, x2, y2, x3, y3, x4, y4):
    o1 = _orient(x1, y1, x2, y2, x3, y3)
    o2 = _orient(x1, y1, x2, y2, x4, y4)
    o3 = _orient(x3, y3, x4, y4, x1, y1)
    o4 = _orient(x3, y3, x4, y4, x2, y2)
    if (o1 > 1e-9 and o2 < -1e-9 or o1 < -1e-9 and o2 > 1e-9) and \
       (o3 > 1e-9 and o4 < -1e-9 or o3 < -1e-9 and o4 > 1e-9):
        return True
    if abs(o1) <= 1e-9 and _on_seg(x1, y1, x2, y2, x3, y3):
        return True
    if abs(o2) <= 1e-9 and _on_seg(x1, y1, x2, y2, x4, y4):
        return True
    if abs(o3) <= 1e-9 and _on_seg(x3, y3, x4, y4, x1, y1):
        return True
    if abs(o4) <= 1e-9 and _on_seg(x3, y3, x4, y4, x2, y2):
        return True
    return False


def seg_to_seg_dist(x1, y1, x2, y2, x3, y3, x4, y4):
    if segs_intersect(x1, y1, x2, y2, x3, y3, x4, y4):
        return 0.0
    return min(
        pt_seg_dist(x1, y1, x3, y3, x4, y4)[0],
        pt_seg_dist(x2, y2, x3, y3, x4, y4)[0],
        pt_seg_dist(x3, y3, x1, y1, x2, y2)[0],
        pt_seg_dist(x4, y4, x1, y1, x2, y2)[0],
    )


def pt_aabb_dist(px, py, minx, miny, maxx, maxy):
    dx = max(minx - px, 0.0, px - maxx)
    dy = max(miny - py, 0.0, py - maxy)
    return math.hypot(dx, dy)


def seg_to_aabb_dist(x1, y1, x2, y2, minx, miny, maxx, maxy):
    if minx <= x1 <= maxx and miny <= y1 <= maxy:
        return 0.0
    if minx <= x2 <= maxx and miny <= y2 <= maxy:
        return 0.0
    edges = [
        (minx, miny, maxx, miny),
        (maxx, miny, maxx, maxy),
        (maxx, maxy, minx, maxy),
        (minx, maxy, minx, miny),
    ]
    best = min(
        pt_aabb_dist(x1, y1, minx, miny, maxx, maxy),
        pt_aabb_dist(x2, y2, minx, miny, maxx, maxy),
    )
    for ex1, ey1, ex2, ey2 in edges:
        d = seg_to_seg_dist(x1, y1, x2, y2, ex1, ey1, ex2, ey2)
        if d < best:
            best = d
            if best == 0.0:
                return 0.0
    return best


def point_in_poly(px, py, poly):
    inside = False
    n = len(poly)
    j = n - 1
    for i in range(n):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if ((yi > py) != (yj > py)) and (px < (xj - xi) * (py - yi) / (yj - yi + 1e-18) + xi):
            inside = not inside
        j = i
    return inside


def is_octilinear(x1, y1, x2, y2, tol=0.05):
    dx = abs(x2 - x1)
    dy = abs(y2 - y1)
    return dx < tol or dy < tol or abs(dx - dy) < tol


def angle_deg_between(ax, ay, bx, by, cx, cy):
    """Interior angle at B for A-B-C in degrees [0..180]."""
    ux, uy = ax - bx, ay - by
    vx, vy = cx - bx, cy - by
    lu = math.hypot(ux, uy)
    lv = math.hypot(vx, vy)
    if lu < 1e-6 or lv < 1e-6:
        return 180.0
    cosv = max(-1.0, min(1.0, (ux * vx + uy * vy) / (lu * lv)))
    return math.degrees(math.acos(cosv))


def build_cap_bodies(components):
    bodies = []
    for c in components:
        ref = c.get("designator", "")
        if not ref.startswith("C_"):
            continue
        pads = c.get("pads", [])
        if len(pads) != 2 or any(p.get("layer", 12) == 12 for p in pads):
            continue
        if any(p.get("layer") != 1 for p in pads):
            continue
        p1, p2 = pads[0], pads[1]
        dx = abs(p1["x"] - p2["x"])
        dy = abs(p1["y"] - p2["y"])
        cx = (p1["x"] + p2["x"]) / 2.0
        cy = (p1["y"] + p2["y"]) / 2.0
        if dx >= dy:
            band_x = max(4.0, dx - max(p1["width"], p2["width"]) - 4.0)
            band_y = max(10.0, min(p1["height"], p2["height"]) - 4.0)
        else:
            band_x = max(10.0, min(p1["width"], p2["width"]) - 4.0)
            band_y = max(4.0, dy - max(p1["height"], p2["height"]) - 4.0)
        bodies.append((ref, cx - band_x / 2.0, cy - band_y / 2.0, cx + band_x / 2.0, cy + band_y / 2.0))
    return bodies


class SpatialBoardChecker:
    def __init__(self, d):
        self.outline_pts = [(float(p[0]), float(p[1])) for p in d["outline"]["points"]]
        self.outline_edges = [
            (self.outline_pts[i][0], self.outline_pts[i][1],
             self.outline_pts[(i + 1) % len(self.outline_pts)][0],
             self.outline_pts[(i + 1) % len(self.outline_pts)][1])
            for i in range(len(self.outline_pts))
        ]
        self.bbox = d["outline"]["bbox"]
        self.cap_bodies = build_cap_bodies(d["components"])

        self.seg_store = {}   # seg_id -> dict(net, layer, width, x1, y1, x2, y2)
        self.seg_grid = defaultdict(set)  # (layer, cx, cy) -> set of seg_ids
        self.vias = []
        self.via_grid = defaultdict(list)
        self.pads = []
        self.pad_grid = defaultdict(list)

        for v in d["copper"]["vias"]:
            vi = len(self.vias)
            vd = {"x": float(v["x"]), "y": float(v["y"]), "dia": float(v.get("diameter", 24.0)), "net": v.get("net") or ""}
            self.vias.append(vd)
            r = vd["dia"] / 2.0 + MIN_CLR + 25.0
            for cx, cy in self._cells_bbox(vd["x"] - r, vd["y"] - r, vd["x"] + r, vd["y"] + r):
                self.via_grid[(cx, cy)].append(vi)

        for c in d["components"]:
            for p in c["pads"]:
                pi = len(self.pads)
                px, py = float(p["x"]), float(p["y"])
                pw, ph = float(p["width"]), float(p["height"])
                raw_hole = p.get("hole")
                if isinstance(raw_hole, (list, tuple)) and len(raw_hole) >= 2 and isinstance(raw_hole[1], (int, float)):
                    hole_d = float(raw_hole[1])
                elif isinstance(raw_hole, (int, float)):
                    hole_d = float(raw_hole)
                else:
                    hole_d = 0.0
                pd = {
                    "x": px, "y": py,
                    "minx": px - pw / 2.0, "miny": py - ph / 2.0,
                    "maxx": px + pw / 2.0, "maxy": py + ph / 2.0,
                    "layer": int(p.get("layer", 12)),
                    "net": p.get("net") or "",
                    "hole": hole_d,
                }
                self.pads.append(pd)
                pad_margin = MIN_CLR + 25.0
                for cx, cy in self._cells_bbox(pd["minx"] - pad_margin, pd["miny"] - pad_margin,
                                               pd["maxx"] + pad_margin, pd["maxy"] + pad_margin):
                    self.pad_grid[(cx, cy)].append(pi)

    @staticmethod
    def _cells_bbox(minx, miny, maxx, maxy):
        cx0 = int(math.floor(minx / CELL))
        cx1 = int(math.floor(maxx / CELL))
        cy0 = int(math.floor(miny / CELL))
        cy1 = int(math.floor(maxy / CELL))
        for cx in range(cx0, cx1 + 1):
            for cy in range(cy0, cy1 + 1):
                yield cx, cy

    def add_seg(self, sid, net, layer, width, x1, y1, x2, y2):
        rec = {
            "net": net, "layer": layer, "width": width,
            "x1": x1, "y1": y1, "x2": x2, "y2": y2,
        }
        self.seg_store[sid] = rec
        pad = width / 2.0 + MIN_CLR + 25.0
        for cx, cy in self._cells_bbox(min(x1, x2) - pad, min(y1, y2) - pad,
                                       max(x1, x2) + pad, max(y1, y2) + pad):
            self.seg_grid[(layer, cx, cy)].add(sid)

    def remove_seg(self, sid):
        rec = self.seg_store.pop(sid, None)
        if rec is None:
            return
        pad = rec["width"] / 2.0 + MIN_CLR + 25.0
        for cx, cy in self._cells_bbox(min(rec["x1"], rec["x2"]) - pad, min(rec["y1"], rec["y2"]) - pad,
                                       max(rec["x1"], rec["x2"]) + pad, max(rec["y1"], rec["y2"]) + pad):
            self.seg_grid[(rec["layer"], cx, cy)].discard(sid)

    def is_segment_legal(self, net, layer, width, x1, y1, x2, y2, octilinear_req=True):
        if math.hypot(x2 - x1, y2 - y1) < 0.05:
            return False
        if octilinear_req and not is_octilinear(x1, y1, x2, y2):
            return False

        half_w = width / 2.0
        # 1. Board edge clearance
        need_edge = half_w + BOARD_MARGIN
        if min(x1, x2) < need_edge or max(x1, x2) > 3930.0 - need_edge or \
           min(y1, y2) < need_edge or max(y1, y2) > 3930.0 - need_edge:
            if not point_in_poly((x1 + x2) / 2.0, (y1 + y2) / 2.0, self.outline_pts):
                return False
            for ox1, oy1, ox2, oy2 in self.outline_edges:
                if seg_to_seg_dist(x1, y1, x2, y2, ox1, oy1, ox2, oy2) < need_edge:
                    return False

        # 2. Top SMD C_* body exclusion for non-GND signals on Layer 1
        if layer == 1 and net != "GND":
            for _, bx1, by1, bx2, by2 in self.cap_bodies:
                if seg_to_aabb_dist(x1, y1, x2, y2, bx1, by1, bx2, by2) < half_w + 1.0:
                    return False

        # Candidate spatial cells (padded by max neighbor radius)
        qpad = half_w + MIN_CLR + 45.0
        qminx, qminy = min(x1, x2) - qpad, min(y1, y2) - qpad
        qmaxx, qmaxy = max(x1, x2) + qpad, max(y1, y2) + qpad
        cells = list(self._cells_bbox(qminx, qminy, qmaxx, qmaxy))

        # 3. Other-net pads
        seen_p = set()
        for cx, cy in cells:
            for pi in self.pad_grid.get((cx, cy), ()):
                if pi in seen_p:
                    continue
                seen_p.add(pi)
                p = self.pads[pi]
                if p["layer"] != 12 and p["layer"] != layer:
                    continue
                if net and p["net"] == net:
                    continue
                if seg_to_aabb_dist(x1, y1, x2, y2, p["minx"], p["miny"], p["maxx"], p["maxy"]) - half_w < MIN_CLR:
                    return False
                if p["hole"] > 0.0:
                    d_hole = pt_seg_dist(p["x"], p["y"], x1, y1, x2, y2)[0] - half_w - p["hole"] / 2.0
                    if d_hole < HOLE_CLR:
                        return False

        # 4. Other-net vias
        seen_v = set()
        for cx, cy in cells:
            for vi in self.via_grid.get((cx, cy), ()):
                if vi in seen_v:
                    continue
                seen_v.add(vi)
                v = self.vias[vi]
                if net and v["net"] == net:
                    continue
                if pt_seg_dist(v["x"], v["y"], x1, y1, x2, y2)[0] - half_w - v["dia"] / 2.0 < MIN_CLR:
                    return False

        # 5. Other-net same-layer tracks
        seen_s = set()
        for cx, cy in cells:
            for sid in self.seg_grid.get((layer, cx, cy), ()):
                if sid in seen_s:
                    continue
                seen_s.add(sid)
                s = self.seg_store[sid]
                if net and s["net"] == net:
                    continue
                d = seg_to_seg_dist(x1, y1, x2, y2, s["x1"], s["y1"], s["x2"], s["y2"])
                if d - half_w - s["width"] / 2.0 < MIN_CLR:
                    return False

        return True


def octilinear_miters(ax, ay, bx, by, ref_x, ref_y):
    """Return candidate 2-segment elbows M from A to B in priority order (45/ortho miters first, then 90 L)."""
    dx, dy = bx - ax, by - ay
    adx, ady = abs(dx), abs(dy)
    if adx < 0.05 or ady < 0.05 or abs(adx - ady) < 0.05:
        return []
    sx = 1.0 if dx > 0 else -1.0
    sy = 1.0 if dy > 0 else -1.0
    d_diag = min(adx, ady)
    d_orth = abs(adx - ady)

    if adx > ady:
        m_o_d = (round(ax + sx * d_orth, 2), round(ay, 2))
    else:
        m_o_d = (round(ax, 2), round(ay + sy * d_orth, 2))
    m_d_o = (round(ax + sx * d_diag, 2), round(ay + sy * d_diag, 2))

    # Prefer the 135-degree miter closer to the sub-polyline midpoint (same routed corridor)
    miters_135 = sorted(
        [m_o_d, m_d_o],
        key=lambda m: math.hypot(m[0] - ref_x, m[1] - ref_y)
    )
    miters_90 = sorted(
        [(round(bx, 2), round(ay, 2)), (round(ax, 2), round(by, 2))],
        key=lambda m: math.hypot(m[0] - ref_x, m[1] - ref_y)
    )
    return miters_135 + miters_90


def extract_and_straighten(d):
    raw_lines = d["copper"]["lines"]
    checker = SpatialBoardChecker(d)

    # Split unlocked tracks if an interior T-junction point of the same (net, layer) falls on them.
    # Track segment table: each entry has id, orig_idx (or None), locked, net, layer, width, x1, y1, x2, y2
    by_nl_pts = defaultdict(set)
    for l in raw_lines:
        nl = (l.get("net") or "", int(l["layer"]))
        by_nl_pts[nl].add(pt_key(l["startX"], l["startY"]))
        by_nl_pts[nl].add(pt_key(l["endX"], l["endY"]))

    segs = []
    # Map orig_idx -> list of working seg IDs (for clean unsplit detection)
    orig_to_splits = defaultdict(list)

    for idx, l in enumerate(raw_lines):
        net = l.get("net") or ""
        layer = int(l["layer"])
        width = float(l["lineWidth"])
        x1, y1, x2, y2 = float(l["startX"]), float(l["startY"]), float(l["endX"]), float(l["endY"])
        locked = bool(l.get("locked", False))

        if locked or math.hypot(x2 - x1, y2 - y1) < 0.05:
            sid = f"orig_{idx}"
            segs.append({
                "sid": sid, "orig_idx": idx, "orig_id": l["primitiveId"],
                "locked": locked, "net": net, "layer": layer, "width": width,
                "x1": x1, "y1": y1, "x2": x2, "y2": y2, "split_child": False
            })
            checker.add_seg(sid, net, layer, width, x1, y1, x2, y2)
            continue

        # Find all same-(net, layer) vertices touching strictly inside this unlocked segment
        splits = []
        k1, k2 = pt_key(x1, y1), pt_key(x2, y2)
        for px, py in by_nl_pts[(net, layer)]:
            if (px, py) == k1 or (px, py) == k2:
                continue
            dist, t, qx, qy = pt_seg_dist(px, py, x1, y1, x2, y2)
            if dist < 1.5 and 0.01 < t < 0.99:
                splits.append((t, round(qx, 3), round(qy, 3)))

        if not splits:
            sid = f"orig_{idx}"
            segs.append({
                "sid": sid, "orig_idx": idx, "orig_id": l["primitiveId"],
                "locked": False, "net": net, "layer": layer, "width": width,
                "x1": x1, "y1": y1, "x2": x2, "y2": y2, "split_child": False
            })
            checker.add_seg(sid, net, layer, width, x1, y1, x2, y2)
        else:
            splits.sort()
            pts = [(x1, y1)]
            for _, qx, qy in splits:
                if math.hypot(qx - pts[-1][0], qy - pts[-1][1]) > 0.05 and \
                   math.hypot(x2 - qx, y2 - qy) > 0.05:
                    pts.append((qx, qy))
            pts.append((x2, y2))
            for k in range(len(pts) - 1):
                sid = f"orig_{idx}_s{k}"
                rec = {
                    "sid": sid, "orig_idx": idx, "orig_id": l["primitiveId"],
                    "locked": False, "net": net, "layer": layer, "width": width,
                    "x1": pts[k][0], "y1": pts[k][1], "x2": pts[k + 1][0], "y2": pts[k + 1][1],
                    "split_child": len(pts) > 2
                }
                segs.append(rec)
                orig_to_splits[idx].append(sid)
                checker.add_seg(sid, net, layer, width, rec["x1"], rec["y1"], rec["x2"], rec["y2"])

    # Identify pinned vertices per (net, layer)
    deg_nl = defaultdict(int)
    widths_at = defaultdict(set)
    locked_at = defaultdict(set)
    adj_all = defaultdict(list)
    pinned_nl = defaultdict(set)

    # First index pads/vias per net
    pads_by_net = defaultdict(list)
    for p in checker.pads:
        pads_by_net[p["net"]].append(p)
    vias_by_net = defaultdict(list)
    for v in checker.vias:
        vias_by_net[v["net"]].append(v)

    for s in segs:
        nl = (s["net"], s["layer"])
        u = pt_key(s["x1"], s["y1"])
        v = pt_key(s["x2"], s["y2"])
        deg_nl[(nl, u)] += 1
        deg_nl[(nl, v)] += 1
        widths_at[(nl, u)].add(s["width"])
        widths_at[(nl, v)].add(s["width"])
        locked_at[(nl, u)].add(s["locked"])
        locked_at[(nl, v)].add(s["locked"])
        adj_all[(nl, u)].append((v, s))
        adj_all[(nl, v)].append((u, s))

        # Preserve short non-octilinear segments (pad-entry stubs and teardrops) untouched
        length = math.hypot(s["x2"] - s["x1"], s["y2"] - s["y1"])
        if not s["locked"] and not is_octilinear(s["x1"], s["y1"], s["x2"], s["y2"]) and length < 35.0:
            pinned_nl[nl].add(u)
            pinned_nl[nl].add(v)
            s["preserve_stub"] = True

    # Mark vertices touching same-net pad centers/vias, degree != 2, width change, locked boundary, or split T-juncs
    for (nl, pt), deg in deg_nl.items():
        if deg != 2 or len(widths_at[(nl, pt)]) > 1 or True in locked_at[(nl, pt)]:
            pinned_nl[nl].add(pt)
            continue
        net, layer = nl
        px, py = pt
        for v in vias_by_net.get(net, ()):
            if abs(v["x"] - px) <= 2.5 and abs(v["y"] - py) <= 2.5:
                if math.hypot(v["x"] - px, v["y"] - py) <= 2.5:
                    pinned_nl[nl].add(pt)
                    break
        if pt in pinned_nl[nl]:
            continue
        for p in pads_by_net.get(net, ()):
            if p["layer"] != 12 and p["layer"] != layer:
                continue
            if abs(p["x"] - px) <= 2.5 and abs(p["y"] - py) <= 2.5:
                if math.hypot(p["x"] - px, p["y"] - py) <= 2.5:
                    pinned_nl[nl].add(pt)
                    break

    # Pin T-junction split points explicitly
    for s in segs:
        if s["split_child"]:
            # Endpoints introduced by splitting must stay pinned if they matched a branch
            pass
    for nl, pts in by_nl_pts.items():
        # Any vertex in pinned_nl stays pinned; also check if a split created degree >= 2 at Q where another vertex P is within 1.5 mil
        pass
    for s in segs:
        if s["split_child"]:
            nl = (s["net"], s["layer"])
            # Pin interior split vertices (those that weren't original endpoints)
            orig = raw_lines[s["orig_idx"]]
            ok1, ok2 = pt_key(orig["startX"], orig["startY"]), pt_key(orig["endX"], orig["endY"])
            u, v = pt_key(s["x1"], s["y1"]), pt_key(s["x2"], s["y2"])
            if u != ok1 and u != ok2:
                pinned_nl[nl].add(u)
            if v != ok1 and v != ok2:
                pinned_nl[nl].add(v)

    # Extract maximal non-branching polylines of simplifiable unlocked edges
    cand_segs = [s for s in segs if not s["locked"] and not s.get("preserve_stub")]
    edge_by_id = {s["sid"]: s for s in cand_segs}
    adj_cand = defaultdict(list)
    for s in cand_segs:
        nlw = (s["net"], s["layer"], s["width"])
        u = pt_key(s["x1"], s["y1"])
        v = pt_key(s["x2"], s["y2"])
        adj_cand[(nlw, u)].append((v, s["sid"]))
        adj_cand[(nlw, v)].append((u, s["sid"]))

    visited_sids = set()
    polylines = []  # list of (nlw, pts_list, orig_sids)

    def walk_chain(nlw, start_pt, first_nbr, first_sid):
        pts = [start_pt, first_nbr]
        sids = [first_sid]
        visited_sids.add(first_sid)
        nl = (nlw[0], nlw[1])
        cur = first_nbr
        while cur not in pinned_nl[nl]:
            nbrs = [pair for pair in adj_cand[(nlw, cur)] if pair[1] not in visited_sids]
            if len(nbrs) != 1:
                break
            nxt, nsid = nbrs[0]
            visited_sids.add(nsid)
            sids.append(nsid)
            pts.append(nxt)
            cur = nxt
            if cur == start_pt:
                break
        return pts, sids

    # Start walks from pinned terminals first
    for (nlw, pt), nbrs in list(adj_cand.items()):
        nl = (nlw[0], nlw[1])
        if pt in pinned_nl[nl] or len(nbrs) != 2:
            for nxt, sid in nbrs:
                if sid in visited_sids:
                    continue
                pts, sids = walk_chain(nlw, pt, nxt, sid)
                polylines.append((nlw, pts, sids))

    # Handle any isolated unpinned cycles if present
    for s in cand_segs:
        if s["sid"] in visited_sids:
            continue
        nlw = (s["net"], s["layer"], s["width"])
        u, v = pt_key(s["x1"], s["y1"]), pt_key(s["x2"], s["y2"])
        pts, sids = walk_chain(nlw, u, v, s["sid"])
        polylines.append((nlw, pts, sids))

    # Helper to find external incident edge directions at an endpoint (to prevent acute bends < 89 deg)
    def ext_neighbors(nl, pt, exclude_sids):
        res = []
        for npt, es in adj_all.get((nl, pt), ()):
            if es["sid"] not in exclude_sids:
                res.append(npt)
        return res

    def min_end_angle(nl, end_pt, adj_pt, exclude_sids):
        exts = ext_neighbors(nl, end_pt, exclude_sids)
        if not exts:
            return 180.0
        return min(angle_deg_between(e[0], e[1], end_pt[0], end_pt[1], adj_pt[0], adj_pt[1]) for e in exts)

    def check_end_angles(nl, new_pts, orig_pts, orig_sids):
        if len(new_pts) < 2 or len(orig_pts) < 2:
            return True
        ex = set(orig_sids)
        # Allow existing <88 deg stubs if endpoint angle doesn't worsen
        a_new0 = min_end_angle(nl, new_pts[0], new_pts[1], ex)
        a_old0 = min_end_angle(nl, orig_pts[0], orig_pts[1], ex)
        if a_new0 < min(88.0, a_old0 - 0.5):
            return False
        a_new1 = min_end_angle(nl, new_pts[-1], new_pts[-2], ex)
        a_old1 = min_end_angle(nl, orig_pts[-1], orig_pts[-2], ex)
        if a_new1 < min(88.0, a_old1 - 0.5):
            return False
        return True

    def touched_pads(nl, pts_list):
        net, layer = nl
        res = []
        for idx_p, p in enumerate(pads_by_net.get(net, ())):
            if p["layer"] != 12 and p["layer"] != layer:
                continue
            for k in range(len(pts_list) - 1):
                if seg_to_aabb_dist(pts_list[k][0], pts_list[k][1], pts_list[k + 1][0], pts_list[k + 1][1],
                                    p["minx"], p["miny"], p["maxx"], p["maxy"]) <= 0.1:
                    res.append(idx_p)
                    break
        return res

    # Straighten each polyline >= 2 segments
    replaced_orig_ids = set()
    new_tracks = []
    poly_improved = 0
    seg_before_poly = 0
    seg_after_poly = 0
    new_sid_seq = 0

    for nlw, pts, sids in polylines:
        net, layer, width = nlw
        nl = (net, layer)
        if len(sids) < 2 or pts[0] == pts[-1]:
            continue

        # Snapshot original state in case simplification adds 0 benefit
        orig_seg_recs = [checker.seg_store[sid] for sid in sids]

        # Temporarily remove this polyline's segments from spatial grid while finding shortcuts
        # (other polylines and other nets remain in grid!)
        for sid in sids:
            checker.remove_seg(sid)

        cur_pts = list(pts)

        # Iterative collinear + greedy farthest-reach 1-seg / 2-seg octilinear simplification
        for _pass in range(4):
            # Step A: merge collinear consecutive segments
            merged = [cur_pts[0]]
            for m in range(1, len(cur_pts) - 1):
                ax, ay = merged[-1]
                bx, by = cur_pts[m]
                cx, cy = cur_pts[m + 1]
                ux, uy = bx - ax, by - ay
                vx, vy = cx - bx, cy - by
                lu, lv = math.hypot(ux, uy), math.hypot(vx, vy)
                if lu > 1e-6 and lv > 1e-6:
                    dot = (ux * vx + uy * vy) / (lu * lv)
                    cross = abs(ux * vy - uy * vx) / (lu * lv)
                    if dot > 0.9999 and cross < 1e-3:
                        continue
                merged.append((bx, by))
            merged.append(cur_pts[-1])
            cur_pts = merged
            if len(cur_pts) <= 2:
                break

            # Step B: greedy farthest-reach shortcut
            out = [cur_pts[0]]
            i = 0
            n = len(cur_pts)
            while i < n - 1:
                ax, ay = cur_pts[i]
                best_j = i + 1
                best_mid = None
                best_nseg = 1

                # Scan from farthest endpoint back down to i + 2
                for j in range(n - 1, i + 1, -1):
                    bx, by = cur_pts[j]
                    # 1-segment direct octilinear
                    if checker.is_segment_legal(net, layer, width, ax, ay, bx, by, octilinear_req=True):
                        best_j = j
                        best_mid = None
                        best_nseg = 1
                        break

                    # 2-segment octilinear miter (worthwhile if replacing >= 3 segs OR replacing a tiny <12mil jog)
                    has_tiny = any(
                        math.hypot(cur_pts[t + 1][0] - cur_pts[t][0], cur_pts[t + 1][1] - cur_pts[t][1]) <= 12.0
                        for t in range(i, j)
                    )
                    if j - i >= 3 or (j - i == 2 and has_tiny):
                        mid_idx = (i + j) // 2
                        rx, ry = cur_pts[mid_idx]
                        for mx, my in octilinear_miters(ax, ay, bx, by, rx, ry):
                            # Prevent <88 deg kink with outgoing segment on cur_pts[i] -> M -> cur_pts[j]
                            if angle_deg_between(ax, ay, mx, my, bx, by) < 88.0:
                                continue
                            if checker.is_segment_legal(net, layer, width, ax, ay, mx, my, octilinear_req=True) and \
                               checker.is_segment_legal(net, layer, width, mx, my, bx, by, octilinear_req=True):
                                best_j = j
                                best_mid = (mx, my)
                                best_nseg = 2
                                break
                        if best_mid is not None:
                            break

                # Extra: avoid introducing acute (<88 deg) bend at out[-2] -> cur_pts[i] -> next
                if len(out) >= 2:
                    px, py = out[-2]
                    nxt = best_mid if best_mid is not None else cur_pts[best_j]
                    if angle_deg_between(px, py, ax, ay, nxt[0], nxt[1]) < 88.0 and best_j > i + 1:
                        # Fall back one step if shortcut created an acute corner
                        best_j = i + 1
                        best_mid = None

                if best_mid is not None:
                    out.append(best_mid)
                out.append(cur_pts[best_j])
                i = best_j

            if len(out) == len(cur_pts) and out == cur_pts:
                break
            cur_pts = out

        # Final collinear merge
        merged = [cur_pts[0]]
        for m in range(1, len(cur_pts) - 1):
            ax, ay = merged[-1]
            bx, by = cur_pts[m]
            cx, cy = cur_pts[m + 1]
            ux, uy = bx - ax, by - ay
            vx, vy = cx - bx, cy - by
            lu, lv = math.hypot(ux, uy), math.hypot(vx, vy)
            if lu > 1e-6 and lv > 1e-6:
                dot = (ux * vx + uy * vy) / (lu * lv)
                cross = abs(ux * vy - uy * vx) / (lu * lv)
                if dot > 0.9999 and cross < 1e-3:
                    continue
            merged.append((bx, by))
        merged.append(cur_pts[-1])
        cur_pts = merged

        # Verify: strictly fewer segments, legal endpoint angles, and zero internal acute corners
        orig_pads = touched_pads(nl, pts)
        orig_internal_min = min(
            [angle_deg_between(pts[m - 1][0], pts[m - 1][1], pts[m][0], pts[m][1], pts[m + 1][0], pts[m + 1][1])
             for m in range(1, len(pts) - 1)] or [180.0]
        )
        new_internal_min = min(
            [angle_deg_between(cur_pts[m - 1][0], cur_pts[m - 1][1], cur_pts[m][0], cur_pts[m][1], cur_pts[m + 1][0], cur_pts[m + 1][1])
             for m in range(1, len(cur_pts) - 1)] or [180.0]
        )
        internal_acute = new_internal_min < min(88.0, orig_internal_min - 0.5)
        pads_ok = all(
            any(seg_to_aabb_dist(cur_pts[k][0], cur_pts[k][1], cur_pts[k + 1][0], cur_pts[k + 1][1],
                                 pads_by_net[net][ip]["minx"], pads_by_net[net][ip]["miny"],
                                 pads_by_net[net][ip]["maxx"], pads_by_net[net][ip]["maxy"]) <= 0.1
                for k in range(len(cur_pts) - 1))
            for ip in orig_pads
        )
        improved = (len(cur_pts) - 1) < len(sids) and not internal_acute and pads_ok and check_end_angles(nl, cur_pts, pts, sids)
        if improved:
            poly_improved += 1
            seg_before_poly += len(sids)
            seg_after_poly += (len(cur_pts) - 1)
            for sid in sids:
                s = edge_by_id[sid]
                s["replaced"] = True
                replaced_orig_ids.add(s["orig_idx"])
            for k in range(len(cur_pts) - 1):
                nsid = f"new_{new_sid_seq}"
                new_sid_seq += 1
                x1, y1 = round(cur_pts[k][0], 2), round(cur_pts[k][1], 2)
                x2, y2 = round(cur_pts[k + 1][0], 2), round(cur_pts[k + 1][1], 2)
                checker.add_seg(nsid, net, layer, width, x1, y1, x2, y2)
                new_tracks.append({
                    "net": net, "layer": layer, "lineWidth": width,
                    "startX": x1, "startY": y1, "endX": x2, "endY": y2,
                })
        else:
            # Restore original segments to grid
            for sid, rec in zip(sids, orig_seg_recs):
                checker.add_seg(sid, rec["net"], rec["layer"], rec["width"], rec["x1"], rec["y1"], rec["x2"], rec["y2"])

    # If a parent original track was split at a T-junction AND some of its children were replaced while others were NOT,
    # re-emit the unreplaced child segments so deleting parent primitiveId leaves no gap!
    for orig_idx in sorted(replaced_orig_ids):
        children = orig_to_splits.get(orig_idx, ())
        for csid in children:
            cs = edge_by_id.get(csid)
            if cs and not cs.get("replaced"):
                new_tracks.append({
                    "net": cs["net"], "layer": cs["layer"], "lineWidth": cs["width"],
                    "startX": round(cs["x1"], 2), "startY": round(cs["y1"], 2),
                    "endX": round(cs["x2"], 2), "endY": round(cs["y2"], 2),
                })

    delete_ids = [raw_lines[i]["primitiveId"] for i in sorted(replaced_orig_ids)]

    # Global post-check across ALL active segments in checker for clearance < 6.2 mil (ignoring original-to-original pre-existing)
    post_segs = list(checker.seg_store.items())
    violations = 0
    for sid, rec in post_segs:
        if not sid.startswith("new_"):
            continue
        #Temporarily test against everything else
        checker.remove_seg(sid)
        ok = checker.is_segment_legal(rec["net"], rec["layer"], rec["width"], rec["x1"], rec["y1"], rec["x2"], rec["y2"], octilinear_req=True)
        checker.add_seg(sid, rec["net"], rec["layer"], rec["width"], rec["x1"], rec["y1"], rec["x2"], rec["y2"])
        if not ok:
            violations += 1

    # Stats on remaining unlocked segments
    orig_unlocked = [l for l in raw_lines if not l.get("locked")]
    orig_saw5 = sum(1 for l in orig_unlocked if abs(abs(l["endX"] - l["startX"]) - 5) < 0.1 and abs(abs(l["endY"] - l["startY"]) - 5) < 0.1)
    orig_le10 = sum(1 for l in orig_unlocked if math.hypot(l["endX"] - l["startX"], l["endY"] - l["startY"]) <= 10.1)

    kept_unlocked = [l for i, l in enumerate(raw_lines) if not l.get("locked") and i not in replaced_orig_ids]
    final_unlocked = kept_unlocked + new_tracks
    final_saw5 = sum(1 for l in final_unlocked if abs(abs(l["endX"] - l["startX"]) - 5) < 0.1 and abs(abs(l["endY"] - l["startY"]) - 5) < 0.1)
    final_le10 = sum(1 for l in final_unlocked if math.hypot(l["endX"] - l["startX"], l["endY"] - l["startY"]) <= 10.1)

    print(f"Polylines extracted (>=2 segs): {sum(1 for _, _, sids in polylines if len(sids) >= 2)}, improved: {poly_improved}")
    print(f"Replaced segments: {len(delete_ids)} -> New segments: {len(new_tracks)} (net reduction: {len(delete_ids) - len(new_tracks)})")
    print(f"Total tracks: {len(raw_lines)} -> {len(raw_lines) - len(delete_ids) + len(new_tracks)}")
    print(f"Unlocked 5x5 sawtooth segs: {orig_saw5} -> {final_saw5}")
    print(f"Unlocked <=10mil tiny segs: {orig_le10} -> {final_le10}")
    print(f"Post-check violations on new tracks (< {MIN_CLR} mil / C_* / edge): {violations}")

    return delete_ids, new_tracks, violations


def write_playbook(new_tracks):
    steps = []
    for idx, t in enumerate(new_tracks):
        steps.append({
            "id": f"seg-{idx}",
            "action": "pcb.line.create",
            "payload": {
                "net": t["net"],
                "layer": t["layer"],
                "lineWidth": t["lineWidth"],
                "startX": t["startX"],
                "startY": t["startY"],
                "endX": t["endX"],
                "endY": t["endY"],
            }
        })
    pb = {
        "version": 1,
        "defaults": {"timeoutSec": 90},
        "meta": {"doc": DOC, "name": "straighten_tracks_v5", "project": PROJ},
        "requireFullExecution": True,
        "steps": steps,
    }
    PLAYBOOK_JSON.write_text(json.dumps(pb, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"Playbook written: {PLAYBOOK_JSON} ({len(steps)} steps)")


def run_cli(args, timeout=180):
    cmd = [EXE] + args
    r = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", timeout=timeout)
    if r.returncode != 0:
        print(f"FAILED: {' '.join(cmd)}\nSTDOUT:\n{r.stdout}\nSTDERR:\n{r.stderr}", file=sys.stderr)
        sys.exit(r.returncode)
    return r.stdout


def run_cli_allow_partial(args, timeout=180):
    cmd = [EXE] + args
    r = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", timeout=timeout)
    if r.returncode != 0 and "notFound" not in r.stderr:
        print(f"FAILED: {' '.join(cmd)}\nSTDOUT:\n{r.stdout}\nSTDERR:\n{r.stderr}", file=sys.stderr)
        sys.exit(r.returncode)
    return r.stdout


def geom_key(l):
    p1 = (round(float(l["startX"]), 2), round(float(l["startY"]), 2))
    p2 = (round(float(l["endX"]), 2), round(float(l["endY"]), 2))
    if p1 > p2:
        p1, p2 = p2, p1
    return (l.get("net") or "", int(l["layer"]), round(float(l["lineWidth"]), 2), p1, p2)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--apply", action="store_true")
    ap.add_argument("--finish-mid", action="store_true")
    args = ap.parse_args()

    d = json.loads(PRE_JSON.read_text(encoding="utf-8"))
    delete_ids, new_tracks, violations = extract_and_straighten(d)
    if violations > 0:
        print("ABORT: non-zero post-check clearance violations!", file=sys.stderr)
        sys.exit(2)

    write_playbook(new_tracks)

    if args.apply or args.finish_mid:
        del_set = set(delete_ids)
        del_geoms = {geom_key(l) for l in d["copper"]["lines"] if l["primitiveId"] in del_set}
        # Delete iteratively against fresh live dumps so EasyEDA collinear auto-merges cannot leave leftovers
        for round_i in range(4):
            tmp_dump = WORK / "_tmp_live_del.json"
            run_cli(["pcb", "dump", "--project", PROJ, "--doc", DOC, "--include-copper", "--out", str(tmp_dump)], timeout=120)
            live = json.loads(tmp_dump.read_text(encoding="utf-8"))
            todo = [
                l["primitiveId"] for l in live["copper"]["lines"]
                if not l.get("locked") and (l["primitiveId"] in del_set or geom_key(l) in del_geoms)
            ]
            # Handle merged collinear +5V track (1095,270 <-> 1195.85,270) if still present
            for l in live["copper"]["lines"]:
                if not l.get("locked") and l.get("net") == "+5V" and abs(l["startY"] - 270) < 0.2 and abs(l["endY"] - 270) < 0.2:
                    if min(l["startX"], l["endX"]) >= 1094.9 and max(l["startX"], l["endX"]) <= 1196.0:
                        if l["primitiveId"] not in todo:
                            todo.append(l["primitiveId"])
            print(f"Delete round {round_i}: {len(todo)} matching old tracks to remove...")
            if not todo:
                break
            for off in range(0, len(todo), 100):
                chunk = ",".join(todo[off:off + 100])
                run_cli_allow_partial(["pcb", "track-delete", "--project", PROJ, "--doc", DOC, "--ids", chunk], timeout=120)

        print("Applying straightened tracks playbook...")
        run_cli(["apply", str(PLAYBOOK_JSON), "--yes"], timeout=300)
        print("Rebuilding pours, saving, and reloading doc...")
        run_cli(["pcb", "pour-rebuild", "--project", PROJ, "--doc", DOC], timeout=180)
        save_out = run_cli(["pcb", "save", "--project", PROJ, "--doc", DOC], timeout=120)
        print(save_out.strip())
        run_cli(["doc", "reload", DOC, "--project", PROJ], timeout=120)
        print("Dumping updated PCB1 and verifying DRC...")
        run_cli(["pcb", "dump", "--project", PROJ, "--doc", DOC, "--include-copper", "--out", str(POST_V5_JSON)], timeout=120)
        POST_V4_JSON.write_text(POST_V5_JSON.read_text(encoding="utf-8"), encoding="utf-8")
        drc_out = run_cli(["pcb", "drc", "--project", PROJ, "--doc", DOC], timeout=120)
        print("DRC OUTPUT:\n" + drc_out.strip())
        chk_out = run_cli(["pcb", "check", "--project", PROJ, "--doc", DOC, "--json"], timeout=120)
        chk = json.loads(chk_out)
        print("PCB CHECK SUMMARY:", json.dumps(chk.get("summary", chk), ensure_ascii=False))


if __name__ == "__main__":
    main()
