from array import array
import heapq
import importlib.util
import json
import math
import subprocess
import sys
import time

spec = importlib.util.spec_from_file_location("mr", r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\maze_route_21.py")
mr = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mr)

WORK = r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work"
EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
PCB = "86cbf146df172191"

VIA_HOLE = 12.0
VIA_DIA = 24.0
CLR = 6.3
V_EXPAND = VIA_DIA / 2.0 + CLR  # 18.3 mil


def net_width(net):
    if net == "VM_24V":
        return 20.0
    if net in ("+5V", "+5V_MCU", "+3V3"):
        return 14.0
    return 6.5


def paint_rect(grid_l, x1, y1, x2, y2):
    minx = max(0, int(x1 // mr.STEP))
    maxx = min(mr.NX - 1, int(x2 // mr.STEP))
    miny = max(0, int(y1 // mr.STEP))
    maxy = min(mr.NY - 1, int(y2 // mr.STEP))
    for gx in range(minx, maxx + 1):
        base = gx * mr.NY
        for gy in range(miny, maxy + 1):
            grid_l[base + gy] = 1


def paint_cap_bodies_top(grid_top, components, expand):
    """Forbid Top-layer traces from passing underneath SMD capacitor bodies between pads."""
    for c in components:
        ref = c["designator"]
        if not ref.startswith("C_"):
            continue
        pads = c.get("pads", [])
        if len(pads) != 2 or any(p.get("layer", 12) == 12 for p in pads):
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
        paint_rect(grid_top, cx - band_x / 2.0 - expand, cy - band_y / 2.0 - expand,
                   cx + band_x / 2.0 + expand, cy + band_y / 2.0 + expand)


def compute_edges(d_cur):
    pads_by_net = {}
    for c in d_cur["components"]:
        for p in c["pads"]:
            net = p.get("net") or ""
            if net and net != "GND":
                pads_by_net.setdefault(net, []).append((c["designator"], str(p.get("padNumber", p.get("number"))), p))

    edges = []
    for net, plist in sorted(pads_by_net.items()):
        nlines = [l for l in d_cur["copper"]["lines"] if l.get("net") == net]
        nvias = [v for v in d_cur["copper"]["vias"] if v.get("net") == net]
        P, L, V = len(plist), len(nlines), len(nvias)
        total = P + 2 * L + V
        parent = list(range(total))

        def find(i):
            while parent[i] != i:
                parent[i] = parent[parent[i]]
                i = parent[i]
            return i

        def union(i, j):
            ri, rj = find(i), find(j)
            if ri != rj:
                parent[ri] = rj

        coords = [(p.get("layer", 12), p["x"], p["y"]) for _, _, p in plist]
        for ln in nlines:
            coords.append((ln["layer"], ln["startX"], ln["startY"]))
            coords.append((ln["layer"], ln["endX"], ln["endY"]))
        for v in nvias:
            coords.append((12, v["x"], v["y"]))
        for li in range(L):
            union(P + 2 * li, P + 2 * li + 1)
        for i in range(total):
            li, xi, yi = coords[i]
            for j in range(i + 1, total):
                lj, xj, yj = coords[j]
                if (li == 12 or lj == 12 or li == lj) and abs(xi - xj) < 2.5 and abs(yi - yj) < 2.5:
                    union(i, j)

        roots = {}
        for i in range(P):
            roots.setdefault(find(i), []).append(plist[i])
        clusters = list(roots.values())
        if len(clusters) <= 1:
            continue

        used = {0}
        while len(used) < len(clusters):
            best = None
            for i in used:
                for j in range(len(clusters)):
                    if j in used:
                        continue
                    for r1, n1, p1 in clusters[i]:
                        for r2, n2, p2 in clusters[j]:
                            dist = math.hypot(p1["x"] - p2["x"], p1["y"] - p2["y"])
                            if best is None or dist < best[0]:
                                best = (dist, j, (r1, n1, p1), (r2, n2, p2))
            _, nxt, a, b = best
            used.add(nxt)
            edges.append((net, a, b, best[0]))
    return edges


def priority(item):
    net, a, b, dist = item
    if net.startswith("CS") and not net.endswith("_RAW") and dist < 250:
        return (0, dist)
    if net == "VM_24V":
        return (0, dist)
    if net.startswith("CS") and net.endswith("_RAW"):
        return (1, dist)
    if net in ("CANH", "CANL", "CAN_TERM_SW") or net.startswith("ENC_"):
        return (2, dist)
    if net in ("+5V", "+5V_MCU", "+3V3"):
        return (3, dist)
    if net in ("CAN1_RX", "CAN1_TX", "UART1_TX", "UART1_RX", "VM_SENSE") or net.startswith("BUCK_"):
        return (4, dist)
    if net.startswith("HALL"):
        return (4, dist)
    if net.startswith("EN_") or net.startswith("PWM_"):
        return (5, dist)
    return (6, dist)


def build_base_for_expand(d_cur, skip_nets, texp):
    tg = [bytearray(mr.NX * mr.NY), bytearray(mr.NX * mr.NY)]
    vg = [bytearray(mr.NX * mr.NY), bytearray(mr.NX * mr.NY)]
    margin = int(mr.MARGIN_EDGE // mr.STEP)
    for l in (0, 1):
        for gx in range(mr.NX):
            base = gx * mr.NY
            if gx < margin or gx >= mr.NX - margin:
                for gy in range(mr.NY):
                    tg[l][base + gy] = 1
                    vg[l][base + gy] = 1
            else:
                for gy in range(margin):
                    tg[l][base + gy] = 1
                    vg[l][base + gy] = 1
                for gy in range(mr.NY - margin, mr.NY):
                    tg[l][base + gy] = 1
                    vg[l][base + gy] = 1

    for comp in d_cur["components"]:
        for p in comp["pads"]:
            net = p.get("net") or ""
            if net in skip_nets:
                if p.get("layer", 12) == 12:
                    for l in (0, 1):
                        mr.paint_pad(vg[l], p, 24.5)
                continue
            ly = p.get("layer", 12)
            for l in ((0, 1) if ly == 12 else ([0] if ly == 1 else [1])):
                mr.paint_pad(tg[l], p, texp)
                mr.paint_pad(vg[l], p, V_EXPAND)
            if ly == 12:
                for l in (0, 1):
                    mr.paint_pad(vg[l], p, 24.5)

    paint_cap_bodies_top(tg[0], d_cur["components"], texp)

    for ln in d_cur["copper"]["lines"]:
        net = ln.get("net") or ""
        if net in skip_nets:
            continue
        l = 0 if ln["layer"] == 1 else 1
        mr.paint_seg(tg[l], ln["startX"], ln["startY"], ln["endX"], ln["endY"], ln["lineWidth"] / 2.0 + texp)
        mr.paint_seg(vg[l], ln["startX"], ln["startY"], ln["endX"], ln["endY"], ln["lineWidth"] / 2.0 + V_EXPAND)

    for v in d_cur["copper"]["vias"]:
        net = v.get("net") or ""
        if net in skip_nets:
            continue
        for l in (0, 1):
            mr.paint_circle(tg[l], v["x"], v["y"], v["diameter"] / 2.0 + texp)
            mr.paint_circle(vg[l], v["x"], v["y"], v["diameter"] / 2.0 + V_EXPAND)

    return tg, vg


def paint_seg_tag(owner_l, tag, x1, y1, x2, y2, rad):
    minx = max(0, int((min(x1, x2) - rad) // mr.STEP))
    maxx = min(mr.NX - 1, int((max(x1, x2) + rad) // mr.STEP) + 1)
    miny = max(0, int((min(y1, y2) - rad) // mr.STEP))
    maxy = min(mr.NY - 1, int((max(y1, y2) + rad) // mr.STEP) + 1)
    dx, dy = x2 - x1, y2 - y1
    l2 = dx * dx + dy * dy
    r2 = rad * rad
    for gx in range(minx, maxx + 1):
        px = gx * mr.STEP
        base = gx * mr.NY
        for gy in range(miny, maxy + 1):
            py = gy * mr.STEP
            if l2 == 0:
                d2 = (px - x1) ** 2 + (py - y1) ** 2
            else:
                t = ((px - x1) * dx + (py - y1) * dy) / l2
                if t < 0.0:
                    t = 0.0
                elif t > 1.0:
                    t = 1.0
                cx = x1 + t * dx
                cy = y1 + t * dy
                d2 = (px - cx) ** 2 + (py - cy) ** 2
            if d2 <= r2:
                owner_l[base + gy] = tag


def paint_circle_tag(owner_l, tag, cx, cy, rad):
    minx = max(0, int((cx - rad) // mr.STEP))
    maxx = min(mr.NX - 1, int((cx + rad) // mr.STEP) + 1)
    miny = max(0, int((cy - rad) // mr.STEP))
    maxy = min(mr.NY - 1, int((cy + rad) // mr.STEP) + 1)
    r2 = rad * rad
    for gx in range(minx, maxx + 1):
        dx = gx * mr.STEP - cx
        dx2 = dx * dx
        base = gx * mr.NY
        for gy in range(miny, maxy + 1):
            dy = gy * mr.STEP - cy
            if dx2 + dy * dy <= r2:
                owner_l[base + gy] = tag


def fast_astar(t_g, v_g, p1, p2, max_iters=400000, soft_owner=None, hist=None):
    def pad_layers(p):
        ly = p.get("layer", 12)
        return (0, 1) if ly == 12 else ((0,) if ly == 1 else (1,))

    sx0, sy0 = round(p1["x"] / mr.STEP), round(p1["y"] / mr.STEP)
    gx0, gy0 = round(p2["x"] / mr.STEP), round(p2["y"] / mr.STEP)
    starts = []
    for l in pad_layers(p1):
        found = False
        for r in range(0, 4):
            for dx in range(-r, r + 1):
                for dy in range(-r, r + 1):
                    nx, ny = sx0 + dx, sy0 + dy
                    if 0 <= nx < mr.NX and 0 <= ny < mr.NY and not t_g[l][nx * mr.NY + ny]:
                        starts.append((l, nx, ny))
                        found = True
                        break
                if found:
                    break
            if found:
                break
    goals = set()
    for l in pad_layers(p2):
        for r in range(0, 4):
            for dx in range(-r, r + 1):
                for dy in range(-r, r + 1):
                    nx, ny = gx0 + dx, gy0 + dy
                    if 0 <= nx < mr.NX and 0 <= ny < mr.NY and not t_g[l][nx * mr.NY + ny]:
                        goals.add((l, nx, ny))
            if goals:
                break
    if not starts or not goals:
        return None, f"no free start/goal ({len(starts)}, {len(goals)})"

    DIRS = [(1, 0, 10), (-1, 0, 10), (0, 1, 10), (0, -1, 10), (1, 1, 14), (1, -1, 14), (-1, 1, 14), (-1, -1, 14)]
    TOTAL = 2 * mr.NX * mr.NY
    dist = [10**9] * TOTAL
    parent = [-1] * TOTAL
    pq = []

    def heur(x, y):
        dx = abs(x - gx0)
        dy = abs(y - gy0)
        mn = dx if dx < dy else dy
        mx = dx if dx > dy else dy
        return int((mn * 14 + (mx - mn) * 10) * 1.35)

    for l, sx, sy in starts:
        id0 = (l * mr.NX + sx) * mr.NY + sy
        dist[id0] = 0
        heapq.heappush(pq, (heur(sx, sy), 0, id0))

    tg0, tg1 = t_g[0], t_g[1]
    vg0, vg1 = v_g[0], v_g[1]
    reached = -1
    iters = 0
    NX, NY = mr.NX, mr.NY
    while pq:
        f, d, u = heapq.heappop(pq)
        if d > dist[u]:
            continue
        iters += 1
        l = u // (NX * NY)
        rem = u % (NX * NY)
        x = rem // NY
        y = rem % NY
        if (l, x, y) in goals:
            reached = u
            break
        if iters > max_iters:
            break
        tg = tg0 if l == 0 else tg1
        so = soft_owner[l] if soft_owner is not None else None
        hl = hist[l] if hist is not None else None
        for dx, dy, step_cost in DIRS:
            nx, ny = x + dx, y + dy
            if nx < 0 or nx >= NX or ny < 0 or ny >= NY:
                continue
            nidx = nx * NY + ny
            if tg[nidx]:
                continue
            if dx != 0 and dy != 0:
                if tg[(x + dx) * NY + y] or tg[x * NY + (y + dy)]:
                    continue
            # Orthogonal bias: Top (l=0) prefers Horizontal (dy==0); Bottom (l=1) prefers Vertical (dx==0)
            bias = 6 if ((l == 0 and dx == 0) or (l == 1 and dy == 0)) else 0
            pen = (800 if (so is not None and so[nidx] >= 0) else 0) + (hl[nidx] if hl is not None else 0)
            nd = d + step_cost + bias + pen
            v = (l * NX + nx) * NY + ny
            if nd < dist[v]:
                dist[v] = nd
                parent[v] = u
                heapq.heappush(pq, (nd + heur(nx, ny), nd, v))
        idx_xy = x * NY + y
        if not vg0[idx_xy] and not vg1[idx_xy]:
            nl = 1 - l
            v = (nl * NX + x) * NY + y
            nd = d + 45
            if nd < dist[v]:
                dist[v] = nd
                parent[v] = u
                heapq.heappush(pq, (nd + heur(x, y), nd, v))

    if reached == -1:
        return None, f"exhausted {iters}"

    path = []
    cur = reached
    while cur != -1:
        l = cur // (NX * NY)
        rem = cur % (NX * NY)
        x = rem // NY
        y = rem % NY
        path.append((l, x, y))
        cur = parent[cur]
    path.reverse()

    if soft_owner is not None:
        blockers = []
        seen = set()
        for idx_p, (l, x, y) in enumerate(path):
            tag = soft_owner[l][x * NY + y]
            if tag >= 0 and tag not in seen:
                seen.add(tag)
                blockers.append(tag)
            if idx_p > 0 and path[idx_p - 1][0] == l:
                px, py = path[idx_p - 1][1], path[idx_p - 1][2]
                if x != px and y != py:
                    for sx, sy in ((x, py), (px, y)):
                        stag = soft_owner[l][sx * NY + sy]
                        if stag >= 0 and stag not in seen:
                            seen.add(stag)
                            blockers.append(stag)
        return ("SOFT", blockers, path), f"soft ({len(blockers)} blockers, {iters} iters)"

    segs, vias = [], []
    sx_real, sy_real = path[0][1] * mr.STEP, path[0][2] * mr.STEP
    if math.hypot(sx_real - p1["x"], sy_real - p1["y"]) > 0.1:
        segs.append((path[0][0], p1["x"], p1["y"], sx_real, sy_real))
    run_start = path[0]
    prev_dir = None
    for k in range(1, len(path)):
        l0, x0, y0 = path[k - 1]
        l1, x1, y1 = path[k]
        if l1 != l0:
            if (x0, y0) != (run_start[1], run_start[2]):
                segs.append((l0, run_start[1] * mr.STEP, run_start[2] * mr.STEP, x0 * mr.STEP, y0 * mr.STEP))
            vias.append((x1 * mr.STEP, y1 * mr.STEP))
            run_start = (l1, x1, y1)
            prev_dir = None
        else:
            d_dir = (x1 - x0, y1 - y0)
            if prev_dir is not None and d_dir != prev_dir:
                segs.append((l0, run_start[1] * mr.STEP, run_start[2] * mr.STEP, x0 * mr.STEP, y0 * mr.STEP))
                run_start = (l0, x0, y0)
            prev_dir = d_dir
    lx, ly = path[-1][1] * mr.STEP, path[-1][2] * mr.STEP
    if (path[-1][1], path[-1][2]) != (run_start[1], run_start[2]):
        segs.append((path[-1][0], run_start[1] * mr.STEP, run_start[2] * mr.STEP, lx, ly))
    if math.hypot(p2["x"] - lx, p2["y"] - ly) > 0.1:
        segs.append((path[-1][0], lx, ly, p2["x"], p2["y"]))
    return (segs, vias), f"ok ({len(segs)} segs, {len(vias)} vias)"


def solve(d_cur):
    edges = compute_edges(d_cur)
    edges.sort(key=priority)
    print(f"Total MST edges to route: {len(edges)} across {len({e[0] for e in edges})} nets")

    skip_nets = {e[0] for e in edges}
    pads_of, lines_of, vias_of = {}, {}, {}
    for comp in d_cur["components"]:
        for p in comp["pads"]:
            net = p.get("net") or ""
            if net in skip_nets:
                pads_of.setdefault(net, []).append(p)
    for ln in d_cur["copper"]["lines"]:
        net = ln.get("net") or ""
        if net in skip_nets:
            lines_of.setdefault(net, []).append(ln)
    for v in d_cur["copper"]["vias"]:
        net = v.get("net") or ""
        if net in skip_nets:
            vias_of.setdefault(net, []).append(v)

    base_cache = {}
    for tw in sorted({net_width(n) for n in skip_nets}):
        base_cache[tw] = build_base_for_expand(d_cur, skip_nets, tw / 2.0 + CLR)

    routed_map = {}  # edge_idx -> (net, w, segs, vias)
    hist = [array("i", [0]) * (mr.NX * mr.NY), array("i", [0]) * (mr.NX * mr.NY)]
    t0 = time.time()

    def build_hard_grid(net, include_routed=True):
        tw = net_width(net)
        texp = tw / 2.0 + CLR
        b_tg, b_vg = base_cache[tw]
        tg = [bytearray(b_tg[0]), bytearray(b_tg[1])]
        vg = [bytearray(b_vg[0]), bytearray(b_vg[1])]
        for onet in skip_nets:
            if onet == net:
                continue
            for op in pads_of.get(onet, []):
                ly = op.get("layer", 12)
                for l in ((0, 1) if ly == 12 else ([0] if ly == 1 else [1])):
                    mr.paint_pad(tg[l], op, texp)
                    mr.paint_pad(vg[l], op, V_EXPAND)
            for ln in lines_of.get(onet, []):
                l = 0 if ln["layer"] == 1 else 1
                mr.paint_seg(tg[l], ln["startX"], ln["startY"], ln["endX"], ln["endY"], ln["lineWidth"] / 2.0 + texp)
                mr.paint_seg(vg[l], ln["startX"], ln["startY"], ln["endX"], ln["endY"], ln["lineWidth"] / 2.0 + V_EXPAND)
            for v in vias_of.get(onet, []):
                for l in (0, 1):
                    mr.paint_circle(tg[l], v["x"], v["y"], v["diameter"] / 2.0 + texp)
                    mr.paint_circle(vg[l], v["x"], v["y"], v["diameter"] / 2.0 + V_EXPAND)
        if include_routed:
            for ei, (onet, ow, segs, vias) in routed_map.items():
                if onet == net:
                    continue
                for l, x1, y1, x2, y2 in segs:
                    mr.paint_seg(tg[l], x1, y1, x2, y2, ow / 2.0 + texp)
                    mr.paint_seg(vg[l], x1, y1, x2, y2, ow / 2.0 + V_EXPAND)
                for vx, vy in vias:
                    for l in (0, 1):
                        mr.paint_circle(tg[l], vx, vy, VIA_DIA / 2.0 + texp)
                        mr.paint_circle(vg[l], vx, vy, VIA_DIA / 2.0 + V_EXPAND)
        return tg, vg

    def route_one(ei, max_iters=400000):
        net, (r1, n1, p1), (r2, n2, p2), dist_mil = edges[ei]
        tg, vg = build_hard_grid(net, include_routed=True)
        res, msg = fast_astar(tg, vg, p1, p2, max_iters=max_iters, hist=hist)
        if res is None:
            res, msg = fast_astar(tg, vg, p2, p1, max_iters=max_iters, hist=hist)
        if res is None and net == "+3V3" and (r1.startswith("H_") or r2.startswith("H_")):
            src_p = p1 if r1.startswith("H_") else p2
            for ap in pads_of.get("+3V3", []):
                if ap is not src_p:
                    res, msg = fast_astar(tg, vg, src_p, ap, max_iters=max_iters, hist=hist)
                    if res is not None:
                        break
        return res, msg

    # Pass 1
    queue = list(range(len(edges)))
    fails_pass1 = []
    for pos, ei in enumerate(queue, 1):
        net, (r1, _, _), (r2, _, _), dist_mil = edges[ei]
        res, msg = route_one(ei, max_iters=400000)
        if res is None:
            print(f"[{pos:3d}/{len(edges)}] DEFER {net:11s} ({r1}->{r2}, d={dist_mil:.0f}): {msg}", flush=True)
            fails_pass1.append(ei)
        else:
            segs, vias = res
            print(f"[{pos:3d}/{len(edges)}] OK    {net:11s} ({r1}->{r2}, w={net_width(net):.1f}): {msg}", flush=True)
            routed_map[ei] = (net, net_width(net), segs, vias)

    # Pass 2: Targeted Rip-up-and-Reroute (up to 25 RRR steps)
    rrr_queue = list(fails_pass1)
    rrr_steps = 0
    while rrr_queue and rrr_steps < 25:
        ei = rrr_queue.pop(0)
        rrr_steps += 1
        net, (r1, n1, p1), (r2, n2, p2), dist_mil = edges[ei]
        res, msg = route_one(ei, max_iters=600000)
        if res is not None:
            segs, vias = res
            routed_map[ei] = (net, net_width(net), segs, vias)
            print(f"[RRR {rrr_steps:2d}] OK direct {net} ({r1}->{r2}): {msg}", flush=True)
            continue

        # Soft-A* over hard base + tagged routed edges
        hard_tg, hard_vg = build_hard_grid(net, include_routed=False)
        tw = net_width(net)
        texp = tw / 2.0 + CLR
        soft_owner = [array("h", [-1]) * (mr.NX * mr.NY), array("h", [-1]) * (mr.NX * mr.NY)]
        for oei, (onet, ow, segs, vias) in routed_map.items():
            if onet == net:
                continue
            for l, x1, y1, x2, y2 in segs:
                paint_seg_tag(soft_owner[l], oei, x1, y1, x2, y2, ow / 2.0 + texp)
            for vx, vy in vias:
                for l in (0, 1):
                    paint_circle_tag(soft_owner[l], oei, vx, vy, VIA_DIA / 2.0 + texp)

        sres, smsg = fast_astar(hard_tg, hard_vg, p1, p2, max_iters=600000, soft_owner=soft_owner, hist=hist)
        if sres is None:
            sres, smsg = fast_astar(hard_tg, hard_vg, p2, p1, max_iters=600000, soft_owner=soft_owner, hist=hist)
        if sres is None:
            print(f"[RRR {rrr_steps:2d}] HARD FAIL {net} ({r1}->{r2}): {smsg}", flush=True)
            rrr_queue.append(ei)
            continue

        _, blockers, path = sres
        # History bump along contested path cells
        for l, x, y in path:
            if soft_owner[l][x * mr.NY + y] >= 0:
                hist[l][x * mr.NY + y] += 200
        # Rip up ONLY the blocking routed edges (at most 5 nearest/first blockers)
        ripped = blockers[:5]
        for bei in ripped:
            routed_map.pop(bei, None)
        print(f"[RRR {rrr_steps:2d}] {net} ({r1}->{r2}) ripped {len(ripped)}: {[edges[b][0] for b in ripped]}", flush=True)

        res2, msg2 = route_one(ei, max_iters=600000)
        if res2 is not None:
            segs, vias = res2
            routed_map[ei] = (net, net_width(net), segs, vias)
            print(f"[RRR {rrr_steps:2d}]   routed {net}: {msg2}", flush=True)
        else:
            rrr_queue.append(ei)
        for bei in ripped:
            if bei not in rrr_queue and bei not in routed_map:
                rrr_queue.append(bei)

    routed = [routed_map[i] for i in range(len(edges)) if i in routed_map]
    fails = [(edges[i][0], edges[i][1][0], edges[i][2][0], edges[i][3]) for i in range(len(edges)) if i not in routed_map]
    print(f"\nSolved {len(routed)}/{len(edges)} edges in {time.time() - t0:.1f}s, fails={len(fails)}, rrr_steps={rrr_steps}")
    return routed, fails


def main():
    d_cur = json.load(open(rf"{WORK}\pcb_v4_crit.json", encoding="utf-8"))
    routed, fails = solve(d_cur)
    if fails:
        json.dump({"routed": routed, "fails": fails}, open(rf"{WORK}\v4_route_partial.json", "w", encoding="utf-8"))
        print("FAILS:", fails)
        sys.exit(2)

    json.dump({"routed": routed, "fails": []}, open(rf"{WORK}\v4_route_plan.json", "w", encoding="utf-8"))

    if "--apply" in sys.argv:
        r = subprocess.run([EXE, "health"], capture_output=True, text=True, encoding="utf-8", errors="replace")
        win = json.loads(r.stdout)["found"]["raw"]["windows"][0]["windowId"]

        def rcli(args, check=True):
            res = subprocess.run([EXE] + args + ["--window", win, "--doc", PCB], capture_output=True, text=True, encoding="utf-8", errors="replace")
            if check and res.returncode != 0:
                raise RuntimeError(f"{' '.join(args)}\n{res.stdout}\n{res.stderr}")
            return res.stdout

        tot_v = sum(len(v) for _, _, _, v in routed)
        tot_s = sum(len(s) for _, _, s, _ in routed)
        print(f"Applying {tot_v} vias (12/24 mil) and {tot_s} tracks...", flush=True)
        for net, w, segs, vias in routed:
            for vx, vy in vias:
                rcli(["pcb", "via", "--net", net, "--x", str(round(vx, 2)), "--y", str(round(vy, 2)), "--hole", str(VIA_HOLE), "--diameter", str(VIA_DIA)])
            for l, x1, y1, x2, y2 in segs:
                rcli([
                    "pcb", "track", "--net", net,
                    "--layer", str(1 if l == 0 else 2),
                    "--width", str(w),
                    "--x1", str(round(x1, 2)), "--y1", str(round(y1, 2)),
                    "--x2", str(round(x2, 2)), "--y2", str(round(y2, 2)),
                ])
        rcli(["pcb", "save"])
        rcli(["pcb", "dump", "--include-copper", "--out", rf"{WORK}\pcb_v4_pre_pour.json"])
        drc = json.loads(rcli(["pcb", "drc"], check=False))["result"]
        non_gnd_conns = []
        other_errs = []
        for grp in drc.get("violations", []):
            if grp["name"] == "Connection Error":
                for sub in grp.get("list", []):
                    for it in sub.get("list", []):
                        suf = it.get("obj1", {}).get("suffix", "")
                        if not suf.startswith("(GND):"):
                            non_gnd_conns.append(suf)
            else:
                other_errs.append((grp["name"], grp.get("count")))
        print(f"Pre-pour DRC: passed={drc['passed']}, other_errs={other_errs}, non_gnd_conns={non_gnd_conns}")


if __name__ == "__main__":
    main()
