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
d_cur = json.load(open(rf"{WORK}\pcb_v3_short.json", encoding="utf-8"))

# Check hole diameters of existing vias just in case
for v in d_cur["copper"]["vias"]:
    if v.get("holeDiameter", 12) < 11.8:
        print("WARN small existing via:", v)

# Collect all disconnected non-GND nets & compute cluster MST edges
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
            if (li == 12 or lj == 12 or li == lj) and abs(xi - xj) < 2.0 and abs(yi - yj) < 2.0:
                union(i, j)

    roots = {}
    for i in range(P):
        roots.setdefault(find(i), []).append(plist[i])
    clusters = list(roots.values())
    if len(clusters) <= 1:
        continue

    # Prim MST over clusters picking closest pad pair per edge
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


def priority(item):
    net, a, b, dist = item
    if net.startswith("CS") and net.endswith("_RAW"):
        return (0, dist)
    if net == "+3V3" and dist < 300 and not a[0].startswith("H_") and not b[0].startswith("H_"):
        return (1, dist)
    if net in ("VM_24V", "VM_SENSE", "CAN_TERM_SW", "CANH", "CANL", "CAN1_RX", "CAN1_TX", "UART1_TX", "UART1_RX"):
        return (1, dist)
    if net.startswith("ENC_"):
        return (2, dist)
    if net.startswith("EN_") or net.startswith("PWM_"):
        return (3, dist)
    if net.startswith("CS"):
        return (4, dist)
    if net.startswith("HALL"):
        return (5, dist)
    if net == "+5V":
        return (6, dist)
    if net == "+3V3":
        # Connect H_B1.2 -> +3V3 trunk slightly before R_PU peripheral branches if long
        return (7, dist)
    return (4, dist)


edges.sort(key=priority)
print(f"Total MST edges to route: {len(edges)} across {len({e[0] for e in edges})} nets")

skip_nets = {e[0] for e in edges}
t_grid, v_grid = mr.build_base_grids(d_cur, skip_nets)

# Extra TH drill-to-via keepout (26 mil from TH pad boundary -> >= 14 mil hole-to-hole!)
for comp in d_cur["components"]:
    for p in comp["pads"]:
        if p.get("layer", 12) == 12:
            for l in (0, 1):
                mr.paint_pad(v_grid[l], p, 26.0)

# Pre-collect per-net pads/lines/vias
pads_of = {}
for comp in d_cur["components"]:
    for p in comp["pads"]:
        net = p.get("net") or ""
        if net in skip_nets:
            pads_of.setdefault(net, []).append(p)
lines_of = {}
for ln in d_cur["copper"]["lines"]:
    net = ln.get("net") or ""
    if net in skip_nets:
        lines_of.setdefault(net, []).append(ln)
vias_of = {}
for v in d_cur["copper"]["vias"]:
    net = v.get("net") or ""
    if net in skip_nets:
        vias_of.setdefault(net, []).append(v)

# Also paint ALL existing lines/vias/pads of skip_nets onto a cumulative grid,
# OR use dynamic incremental grids + fast per-net punch?
# Even faster & exact: maintain cumulative `t_grid`/`v_grid` with all routed nets + base nets,
# and only add other skip_nets' pads/existing lines/vias! Wait: painting 200 pads per step is <1ms!
# Optimization: prebuild obstacle layers for non-target skip_nets only once? No, 77 * (180 pads + 30 lines) takes ~0.5s total!
def fast_astar(t_g, v_g, p1, p2, max_iters=2500000):
    def pad_layers(p):
        ly = p.get("layer", 12)
        return (0, 1) if ly == 12 else ((0,) if ly == 1 else (1,))

    sx0, sy0 = round(p1["x"] / mr.STEP), round(p1["y"] / mr.STEP)
    gx0, gy0 = round(p2["x"] / mr.STEP), round(p2["y"] / mr.STEP)
    starts = []
    for l in pad_layers(p1):
        found = False
        for r in range(0, 3):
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
        for r in range(0, 3):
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
        return int((mn * 14 + (mx - mn) * 10) * 1.25)

    for l, sx, sy in starts:
        id0 = (l * mr.NX + sx) * mr.NY + sy
        dist[id0] = 0
        heapq.heappush(pq, (heur(sx, sy), 0, id0))

    tg0, tg1 = t_g[0], t_g[1]
    vg0, vg1 = v_g[0], v_g[1]
    reached = -1
    iters = 0
    NY = mr.NY
    NX = mr.NX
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
        for dx, dy, step_cost in DIRS:
            nx, ny = x + dx, y + dy
            if nx < 0 or nx >= NX or ny < 0 or ny >= NY:
                continue
            if tg[nx * NY + ny]:
                continue
            if dx != 0 and dy != 0:
                if tg[(x + dx) * NY + y] or tg[x * NY + (y + dy)]:
                    continue
            bias = 1 if ((l == 0 and dx == 0) or (l == 1 and dy == 0)) else 0
            nd = d + step_cost + bias
            v = (l * NX + nx) * NY + ny
            if nd < dist[v]:
                dist[v] = nd
                parent[v] = u
                heapq.heappush(pq, (nd + heur(nx, ny), nd, v))
        idx_xy = x * NY + y
        if not vg0[idx_xy] and not vg1[idx_xy]:
            nl = 1 - l
            v = (nl * NX + x) * NY + y
            nd = d + 35
            if nd < dist[v]:
                dist[v] = nd
                parent[v] = u
                heapq.heappush(pq, (nd + heur(x, y), nd, v))

    if reached == -1:
        return None, f"exhausted after {iters}"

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
    return (segs, vias), f"ok ({len(segs)} segs, {len(vias)} vias, {iters} iters)"


# Keep per-net added segs/vias so same-net pads/tracks don't self-block
added_segs = {}
added_vias = {}
routed = []
fails = []
t0 = time.time()

for idx, (net, (r1, n1, p1), (r2, n2, p2), dist_mil) in enumerate(edges, 1):
    # Build per-net grid: start from t_grid/v_grid (which excludes skip_nets),
    # then add ALL other skip_nets' pads + initial lines/vias + newly routed segs/vias!
    tg = [bytearray(t_grid[0]), bytearray(t_grid[1])]
    vg = [bytearray(v_grid[0]), bytearray(v_grid[1])]
    for onet in skip_nets:
        if onet == net:
            continue
        for op in pads_of.get(onet, []):
            ly = op.get("layer", 12)
            for l in ((0, 1) if ly == 12 else ([0] if ly == 1 else [1])):
                mr.paint_pad(tg[l], op, mr.T_EXPAND + 2.0)
                mr.paint_pad(vg[l], op, mr.V_EXPAND + 2.0)
        for ln in lines_of.get(onet, []):
            l = 0 if ln["layer"] == 1 else 1
            mr.paint_seg(tg[l], ln["startX"], ln["startY"], ln["endX"], ln["endY"], ln["lineWidth"] / 2.0 + mr.T_EXPAND)
            mr.paint_seg(vg[l], ln["startX"], ln["startY"], ln["endX"], ln["endY"], ln["lineWidth"] / 2.0 + mr.V_EXPAND)
        for v in vias_of.get(onet, []):
            for l in (0, 1):
                mr.paint_circle(tg[l], v["x"], v["y"], v["diameter"] / 2.0 + mr.T_EXPAND)
                mr.paint_circle(vg[l], v["x"], v["y"], v["diameter"] / 2.0 + mr.V_EXPAND)
        for l, x1, y1, x2, y2 in added_segs.get(onet, []):
            mr.paint_seg(tg[l], x1, y1, x2, y2, mr.TRACE_W / 2.0 + mr.T_EXPAND)
            mr.paint_seg(vg[l], x1, y1, x2, y2, mr.TRACE_W / 2.0 + mr.V_EXPAND)
        for vx, vy in added_vias.get(onet, []):
            for l in (0, 1):
                mr.paint_circle(tg[l], vx, vy, mr.VIA_DIA / 2.0 + mr.T_EXPAND)
                mr.paint_circle(vg[l], vx, vy, mr.VIA_DIA / 2.0 + mr.V_EXPAND)

    res, msg = fast_astar(tg, vg, p1, p2)
    if res is None:
        res, msg = fast_astar(tg, vg, p2, p1)
    if res is None and net == "+3V3" and (r1 == "H_B1" or r2 == "H_B1"):
        # Try any other +3V3 pad on U_ENC/C_ENC/U_CAN/C_CAN if one pin of U_ENC was boxed
        alt_pads = [(p.get("padNumber", ""), p) for p in pads_of.get("+3V3", []) if abs(p["x"] - p2["x"]) < 900 and abs(p["y"] - p2["y"]) < 900]
        src_p = p1 if r1 == "H_B1" else p2
        for an, ap in alt_pads:
            res, msg = fast_astar(tg, vg, src_p, ap)
            if res is not None:
                break
    if res is None:
        print(f"[{idx:2d}/{len(edges)}] FAIL {net:11s} ({r1}.{n1}->{r2}.{n2}, d={dist_mil:.0f}): {msg}", flush=True)
        fails.append((net, f"{r1}.{n1}", f"{r2}.{n2}", dist_mil, msg))
    else:
        segs, vias = res
        print(f"[{idx:2d}/{len(edges)}] OK   {net:11s} ({r1}.{n1}->{r2}.{n2}): {msg}", flush=True)
        routed.append((net, segs, vias))
        added_segs.setdefault(net, []).extend(segs)
        added_vias.setdefault(net, []).extend(vias)

print(f"\nSolved {len(routed)}/{len(edges)} edges in {time.time() - t0:.1f}s, fails={len(fails)}")
if fails:
    json.dump({"routed": routed, "fails": fails}, open(rf"{WORK}\v3_route_partial.json", "w", encoding="utf-8"))
    sys.exit(2)

json.dump({"routed": routed, "fails": fails}, open(rf"{WORK}\v3_route_plan.json", "w", encoding="utf-8"))

if "--apply" in sys.argv:
    EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
    WIN = sys.argv[sys.argv.index("--apply") + 1]
    PCB = "86cbf146df172191"

    def rcli(args, check=True):
        r = subprocess.run([EXE] + args + ["--window", WIN, "--doc", PCB], capture_output=True, text=True, encoding="utf-8", errors="replace")
        if check and r.returncode != 0:
            raise RuntimeError(f"{' '.join(args)}\n{r.stdout}\n{r.stderr}")
        return r.stdout

    tot_v = sum(len(v) for _, _, v in routed)
    tot_s = sum(len(s) for _, s, _ in routed)
    print(f"Applying {tot_v} vias and {tot_s} tracks (UNLOCKED)...", flush=True)
    for n, segs, vias in routed:
        for vx, vy in vias:
            rcli(["pcb", "via", "--net", n, "--x", str(round(vx, 2)), "--y", str(round(vy, 2)), "--hole", str(mr.VIA_HOLE), "--diameter", str(mr.VIA_DIA)])
        for l, x1, y1, x2, y2 in segs:
            rcli([
                "pcb", "track", "--net", n,
                "--layer", str(1 if l == 0 else 2),
                "--width", str(mr.TRACE_W),
                "--x1", str(round(x1, 2)), "--y1", str(round(y1, 2)),
                "--x2", str(round(x2, 2)), "--y2", str(round(y2, 2)),
            ])
    rcli(["pcb", "save"])
    print("Committed and saved PCB1!", flush=True)
