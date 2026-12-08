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

d_cur = json.load(open(r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\pcb_cur.json", encoding="utf-8"))
d_short = json.load(open(r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\pcb_after_short.json", encoding="utf-8"))
short_l_ids = {x["primitiveId"] for x in d_short["copper"]["lines"]}
short_v_ids = {x["primitiveId"] for x in d_short["copper"]["vias"]}

LIFT_NETS = {"PWM_W_D", "CS2_C", "CS3_C", "CAN1_TX", "HALL1_B", "HALL1_A"}

# Lift ONLY the long task-4720 routes of LIFT_NETS (preserving R_CS<->C_CS stubs from d_short!)
# Wait: for CAN1_TX, HALL1_B, HALL1_A, task-4720 routed all of them, so removing not-in-d_short removes 100% of their tracks.
del_lines = [ln for ln in d_cur["copper"]["lines"] if ln.get("net") in LIFT_NETS and ln["primitiveId"] not in short_l_ids]
del_vias = [v for v in d_cur["copper"]["vias"] if v.get("net") in LIFT_NETS and v["primitiveId"] not in short_v_ids]
del_l_set = {x["primitiveId"] for x in del_lines}
del_v_set = {x["primitiveId"] for x in del_vias}

d_cur["copper"]["lines"] = [ln for ln in d_cur["copper"]["lines"] if ln["primitiveId"] not in del_l_set]
d_cur["copper"]["vias"] = [v for v in d_cur["copper"]["vias"] if v["primitiveId"] not in del_v_set]
print(f"Lifted {len(del_lines)} lines & {len(del_vias)} vias from {sorted(LIFT_NETS)}")

by_ref = {c["designator"]: c for c in d_cur["components"]}
def get_pad(ref, num):
    for p in by_ref[ref]["pads"]:
        if str(p["padNumber"]) == str(num):
            return p
    raise KeyError((ref, num))

# Solve the 3 missing nets FIRST, then re-route the 6 lifted nets!
SOLVES = [
    ("PWM_V_D", ("H_B1", "18"), ("J_DRV_D", "7")),
    ("PWM_W_C", ("H_A1", "11"), ("J_DRV_C", "5")),
    ("CS2_B",   ("H_A2", "25"), ("R_CS2_B", "2")),
    ("PWM_W_D", ("H_A1", "22"), ("J_DRV_D", "5")),
    ("CS2_C",   ("H_A1", "20"), ("R_CS2_C", "2")),
    ("CS3_C",   ("H_A2", "20"), ("R_CS3_C", "2")),
    ("CAN1_TX", ("H_B2", "11"), ("U_CAN", "1")),
    ("HALL1_B", ("H_A2", "9"),  ("J_HALL_B", "3")),
    ("HALL1_B", ("J_HALL_B", "3"), ("R_PU1_B", "2")),
    ("HALL1_A", ("H_A1", "16"), ("J_HALL_A", "3")),
    ("HALL1_A", ("J_HALL_A", "3"), ("R_PU1_A", "2")),
]

skip_nets = {s[0] for s in SOLVES}
t_grid, v_grid = mr.build_base_grids(d_cur, skip_nets)

# Also block vias within 29 mil of ANY TH pad (including own net) to guarantee Hole-to-Hole >= 11.8 mil!
for comp in d_cur["components"]:
    for p in comp["pads"]:
        if p.get("layer", 12) == 12:
            for l in (0, 1):
                mr.paint_pad(v_grid[l], p, 24.0)

all_target_pads = []
for comp in d_cur["components"]:
    for p in comp["pads"]:
        if p.get("net", "") in skip_nets:
            all_target_pads.append((p["net"], p))
target_lines = [ln for ln in d_cur["copper"]["lines"] if ln.get("net", "") in skip_nets]
target_vias = [v for v in d_cur["copper"]["vias"] if v.get("net", "") in skip_nets]

# Slightly gentler A* heuristic (1.25x octile) so detours around center components don't get stuck
def fast_astar(t_g, v_g, p1, p2, max_iters=3000000):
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
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                nx, ny = gx0 + dx, gy0 + dy
                if 0 <= nx < mr.NX and 0 <= ny < mr.NY and not t_g[l][nx * mr.NY + ny]:
                    goals.add((l, nx, ny))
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
    while pq:
        f, d, u = heapq.heappop(pq)
        if d > dist[u]:
            continue
        iters += 1
        l = u // (mr.NX * mr.NY)
        rem = u % (mr.NX * mr.NY)
        x = rem // mr.NY
        y = rem % mr.NY
        if (l, x, y) in goals:
            reached = u
            break
        if iters > max_iters:
            break
        tg = tg0 if l == 0 else tg1
        for dx, dy, step_cost in DIRS:
            nx, ny = x + dx, y + dy
            if nx < 0 or nx >= mr.NX or ny < 0 or ny >= mr.NY:
                continue
            if tg[nx * mr.NY + ny]:
                continue
            if dx != 0 and dy != 0:
                if tg[(x + dx) * mr.NY + y] or tg[x * mr.NY + (y + dy)]:
                    continue
            bias = 1 if ((l == 0 and dx == 0) or (l == 1 and dy == 0)) else 0
            nd = d + step_cost + bias
            v = (l * mr.NX + nx) * mr.NY + ny
            if nd < dist[v]:
                dist[v] = nd
                parent[v] = u
                heapq.heappush(pq, (nd + heur(nx, ny), nd, v))
        idx_xy = x * mr.NY + y
        if not vg0[idx_xy] and not vg1[idx_xy]:
            nl = 1 - l
            v = (nl * mr.NX + x) * mr.NY + y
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
        l = cur // (mr.NX * mr.NY)
        rem = cur % (mr.NX * mr.NY)
        x = rem // mr.NY
        y = rem % mr.NY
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

routed, fails = [], []
for net, a, b in SOLVES:
    p1, p2 = get_pad(*a), get_pad(*b)
    tg = [bytearray(t_grid[0]), bytearray(t_grid[1])]
    vg = [bytearray(v_grid[0]), bytearray(v_grid[1])]
    for onet, op in all_target_pads:
        if onet == net:
            continue
        ly = op.get("layer", 12)
        for l in ((0, 1) if ly == 12 else ([0] if ly == 1 else [1])):
            mr.paint_pad(tg[l], op, mr.T_EXPAND + 6.0)
            mr.paint_pad(vg[l], op, mr.V_EXPAND + 4.0)
    for ln in target_lines:
        if ln.get("net") == net:
            continue
        l = 0 if ln["layer"] == 1 else 1
        mr.paint_seg(tg[l], ln["startX"], ln["startY"], ln["endX"], ln["endY"], ln["lineWidth"] / 2.0 + mr.T_EXPAND)
        mr.paint_seg(vg[l], ln["startX"], ln["startY"], ln["endX"], ln["endY"], ln["lineWidth"] / 2.0 + mr.V_EXPAND)
    for v in target_vias:
        if v.get("net") == net:
            continue
        for l in (0, 1):
            mr.paint_circle(tg[l], v["x"], v["y"], v["diameter"] / 2.0 + mr.T_EXPAND)
            mr.paint_circle(vg[l], v["x"], v["y"], v["diameter"] / 2.0 + mr.V_EXPAND)

    res, msg = fast_astar(tg, vg, p1, p2)
    if res is None:
        res, msg = fast_astar(tg, vg, p2, p1)
    if res is None:
        print(f"  FAIL {net} ({a}->{b}): {msg}", flush=True)
        fails.append((net, a, b, msg))
    else:
        segs, vias = res
        print(f"  OK   {net:10s} ({a[0]}.{a[1]}->{b[0]}.{b[1]}): {msg}", flush=True)
        routed.append((net, segs, vias))
        mr.add_net_obstacles(t_grid, v_grid, [], segs, vias)

print(f"Total solved: {len(routed)}/{len(SOLVES)}, fails={len(fails)}")
if fails:
    sys.exit(2)

if "--apply" in sys.argv:
    EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
    WIN = sys.argv[sys.argv.index("--apply") + 1]
    PCB = "86cbf146df172191"
    def rcli(args, check=True):
        r = subprocess.run([EXE] + args + ["--window", WIN, "--doc", PCB], capture_output=True, text=True, encoding="utf-8", errors="replace")
        if check and r.returncode != 0:
            raise RuntimeError(f"{' '.join(args)}\n{r.stdout}\n{r.stderr}")
        return r.stdout
    dl = [x["primitiveId"] for x in del_lines]
    dv = [x["primitiveId"] for x in del_vias]
    for i in range(0, len(dl), 250):
        rcli(["pcb", "track-delete", "--ids", ",".join(dl[i:i+250])])
    for i in range(0, len(dv), 250):
        rcli(["pcb", "via-delete", "--ids", ",".join(dv[i:i+250])])
    for n, segs, vias in routed:
        for vx, vy in vias:
            rcli(["pcb", "via", "--net", n, "--x", str(round(vx, 2)), "--y", str(round(vy, 2)), "--hole", str(mr.VIA_HOLE), "--diameter", str(mr.VIA_DIA)])
        for l, x1, y1, x2, y2 in segs:
            rcli(["pcb", "track", "--net", n, "--layer", str(1 if l == 0 else 2), "--width", str(mr.TRACE_W),
                  "--x1", str(round(x1, 2)), "--y1", str(round(y1, 2)), "--x2", str(round(x2, 2)), "--y2", str(round(y2, 2))])
    rcli(["pcb", "save"])
    rcli(["doc", "reload"])
    print("Applied and reloaded PCB1!")
