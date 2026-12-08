import heapq
import importlib.util
import json
import math
import subprocess
import sys

spec = importlib.util.spec_from_file_location("mr", r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\maze_route_21.py")
mr = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mr)

EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
WIN = sys.argv[1] if len(sys.argv) > 1 else "d3af2c5e-07c4-4012-93d7-65889e190a16"
PCB = "86cbf146df172191"
WORK = r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work"


def rcli(args, check=True):
    r = subprocess.run([EXE] + args + ["--window", WIN, "--doc", PCB], capture_output=True, text=True, encoding="utf-8", errors="replace")
    if check and r.returncode != 0:
        raise RuntimeError(f"{' '.join(args)}\n{r.stdout}\n{r.stderr}")
    return r.stdout


d3 = json.load(open(rf"{WORK}\pcb_v3_poured3.json", encoding="utf-8"))
d4 = json.load(open(rf"{WORK}\pcb_v3_poured4.json", encoding="utf-8"))

# 1. Remove ALL lines/vias added in d4 that pass near J_ENC_D (x in 2250..2780, y in 2950..3450)
l3_ids = {l["primitiveId"] for l in d3["copper"]["lines"]}
v3_ids = {v["primitiveId"] for v in d3["copper"]["vias"]}

bad_lines = []
for l in d4["copper"]["lines"]:
    if l["primitiveId"] not in l3_ids and l.get("net") == "GND":
        # Check if this belongs to the U_ENC.15 -> C_5V_MCU_2 route (y >= 2780 and x >= 1800)
        if max(l["startY"], l["endY"]) >= 2780 and max(l["startX"], l["endX"]) >= 1800:
            bad_lines.append(l["primitiveId"])

bad_vias = []
for v in d4["copper"]["vias"]:
    if v["primitiveId"] not in v3_ids and v.get("net") == "GND":
        if v["y"] >= 2780 and v["x"] >= 1800:
            bad_vias.append(v["primitiveId"])

print(f"1. Removing {len(bad_lines)} lines & {len(bad_vias)} vias from bad J_ENC_D bridge...", flush=True)
if bad_lines:
    rcli(["pcb", "track-delete", "--ids", ",".join(bad_lines)])
if bad_vias:
    rcli(["pcb", "via-delete", "--ids", ",".join(bad_vias)])

d4["copper"]["lines"] = [l for l in d4["copper"]["lines"] if l["primitiveId"] not in set(bad_lines)]
d4["copper"]["vias"] = [v for v in d4["copper"]["vias"] if v["primitiveId"] not in set(bad_vias)]

by_ref = {c["designator"]: c for c in d4["components"]}
def get_pad(ref, num):
    for p in by_ref[ref]["pads"]:
        if str(p.get("padNumber", p.get("number"))) == str(num):
            return p
    raise KeyError((ref, num))

# True giant main-GND pads OUTSIDE the C_5V_MCU_2/U_ENC.15 island
MAIN_ANCHORS = [
    ("H_A1", "1"), ("H_A1", "2"), ("H_A2", "1"), ("H_A2", "2"),
    ("C_BUCK_OUT1", "2"), ("U_BUCK", "7"), ("C_BUCK_IN1", "2"),
    ("C_BUCK_IN2", "2"), ("C_BUCK_IN3", "2"), ("J_PWR_IN", "2"), ("J_PWR_IN", "3"),
]
anchors = [(f"{r}_{n}", get_pad(r, n)) for r, n in MAIN_ANCHORS]

# Build grid blocking ALL non-GND pads/copper AND all non-target TH pads (to prevent TH Pad to Track errors!)
CLR_LOCAL = 6.5
T_EXP = mr.TRACE_W / 2.0 + CLR_LOCAL  # 11.5 mil
V_EXP = mr.VIA_DIA / 2.0 + CLR_LOCAL  # 18.5 mil
t_grid = [bytearray(mr.NX * mr.NY), bytearray(mr.NX * mr.NY)]
v_grid = [bytearray(mr.NX * mr.NY), bytearray(mr.NX * mr.NY)]

for x in range(mr.NX):
    for y in range(mr.NY):
        if x < 5 or x > mr.NX - 6 or y < 5 or y > mr.NY - 6:
            t_grid[0][x * mr.NY + y] = 1
            t_grid[1][x * mr.NY + y] = 1
        if x < 6 or x > mr.NX - 7 or y < 6 or y > mr.NY - 7:
            v_grid[0][x * mr.NY + y] = 1
            v_grid[1][x * mr.NY + y] = 1

for c in d4["components"]:
    for p in c["pads"]:
        net = p.get("net") or ""
        ly = p.get("layer", 12)
        if ly == 12:
            for l in (0, 1):
                mr.paint_pad(v_grid[l], p, 26.0)
                # Also protect ALL TH pads on t_grid unless it's our anchor H_A1/H_A2/J_PWR_IN!
                if net != "GND":
                    mr.paint_pad(t_grid[l], p, T_EXP + 1.5)
        elif net != "GND":
            l = 0 if ly == 1 else 1
            mr.paint_pad(t_grid[l], p, T_EXP)
            mr.paint_pad(v_grid[l], p, V_EXP)

# Also block J_ENC_D.3 (GND) from being sliced laterally
for p in by_ref["J_ENC_D"]["pads"]:
    for l in (0, 1):
        mr.paint_pad(t_grid[l], p, T_EXP + 2.0)

for ln in d4["copper"]["lines"]:
    if ln.get("net") != "GND":
        l = 0 if ln["layer"] == 1 else 1
        mr.paint_seg(t_grid[l], ln["startX"], ln["startY"], ln["endX"], ln["endY"], ln["lineWidth"] / 2.0 + T_EXP)
        mr.paint_seg(v_grid[l], ln["startX"], ln["startY"], ln["endX"], ln["endY"], ln["lineWidth"] / 2.0 + V_EXP)

for v in d4["copper"]["vias"]:
    if v.get("net") != "GND":
        for l in (0, 1):
            mr.paint_circle(t_grid[l], v["x"], v["y"], v["diameter"] / 2.0 + T_EXP)
            mr.paint_circle(v_grid[l], v["x"], v["y"], v["diameter"] / 2.0 + V_EXP)
    else:
        for l in (0, 1):
            mr.paint_circle(v_grid[l], v["x"], v["y"], v["diameter"] / 2.0 + 18.0)


def fast_astar(t_g, v_g, p1, p2, max_iters=2500000):
    def pad_layers(p):
        ly = p.get("layer", 12)
        return (0, 1) if ly == 12 else ((0,) if ly == 1 else (1,))

    sx0, sy0 = round(p1["x"] / mr.STEP), round(p1["y"] / mr.STEP)
    gx0, gy0 = round(p2["x"] / mr.STEP), round(p2["y"] / mr.STEP)
    starts = []
    for l in pad_layers(p1):
        for r in range(0, 8):
            for dx in range(-r, r + 1):
                for dy in range(-r, r + 1):
                    nx, ny = sx0 + dx, sy0 + dy
                    if 0 <= nx < mr.NX and 0 <= ny < mr.NY and not t_g[l][nx * mr.NY + ny]:
                        if math.hypot(nx * mr.STEP - p1["x"], ny * mr.STEP - p1["y"]) <= 40.0:
                            starts.append((l, nx, ny))
            if starts:
                break
    goals = set()
    for l in pad_layers(p2):
        for r in range(0, 6):
            for dx in range(-r, r + 1):
                for dy in range(-r, r + 1):
                    nx, ny = gx0 + dx, gy0 + dy
                    if 0 <= nx < mr.NX and 0 <= ny < mr.NY and not t_g[l][nx * mr.NY + ny]:
                        goals.add((l, nx, ny))
            if goals:
                break
    if not starts or not goals:
        return None, f"no start/goal ({len(starts)}, {len(goals)})"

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
    NX, NY = mr.NX, mr.NY
    while pq:
        f, du, u = heapq.heappop(pq)
        if du > dist[u]:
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
            if 0 <= nx < NX and 0 <= ny < NY and not tg[nx * NY + ny]:
                if dx != 0 and dy != 0 and (tg[(x + dx) * NY + y] or tg[x * NY + (y + dy)]):
                    continue
                nd = du + step_cost
                v = (l * NX + nx) * NY + ny
                if nd < dist[v]:
                    dist[v] = nd
                    parent[v] = u
                    heapq.heappush(pq, (nd + heur(nx, ny), nd, v))
        idx_xy = x * NY + y
        if not vg0[idx_xy] and not vg1[idx_xy]:
            nl = 1 - l
            v = (nl * NX + x) * NY + y
            nd = du + 35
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


# Connect C_5V_MCU.2 (which joins U_ENC.15, U_ENC.8, C_BUCK_OUT2.2, C_BUCK_OUT3.2!) -> MAIN_ANCHORS first,
# then connect U_ENC.12 -> MAIN_ANCHORS (or C_5V_MCU.2 once connected)!
for ref, num in [("C_5V_MCU", "2"), ("U_ENC", "12")]:
    p = get_pad(ref, num)
    cands = sorted(anchors, key=lambda a: math.hypot(a[1]["x"] - p["x"], a[1]["y"] - p["y"]))[:6]
    solved = False
    for aname, ap in cands:
        res, msg = fast_astar(t_grid, v_grid, p, ap)
        if res is not None:
            segs, vias = res
            print(f"2. GND BRIDGE {ref}.{num} -> {aname}: {msg}", flush=True)
            for vx, vy in vias:
                rcli(["pcb", "via", "--net", "GND", "--x", str(round(vx, 2)), "--y", str(round(vy, 2)), "--hole", "12", "--diameter", "24"])
                for l in (0, 1):
                    mr.paint_circle(v_grid[l], vx, vy, mr.VIA_DIA / 2.0 + 18.0)
            for l, x1, y1, x2, y2 in segs:
                rcli(["pcb", "track", "--net", "GND", "--layer", str(1 if l == 0 else 2), "--width", "10",
                      "--x1", str(round(x1, 2)), "--y1", str(round(y1, 2)), "--x2", str(round(x2, 2)), "--y2", str(round(y2, 2))])
            anchors.append((f"{ref}_{num}", p))
            solved = True
            break
    if not solved:
        print(f"2. FAIL GND BRIDGE {ref}.{num}: last msg={msg}")

rcli(["pcb", "pour-rebuild"])
rcli(["pcb", "save"])
rcli(["doc", "reload"])
drc2 = json.loads(rcli(["pcb", "drc"], check=False))["result"]
print(f"FINAL STEP 4 DRC: passed={drc2['passed']}, groups={len(drc2['violations'])}")
for grp in drc2["violations"]:
    print(" ", grp["name"], len(grp.get("list", [])))
    for sub in grp.get("list", [])[:5]:
        for it in sub.get("list", [])[:5]:
            print("   ", it.get("errorObjType"), it.get("obj1", {}).get("typeName"), it.get("obj1", {}).get("suffix"), it.get("pos"), "id=", it.get("objs", [""])[0])
