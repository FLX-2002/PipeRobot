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


d = json.load(open(rf"{WORK}\pcb_v3_poured5.json", encoding="utf-8"))
by_ref = {c["designator"]: c for c in d["components"]}
def get_pad(ref, num):
    for p in by_ref[ref]["pads"]:
        if str(p.get("padNumber", p.get("number"))) == str(num):
            return p
    raise KeyError((ref, num))

# 1. Lift ENC_I_P (all lines & vias on net ENC_I_P -> only 2 edges: J_ENC_D.10->R_ENC_I.1 and R_ENC_I.1->U_ENC.10!)
enc_ip_lines = [l["primitiveId"] for l in d["copper"]["lines"] if l.get("net") == "ENC_I_P"]
enc_ip_vias = [v["primitiveId"] for v in d["copper"]["vias"] if v.get("net") == "ENC_I_P"]
print(f"1. Lifting ENC_I_P ({len(enc_ip_lines)} lines, {len(enc_ip_vias)} vias) to free U_ENC.12 L2 pocket...", flush=True)
if enc_ip_lines:
    rcli(["pcb", "track-delete", "--ids", ",".join(enc_ip_lines)])
if enc_ip_vias:
    rcli(["pcb", "via-delete", "--ids", ",".join(enc_ip_vias)])

d["copper"]["lines"] = [l for l in d["copper"]["lines"] if l.get("net") != "ENC_I_P"]
d["copper"]["vias"] = [v for v in d["copper"]["vias"] if v.get("net") != "ENC_I_P"]

# Build base grid excluding GND & ENC_I_P? No, keep non-GND copper EXCEPT ENC_I_P as obstacles,
# and add ENC_I_P's pads as obstacles while routing GND!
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

for c in d["components"]:
    for p in c["pads"]:
        net = p.get("net") or ""
        ly = p.get("layer", 12)
        if ly == 12:
            for l in (0, 1):
                mr.paint_pad(v_grid[l], p, 24.0)
                if net != "GND":
                    mr.paint_pad(t_grid[l], p, T_EXP + 1.5)
        elif net != "GND":
            l = 0 if ly == 1 else 1
            mr.paint_pad(t_grid[l], p, T_EXP)
            mr.paint_pad(v_grid[l], p, V_EXP)

for p in by_ref["J_ENC_D"]["pads"]:
    for l in (0, 1):
        mr.paint_pad(t_grid[l], p, T_EXP + 2.0)

for ln in d["copper"]["lines"]:
    if ln.get("net") != "GND":
        l = 0 if ln["layer"] == 1 else 1
        mr.paint_seg(t_grid[l], ln["startX"], ln["startY"], ln["endX"], ln["endY"], ln["lineWidth"] / 2.0 + T_EXP)
        mr.paint_seg(v_grid[l], ln["startX"], ln["startY"], ln["endX"], ln["endY"], ln["lineWidth"] / 2.0 + V_EXP)

for v in d["copper"]["vias"]:
    if v.get("net") != "GND":
        for l in (0, 1):
            mr.paint_circle(t_grid[l], v["x"], v["y"], v["diameter"] / 2.0 + T_EXP)
            mr.paint_circle(v_grid[l], v["x"], v["y"], v["diameter"] / 2.0 + V_EXP)
    else:
        for l in (0, 1):
            mr.paint_circle(v_grid[l], v["x"], v["y"], v["diameter"] / 2.0 + 18.0)


def fast_astar(t_g, v_g, start_opts, goal_pad, max_iters=2500000):
    gx0, gy0 = round(goal_pad["x"] / mr.STEP), round(goal_pad["y"] / mr.STEP)
    goals = set()
    gly = goal_pad.get("layer", 12)
    for l in ((0, 1) if gly == 12 else ((0,) if gly == 1 else (1,))):
        for r in range(0, 5):
            for dx in range(-r, r + 1):
                for dy in range(-r, r + 1):
                    nx, ny = gx0 + dx, gy0 + dy
                    if 0 <= nx < mr.NX and 0 <= ny < mr.NY and not t_g[l][nx * mr.NY + ny]:
                        goals.add((l, nx, ny))
            if goals:
                break
    if not start_opts or not goals:
        return None, f"no start/goal ({len(start_opts)}, {len(goals)})"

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

    for l, sx, sy in start_opts:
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
    if math.hypot(goal_pad["x"] - lx, goal_pad["y"] - ly) > 0.1:
        segs.append((path[-1][0], lx, ly, goal_pad["x"], goal_pad["y"]))
    return (segs, vias), f"ok ({len(segs)} segs, {len(vias)} vias)"


# 2. Route U_ENC.12 (1710,3180) and U_ENC.15 (1880,3020) directly to giant NE/NW GND backbone pads (NOT R_FB2.2!)
GIANT_ANCHORS = [
    ("C_BUCK_IN3", "2"), ("C_BUCK_IN2", "2"), ("C_BUCK_IN1", "2"),
    ("U_BUCK", "7"), ("J_PWR_IN", "3"), ("H_A1", "1"), ("H_A2", "1"),
]
anchors = [(f"{r}_{n}", get_pad(r, n)) for r, n in GIANT_ANCHORS]

added_gnd_segs = []
added_gnd_vias = []

for label, sly, sx, sy in [("U_ENC.12 via(1710,3180)", 1, 1710, 3180), ("U_ENC.15 via(1880,3020)", 1, 1880, 3020)]:
    cands = sorted(anchors, key=lambda a: math.hypot(a[1]["x"] - sx, a[1]["y"] - sy))
    solved = False
    for aname, ap in cands:
        res, msg = fast_astar(t_grid, v_grid, [(sly, round(sx / mr.STEP), round(sy / mr.STEP))], ap)
        if res is not None:
            segs, vias = res
            print(f"2. GND BRIDGE {label} -> {aname}: {msg}", flush=True)
            for vx, vy in vias:
                rcli(["pcb", "via", "--net", "GND", "--x", str(round(vx, 2)), "--y", str(round(vy, 2)), "--hole", "12", "--diameter", "24"])
                for l in (0, 1):
                    mr.paint_circle(v_grid[l], vx, vy, mr.VIA_DIA / 2.0 + 18.0)
                added_gnd_vias.append((vx, vy))
            for l, x1, y1, x2, y2 in segs:
                rcli(["pcb", "track", "--net", "GND", "--layer", str(1 if l == 0 else 2), "--width", "10",
                      "--x1", str(round(x1, 2)), "--y1", str(round(y1, 2)), "--x2", str(round(x2, 2)), "--y2", str(round(y2, 2))])
                added_gnd_segs.append((l, x1, y1, x2, y2))
            solved = True
            break
    if not solved:
        raise RuntimeError(f"FAIL GND BRIDGE {label}: {msg}")

# 3. Rebuild grid with ALL GND copper (including newly added!) as obstacles, unmask ENC_I_P pads, and re-route ENC_I_P!
t2 = [bytearray(mr.NX * mr.NY), bytearray(mr.NX * mr.NY)]
v2 = [bytearray(mr.NX * mr.NY), bytearray(mr.NX * mr.NY)]
for x in range(mr.NX):
    for y in range(mr.NY):
        if x < 5 or x > mr.NX - 6 or y < 5 or y > mr.NY - 6:
            t2[0][x * mr.NY + y] = 1
            t2[1][x * mr.NY + y] = 1
        if x < 6 or x > mr.NX - 7 or y < 6 or y > mr.NY - 7:
            v2[0][x * mr.NY + y] = 1
            v2[1][x * mr.NY + y] = 1

for c in d["components"]:
    for p in c["pads"]:
        net = p.get("net") or ""
        ly = p.get("layer", 12)
        if ly == 12:
            for l in (0, 1):
                mr.paint_pad(v2[l], p, 24.0)
                if net != "ENC_I_P":
                    mr.paint_pad(t2[l], p, T_EXP + 1.0)
        elif net != "ENC_I_P":
            l = 0 if ly == 1 else 1
            mr.paint_pad(t2[l], p, T_EXP)
            mr.paint_pad(v2[l], p, V_EXP)

for ln in d["copper"]["lines"]:
    l = 0 if ln["layer"] == 1 else 1
    mr.paint_seg(t2[l], ln["startX"], ln["startY"], ln["endX"], ln["endY"], ln["lineWidth"] / 2.0 + T_EXP)
    mr.paint_seg(v2[l], ln["startX"], ln["startY"], ln["endX"], ln["endY"], ln["lineWidth"] / 2.0 + V_EXP)
for l, x1, y1, x2, y2 in added_gnd_segs:
    mr.paint_seg(t2[l], x1, y1, x2, y2, mr.TRACE_W / 2.0 + T_EXP)
    mr.paint_seg(v2[l], x1, y1, x2, y2, mr.TRACE_W / 2.0 + V_EXP)
for v in d["copper"]["vias"]:
    for l in (0, 1):
        mr.paint_circle(t2[l], v["x"], v["y"], v["diameter"] / 2.0 + T_EXP)
        mr.paint_circle(v2[l], v["x"], v["y"], v["diameter"] / 2.0 + V_EXP)
for vx, vy in added_gnd_vias:
    for l in (0, 1):
        mr.paint_circle(t2[l], vx, vy, mr.VIA_DIA / 2.0 + T_EXP)
        mr.paint_circle(v2[l], vx, vy, mr.VIA_DIA / 2.0 + V_EXP)


def get_starts(tg, pad):
    ly = pad.get("layer", 12)
    sx0, sy0 = round(pad["x"] / mr.STEP), round(pad["y"] / mr.STEP)
    out = []
    for l in ((0, 1) if ly == 12 else ((0,) if ly == 1 else (1,))):
        for r in range(0, 4):
            for dx in range(-r, r + 1):
                for dy in range(-r, r + 1):
                    nx, ny = sx0 + dx, sy0 + dy
                    if 0 <= nx < mr.NX and 0 <= ny < mr.NY and not tg[l][nx * mr.NY + ny]:
                        out.append((l, nx, ny))
            if out:
                break
    return out


for a_ref, a_pin, b_ref, b_pin in [("J_ENC_D", "10", "R_ENC_I", "1"), ("R_ENC_I", "1", "U_ENC", "10")]:
    p1 = get_pad(a_ref, a_pin)
    p2 = get_pad(b_ref, b_pin)
    res, msg = fast_astar(t2, v2, get_starts(t2, p1), p2)
    if res is None:
        res, msg = fast_astar(t2, v2, get_starts(t2, p2), p1)
        if res is not None:
            p1, p2 = p2, p1
    if res is None:
        raise RuntimeError(f"FAIL re-routing ENC_I_P ({a_ref}.{a_pin}->{b_ref}.{b_pin}): {msg}")
    segs, vias = res
    # Prepend connection from p1 center to segs[0] start if needed
    if segs:
        sx0, sy0 = segs[0][1], segs[0][2]
        if math.hypot(sx0 - p1["x"], sy0 - p1["y"]) > 0.1:
            segs.insert(0, (segs[0][0], p1["x"], p1["y"], sx0, sy0))
    else:
        segs.append((0, p1["x"], p1["y"], p2["x"], p2["y"]))
    print(f"3. Re-routed ENC_I_P ({a_ref}.{a_pin}->{b_ref}.{b_pin}): {msg}", flush=True)
    for vx, vy in vias:
        rcli(["pcb", "via", "--net", "ENC_I_P", "--x", str(round(vx, 2)), "--y", str(round(vy, 2)), "--hole", "12", "--diameter", "24"])
        for l in (0, 1):
            mr.paint_circle(v2[l], vx, vy, mr.VIA_DIA / 2.0 + 18.0)
    for l, x1, y1, x2, y2 in segs:
        rcli(["pcb", "track", "--net", "ENC_I_P", "--layer", str(1 if l == 0 else 2), "--width", "10",
              "--x1", str(round(x1, 2)), "--y1", str(round(y1, 2)), "--x2", str(round(x2, 2)), "--y2", str(round(y2, 2))])

rcli(["pcb", "pour-rebuild"])
rcli(["pcb", "save"])
rcli(["doc", "reload"])
drc2 = json.loads(rcli(["pcb", "drc"], check=False))["result"]
print(f"FINAL STEP 4 DRC: passed={drc2['passed']}, groups={len(drc2['violations'])}")
for grp in drc2["violations"]:
    print(" ", grp["name"], len(grp.get("list", [])))
    for sub in grp.get("list", [])[:5]:
        for it in sub.get("list", [])[:5]:
            print("   ", it.get("errorObjType"), it.get("obj1", {}).get("suffix"), it.get("pos"))
