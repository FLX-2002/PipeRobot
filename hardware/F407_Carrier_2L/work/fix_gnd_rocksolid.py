import heapq
import importlib.util
import json
import math
import subprocess
import sys

spec = importlib.util.spec_from_file_location("mr", r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\maze_route_21.py")
mr = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mr)

mr.CLR = 6.3
mr.T_EXPAND = mr.TRACE_W / 2.0 + mr.CLR   # 9.3 mil
mr.V_EXPAND = mr.VIA_DIA / 2.0 + mr.CLR   # 18.3 mil

d = json.load(open(r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\pcb_poured6.json", encoding="utf-8"))
d_short = json.load(open(r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\pcb_after_short.json", encoding="utf-8"))
short_l_ids = {x["primitiveId"] for x in d_short["copper"]["lines"]}
short_v_ids = {x["primitiveId"] for x in d_short["copper"]["vias"]}

# Lift CS1_C span (not in d_short) so R_VS2.2 can escape its 6579-cell box cleanly, then re-route CS1_C!
del_cs1c_lines = [ln for ln in d["copper"]["lines"] if ln.get("net") == "CS1_C" and ln["primitiveId"] not in short_l_ids]
del_cs1c_vias = [v for v in d["copper"]["vias"] if v.get("net") == "CS1_C" and v["primitiveId"] not in short_v_ids]

DEL_LINES = [
    "8a59d4feee966931", "bc5706f31de553b4", "aad347ea6590314a", "a21161c4141484a7",
    "3da9885d15c3069d", "4bec9cb17d494c60", "1f76ab97337cb9f0", "68943292b7576397",
    "67b3240552b64f49", "4d4b36db02ef7c3a", "81c5e568896711fe", "64641ad284a0233b",
    "8a19f074d0e92cfa",
    "238c30188603ee6d",
] + [ln["primitiveId"] for ln in del_cs1c_lines]
DEL_VIAS = ["7dd417dc791e67b6"] + [v["primitiveId"] for v in del_cs1c_vias]

dl_set, dv_set = set(DEL_LINES), set(DEL_VIAS)
d["copper"]["lines"] = [ln for ln in d["copper"]["lines"] if ln["primitiveId"] not in dl_set]
d["copper"]["vias"] = [v for v in d["copper"]["vias"] if v["primitiveId"] not in dv_set]
print(f"Lifted CS1_C span: {len(del_cs1c_lines)} tracks, {len(del_cs1c_vias)} vias")

by_ref = {c["designator"]: c for c in d["components"]}
def get_pad(ref, num):
    for p in by_ref[ref]["pads"]:
        if str(p["padNumber"]) == str(num):
            return p
    raise KeyError((ref, num))

EXCLUDED_REFS = {"R_VS2", "C_VS", "J_DRV_D", "C_CS1_D", "C_CS2_D", "C_CS3_D", "C_DRV_D", "U_ENC", "J_ENC_D"}
EXCLUDED_VIAS = {
    "1259fcaef858cdd8", "d595e815407ab4fc", "b1267bc927bb91f8", "c26b1e6edf3fb0de",
    "e5b76b691d072b78", "32c434caed7c580d", "5cf0be057cc26c2b", "c4dbda6589d07cab",
    "70bbb84acc56a25d", "9ed0ae4584409adb", "98a638eedecbf663", "98e8b73472737806",
    "7e8b51401ca6caf5", "b8d5cb52f27479ae", "abb3faa74804aa84", "04bdce19442c2f97",
    "37d70ff4428f32e9",
}

MAIN_BACKBONE = []
for comp in d["components"]:
    ref = comp["designator"]
    if ref in EXCLUDED_REFS:
        continue
    for p in comp["pads"]:
        if p.get("net") == "GND":
            ly = p.get("layer", 12)
            for l in ((0, 1) if ly == 12 else ([0] if ly == 1 else [1])):
                MAIN_BACKBONE.append((l, round(p["x"] / mr.STEP), round(p["y"] / mr.STEP), f"{ref}.{p['padNumber']}"))
for v in d["copper"]["vias"]:
    if v.get("net") == "GND" and v["primitiveId"] not in EXCLUDED_VIAS and abs(v["x"] % 350 - 150) < 20:
        gx, gy = round(v["x"] / mr.STEP), round(v["y"] / mr.STEP)
        MAIN_BACKBONE.append((0, gx, gy, f"via({v['x']},{v['y']})"))
        MAIN_BACKBONE.append((1, gx, gy, f"via({v['x']},{v['y']})"))
target_map = {(l, gx, gy): label for l, gx, gy, label in MAIN_BACKBONE}

t_grid, v_grid = mr.build_base_grids(d, {"GND", "CS1_C"})
# Block CS1_C pads and kept stubs as obstacles while routing GND!
for comp in d["components"]:
    for p in comp["pads"]:
        if p.get("net") == "CS1_C":
            ly = p.get("layer", 12)
            for l in ((0, 1) if ly == 12 else ([0] if ly == 1 else [1])):
                mr.paint_pad(t_grid[l], p, mr.T_EXPAND)
                mr.paint_pad(v_grid[l], p, mr.V_EXPAND)
for ln in d["copper"]["lines"]:
    if ln.get("net") == "CS1_C":
        l = 0 if ln["layer"] == 1 else 1
        mr.paint_seg(t_grid[l], ln["startX"], ln["startY"], ln["endX"], ln["endY"], ln["lineWidth"] / 2.0 + mr.T_EXPAND)
        mr.paint_seg(v_grid[l], ln["startX"], ln["startY"], ln["endX"], ln["endY"], ln["lineWidth"] / 2.0 + mr.V_EXPAND)

existing_gnd_via_exact = set()
for v in d["copper"]["vias"]:
    if v.get("net") == "GND":
        existing_gnd_via_exact.add((round(v["x"] / mr.STEP), round(v["y"] / mr.STEP)))

for comp in d["components"]:
    for p in comp["pads"]:
        if p.get("layer", 12) == 12:
            h = p.get("hole") or ["ROUND", 43.3]
            hr = float(h[1]) / 2.0 if len(h) > 1 else 22.0
            for l in (0, 1):
                if p.get("net") == "GND":
                    mr.paint_circle(v_grid[l], p["x"], p["y"], hr + 6.0 + 13.5)
                else:
                    mr.paint_pad(v_grid[l], p, max(mr.V_EXPAND, hr + 6.0 + 13.5 - min(p["width"], p["height"]) / 2.0))
for v in d["copper"]["vias"]:
    if v.get("net") == "GND":
        for l in (0, 1):
            mr.paint_circle(v_grid[l], v["x"], v["y"], v["diameter"] / 2.0 + 18.0)

DIRS = [(1, 0, 10), (-1, 0, 10), (0, 1, 10), (0, -1, 10), (1, 1, 14), (1, -1, 14), (-1, 1, 14), (-1, -1, 14)]
new_gnd_tracks, new_gnd_vias = [], []

ISLANDS = [
    [("R_VS2", "2"), ("C_VS", "2")],
    [("J_DRV_D", "1"), ("C_CS1_D", "2"), ("C_DRV_D", "2")],
    [("U_ENC", "12")],
    [("J_ENC_D", "3")],
]

for cluster in ISLANDS:
    label = f"{cluster[0][0]}.{cluster[0][1]}"
    dist, parent, pq, seed_pts = {}, {}, [], {}
    for ref, num in cluster:
        p = get_pad(ref, num)
        ly = p.get("layer", 12)
        layers = (0, 1) if ly == 12 else ((0,) if ly == 1 else (1,))
        sx0, sy0 = round(p["x"] / mr.STEP), round(p["y"] / mr.STEP)
        for l in layers:
            for dx, dy in [(0,0),(1,0),(-1,0),(0,1),(0,-1),(1,1),(-1,1),(1,-1),(-1,-1)]:
                nx, ny = sx0 + dx, sy0 + dy
                if 0 <= nx < mr.NX and 0 <= ny < mr.NY and not t_grid[l][nx * mr.NY + ny]:
                    st = (l, nx, ny)
                    if st not in dist:
                        dist[st] = 0
                        parent[st] = None
                        seed_pts[st] = p
                        heapq.heappush(pq, (0, st))
                    break
    reached, iters = None, 0
    while pq and iters < 600000:
        d_cur, u = heapq.heappop(pq)
        if d_cur > dist.get(u, 10**9):
            continue
        iters += 1
        l, x, y = u
        if u in target_map:
            reached = u
            break
        tg = t_grid[l]
        for dx, dy, sc in DIRS:
            nx, ny = x + dx, y + dy
            if nx < 0 or nx >= mr.NX or ny < 0 or ny >= mr.NY:
                continue
            if tg[nx * mr.NY + ny] and (l, nx, ny) not in target_map:
                continue
            if dx != 0 and dy != 0:
                if tg[(x + dx) * mr.NY + y] or tg[x * mr.NY + (y + dy)]:
                    continue
            nd = d_cur + sc
            v = (l, nx, ny)
            if nd < dist.get(v, 10**9):
                dist[v] = nd
                parent[v] = u
                heapq.heappush(pq, (nd, v))
        idx = x * mr.NY + y
        if (x, y) in existing_gnd_via_exact:
            nl = 1 - l
            nd = d_cur + 5
            v = (nl, x, y)
            if nd < dist.get(v, 10**9):
                dist[v] = nd
                parent[v] = u
                heapq.heappush(pq, (nd, v))
        elif not v_grid[0][idx] and not v_grid[1][idx]:
            nl = 1 - l
            nd = d_cur + 35
            v = (nl, x, y)
            if nd < dist.get(v, 10**9):
                dist[v] = nd
                parent[v] = u
                heapq.heappush(pq, (nd, v))
    if reached is None:
        print(f"FAIL {label} after {iters} iters")
        sys.exit(2)

    path = []
    cur = reached
    while cur is not None:
        path.append(cur)
        cur = parent[cur]
    path.reverse()
    p = seed_pts[path[0]]

    segs, vias = [], []
    sx_r, sy_r = path[0][1] * mr.STEP, path[0][2] * mr.STEP
    if math.hypot(sx_r - p["x"], sy_r - p["y"]) > 0.1:
        segs.append((path[0][0], p["x"], p["y"], sx_r, sy_r))
    run_start, prev_dir = path[0], None
    for k in range(1, len(path)):
        l0, x0, y0 = path[k - 1]
        l1, x1, y1 = path[k]
        if l1 != l0:
            if (x0, y0) != (run_start[1], run_start[2]):
                segs.append((l0, run_start[1] * mr.STEP, run_start[2] * mr.STEP, x0 * mr.STEP, y0 * mr.STEP))
            if (x1, y1) not in existing_gnd_via_exact:
                vias.append((x1 * mr.STEP, y1 * mr.STEP))
            run_start, prev_dir = (l1, x1, y1), None
        else:
            d_dir = (x1 - x0, y1 - y0)
            if prev_dir is not None and d_dir != prev_dir:
                segs.append((l0, run_start[1] * mr.STEP, run_start[2] * mr.STEP, x0 * mr.STEP, y0 * mr.STEP))
                run_start = (l0, x0, y0)
            prev_dir = d_dir
    lx, ly = path[-1][1] * mr.STEP, path[-1][2] * mr.STEP
    if (path[-1][1], path[-1][2]) != (run_start[1], run_start[2]):
        segs.append((path[-1][0], run_start[1] * mr.STEP, run_start[2] * mr.STEP, lx, ly))

    for l, x1, y1, x2, y2 in segs:
        new_gnd_tracks.append((l, x1, y1, x2, y2))
        mr.paint_seg(t_grid[l], x1, y1, x2, y2, mr.T_EXPAND)
        mr.paint_seg(v_grid[l], x1, y1, x2, y2, mr.V_EXPAND)
    for vx, vy in vias:
        new_gnd_vias.append((vx, vy))
        for l in (0, 1):
            mr.paint_circle(v_grid[l], vx, vy, 12.0 + 18.0)
            mr.paint_circle(t_grid[l], vx, vy, 12.0 + mr.T_EXPAND)
    print(f"OK   {label} (from {p['x']},{p['y']}) -> {target_map[reached]} ({len(segs)} segs, {len(vias)} vias, {iters} iters)")

# Re-route CS1_C (H_A2.21 -> R_CS1_C.2) cleanly around the newly placed GND links!
d_cs = json.load(open(r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\pcb_poured6.json", encoding="utf-8"))
d_cs["copper"]["lines"] = [ln for ln in d_cs["copper"]["lines"] if ln["primitiveId"] not in dl_set]
d_cs["copper"]["vias"] = [v for v in d_cs["copper"]["vias"] if v["primitiveId"] not in dv_set]
for l, x1, y1, x2, y2 in new_gnd_tracks:
    d_cs["copper"]["lines"].append({"layer": 1 if l == 0 else 2, "startX": x1, "startY": y1, "endX": x2, "endY": y2, "lineWidth": 6, "net": "GND"})
for vx, vy in new_gnd_vias:
    d_cs["copper"]["vias"].append({"x": vx, "y": vy, "diameter": 24, "holeDiameter": 12, "net": "GND"})

mr.CLR = 6.5
mr.T_EXPAND = mr.TRACE_W / 2.0 + mr.CLR
mr.V_EXPAND = mr.VIA_DIA / 2.0 + mr.CLR
tgc, vgc = mr.build_base_grids(d_cs, {"CS1_C"})
for comp in d_cs["components"]:
    for p in comp["pads"]:
        if p.get("layer", 12) == 12:
            h = p.get("hole") or ["ROUND", 43.3]
            hr = float(h[1]) / 2.0 if len(h) > 1 else 22.0
            for l in (0, 1):
                mr.paint_pad(vgc[l], p, max(mr.V_EXPAND, hr + 6.0 + 13.5 - min(p["width"], p["height"]) / 2.0))

def fast_astar_cs(t_g, v_g, p1, p2, max_iters=3000000):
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
                        starts.append((l, nx, ny)); found = True; break
                if found: break
            if found: break
    goals = set()
    for l in pad_layers(p2):
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                nx, ny = gx0 + dx, gy0 + dy
                if 0 <= nx < mr.NX and 0 <= ny < mr.NY and not t_g[l][nx * mr.NY + ny]:
                    goals.add((l, nx, ny))
    if not starts or not goals:
        return None, f"no free start/goal ({len(starts)}, {len(goals)})"
    TOTAL = 2 * mr.NX * mr.NY
    dist = [10**9] * TOTAL
    parent = [-1] * TOTAL
    pq = []
    def heur(x, y):
        dx, dy = abs(x - gx0), abs(y - gy0)
        mn, mx = (dx, dy) if dx < dy else (dy, dx)
        return int((mn * 14 + (mx - mn) * 10) * 1.25)
    for l, sx, sy in starts:
        id0 = (l * mr.NX + sx) * mr.NY + sy
        dist[id0] = 0
        heapq.heappush(pq, (heur(sx, sy), 0, id0))
    tg0, tg1, vg0, vg1 = t_g[0], t_g[1], v_g[0], v_g[1]
    reached, iters = -1, 0
    while pq:
        f, d_cur, u = heapq.heappop(pq)
        if d_cur > dist[u]: continue
        iters += 1
        l = u // (mr.NX * mr.NY); rem = u % (mr.NX * mr.NY); x = rem // mr.NY; y = rem % mr.NY
        if (l, x, y) in goals: reached = u; break
        if iters > max_iters: break
        tg = tg0 if l == 0 else tg1
        for dx, dy, step_cost in DIRS:
            nx, ny = x + dx, y + dy
            if nx < 0 or nx >= mr.NX or ny < 0 or ny >= mr.NY or tg[nx * mr.NY + ny]: continue
            if dx != 0 and dy != 0 and (tg[(x + dx) * mr.NY + y] or tg[x * mr.NY + (y + dy)]): continue
            nd = d_cur + step_cost + (1 if ((l == 0 and dx == 0) or (l == 1 and dy == 0)) else 0)
            v = (l * mr.NX + nx) * mr.NY + ny
            if nd < dist[v]:
                dist[v] = nd; parent[v] = u; heapq.heappush(pq, (nd + heur(nx, ny), nd, v))
        idx_xy = x * mr.NY + y
        if not vg0[idx_xy] and not vg1[idx_xy]:
            nl = 1 - l; v = (nl * mr.NX + x) * mr.NY + y; nd = d_cur + 35
            if nd < dist[v]:
                dist[v] = nd; parent[v] = u; heapq.heappush(pq, (nd + heur(x, y), nd, v))
    if reached == -1: return None, f"exhausted after {iters}"
    path, cur = [], reached
    while cur != -1:
        l = cur // (mr.NX * mr.NY); rem = cur % (mr.NX * mr.NY); path.append((l, rem // mr.NY, rem % mr.NY)); cur = parent[cur]
    path.reverse()
    segs, vias = [], []
    sx_r, sy_r = path[0][1] * mr.STEP, path[0][2] * mr.STEP
    if math.hypot(sx_r - p1["x"], sy_r - p1["y"]) > 0.1: segs.append((path[0][0], p1["x"], p1["y"], sx_r, sy_r))
    rs, pd = path[0], None
    for k in range(1, len(path)):
        l0, x0, y0 = path[k - 1]; l1, x1, y1 = path[k]
        if l1 != l0:
            if (x0, y0) != (rs[1], rs[2]): segs.append((l0, rs[1]*mr.STEP, rs[2]*mr.STEP, x0*mr.STEP, y0*mr.STEP))
            vias.append((x1*mr.STEP, y1*mr.STEP)); rs, pd = (l1, x1, y1), None
        else:
            dd = (x1 - x0, y1 - y0)
            if pd is not None and dd != pd:
                segs.append((l0, rs[1]*mr.STEP, rs[2]*mr.STEP, x0*mr.STEP, y0*mr.STEP)); rs = (l0, x0, y0)
            pd = dd
    lx, ly = path[-1][1] * mr.STEP, path[-1][2] * mr.STEP
    if (path[-1][1], path[-1][2]) != (rs[1], rs[2]): segs.append((path[-1][0], rs[1]*mr.STEP, rs[2]*mr.STEP, lx, ly))
    if math.hypot(p2["x"] - lx, p2["y"] - ly) > 0.1: segs.append((path[-1][0], lx, ly, p2["x"], p2["y"]))
    return (segs, vias), f"ok ({len(segs)} segs, {len(vias)} vias, {iters} iters)"

pa, pb = get_pad("H_A2", "21"), get_pad("R_CS1_C", "2")
res_c, msg_c = fast_astar_cs(tgc, vgc, pa, pb)
if res_c is None:
    res_c, msg_c = fast_astar_cs(tgc, vgc, pb, pa)
if res_c is None:
    print(f"FAIL CS1_C re-route: {msg_c}")
    sys.exit(3)
cs1c_segs, cs1c_vias = res_c
print(f"OK   CS1_C -> {msg_c}")

if "--apply" in sys.argv:
    EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
    WIN = sys.argv[sys.argv.index("--apply") + 1]
    PCB = "86cbf146df172191"
    def rcli(args, check=True):
        r = subprocess.run([EXE] + args + ["--window", WIN, "--doc", PCB], capture_output=True, text=True, encoding="utf-8", errors="replace")
        if check and r.returncode != 0:
            raise RuntimeError(f"{' '.join(args)}\n{r.stdout}\n{r.stderr}")
    rcli(["pcb", "track-delete", "--ids", ",".join(DEL_LINES)], check=False)
    rcli(["pcb", "via-delete", "--ids", ",".join(DEL_VIAS)], check=False)
    for vx, vy in new_gnd_vias:
        rcli(["pcb", "via", "--net", "GND", "--x", str(round(vx, 2)), "--y", str(round(vy, 2)), "--hole", "12", "--diameter", "24"])
    for l, x1, y1, x2, y2 in new_gnd_tracks:
        rcli(["pcb", "track", "--net", "GND", "--layer", str(1 if l == 0 else 2), "--width", "6",
              "--x1", str(round(x1, 2)), "--y1", str(round(y1, 2)), "--x2", str(round(x2, 2)), "--y2", str(round(y2, 2))])
    for vx, vy in cs1c_vias:
        rcli(["pcb", "via", "--net", "CS1_C", "--x", str(round(vx, 2)), "--y", str(round(vy, 2)), "--hole", "12", "--diameter", "24"])
    for l, x1, y1, x2, y2 in cs1c_segs:
        rcli(["pcb", "track", "--net", "CS1_C", "--layer", str(1 if l == 0 else 2), "--width", "6",
              "--x1", str(round(x1, 2)), "--y1", str(round(y1, 2)), "--x2", str(round(x2, 2)), "--y2", str(round(y2, 2))])
    rcli(["pcb", "pour-rebuild"])
    rcli(["pcb", "save"])
    rcli(["doc", "reload"])
    print("Applied 4/4 GND backbone links + CS1_C reroute + rebuilt pours!")
