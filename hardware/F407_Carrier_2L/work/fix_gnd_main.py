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

d = json.load(open(r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\pcb_poured2.json", encoding="utf-8"))
d_short = json.load(open(r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\pcb_after_short.json", encoding="utf-8"))
short_l_ids = {x["primitiveId"] for x in d_short["copper"]["lines"]}
short_v_ids = {x["primitiveId"] for x in d_short["copper"]["vias"]}

# Temporarily lift CS3_D span (H_B1.29 -> R_CS3_D.2) so J_DRV_D.1 can escape cleanly, then re-route CS3_D!
del_cs3d_lines = [ln for ln in d["copper"]["lines"] if ln.get("net") == "CS3_D" and ln["primitiveId"] not in short_l_ids]
del_cs3d_vias = [v for v in d["copper"]["vias"] if v.get("net") == "CS3_D" and v["primitiveId"] not in short_v_ids]
del_l_ids = {x["primitiveId"] for x in del_cs3d_lines}
del_v_ids = {x["primitiveId"] for x in del_cs3d_vias}
d["copper"]["lines"] = [ln for ln in d["copper"]["lines"] if ln["primitiveId"] not in del_l_ids]
d["copper"]["vias"] = [v for v in d["copper"]["vias"] if v["primitiveId"] not in del_v_ids]
print(f"Lifted CS3_D span: {len(del_cs3d_lines)} tracks, {len(del_cs3d_vias)} vias")

BAD_PADS = [
    ("C_CS1_D", "2"), ("C_CS2_D", "2"), ("C_CS3_D", "2"),
    ("U_CAN", "8"), ("J_UART", "4"), ("J_CAN", "4"), ("J_HALL_C", "2"),
    ("J_DRV_D", "1"), ("U_ENC", "15"), ("U_ENC", "12"),
    ("C_ENC", "2"), ("J_DRV_A", "1"), ("J_ENC_D", "3"),
]
BAD_VIA_IDS = {
    "319de660bbc36cf5", "1f1dcf43bc443997", "e35805a8243d9b5d", "10b70595d7856e54",
    "66dc91295b222ebd", "b44e43e642748fb9", "3158d67adb508109", "2f8261f6f77b7e36",
    "d595e815407ab4fc", "02a87d5c5f4e5558",
}
bad_pad_set = set(BAD_PADS)

by_ref = {c["designator"]: c for c in d["components"]}
def get_pad(ref, num):
    for p in by_ref[ref]["pads"]:
        if str(p["padNumber"]) == str(num):
            return p
    raise KeyError((ref, num))

# Grids excluding GND & CS3_D (then we paint remaining CS3_D R<->C stubs/pads before GND, and add GND before CS3_D!)
t_grid, v_grid = mr.build_base_grids(d, {"GND", "CS3_D"})
# Paint all CS3_D pads and remaining CS3_D stubs as obstacles for GND!
for comp in d["components"]:
    for p in comp["pads"]:
        if p.get("net") == "CS3_D":
            ly = p.get("layer", 12)
            for l in ((0, 1) if ly == 12 else ([0] if ly == 1 else [1])):
                mr.paint_pad(t_grid[l], p, mr.T_EXPAND)
                mr.paint_pad(v_grid[l], p, mr.V_EXPAND)
for ln in d["copper"]["lines"]:
    if ln.get("net") == "CS3_D":
        l = 0 if ln["layer"] == 1 else 1
        mr.paint_seg(t_grid[l], ln["startX"], ln["startY"], ln["endX"], ln["endY"], ln["lineWidth"] / 2.0 + mr.T_EXPAND)
        mr.paint_seg(v_grid[l], ln["startX"], ln["startY"], ln["endX"], ln["endY"], ln["lineWidth"] / 2.0 + mr.V_EXPAND)

existing_gnd_via_cells = set()
for v in d["copper"]["vias"]:
    if v.get("net") == "GND":
        gx, gy = round(v["x"] / mr.STEP), round(v["y"] / mr.STEP)
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if dx * dx + dy * dy <= 1:
                    existing_gnd_via_cells.add((gx + dx, gy + dy))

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

v_grid_no_smd = [bytearray(v_grid[0]), bytearray(v_grid[1])]
for comp in d["components"]:
    for p in comp["pads"]:
        if p.get("layer", 12) != 12 and p.get("net") == "GND":
            l = 0 if p["layer"] == 1 else 1
            mr.paint_pad(v_grid[l], p, 14.0)

main_gnd_pts = []
for comp in d["components"]:
    ref = comp["designator"]
    for p in comp["pads"]:
        if p.get("net") == "GND" and (ref, str(p["padNumber"])) not in bad_pad_set:
            ly = p.get("layer", 12)
            for l in ((0, 1) if ly == 12 else ([0] if ly == 1 else [1])):
                main_gnd_pts.append((l, round(p["x"] / mr.STEP), round(p["y"] / mr.STEP)))
for v in d["copper"]["vias"]:
    if v.get("net") == "GND" and v["primitiveId"] not in BAD_VIA_IDS:
        gx, gy = round(v["x"] / mr.STEP), round(v["y"] / mr.STEP)
        main_gnd_pts.append((0, gx, gy))
        main_gnd_pts.append((1, gx, gy))

main_gnd_set = set(main_gnd_pts)
DIRS = [(1, 0, 10), (-1, 0, 10), (0, 1, 10), (0, -1, 10), (1, 1, 14), (1, -1, 14), (-1, 1, 14), (-1, -1, 14)]
new_gnd_tracks = []
new_gnd_vias = []

def route_to_main(ref, num):
    p = get_pad(ref, num)
    ly = p.get("layer", 12)
    layers = (0, 1) if ly == 12 else ((0,) if ly == 1 else (1,))
    sx0, sy0 = round(p["x"] / mr.STEP), round(p["y"] / mr.STEP)
    near = sorted(main_gnd_pts, key=lambda pt: (pt[1] - sx0)**2 + (pt[2] - sy0)**2)
    tx0, ty0 = near[0][1], near[0][2]

    def run_astar(vg_use):
        dist = {}
        parent = {}
        pq = []
        for l in layers:
            for dx, dy in [(0,0),(1,0),(-1,0),(0,1),(0,-1),(1,1),(-1,1),(1,-1),(-1,-1)]:
                nx, ny = sx0 + dx, sy0 + dy
                if 0 <= nx < mr.NX and 0 <= ny < mr.NY and not t_grid[l][nx * mr.NY + ny]:
                    st = (l, nx, ny)
                    dist[st] = 0
                    parent[st] = None
                    heapq.heappush(pq, (int(math.hypot(nx - tx0, ny - ty0) * 8), 0, st))
                    break
        iters = 0
        while pq and iters < 400000:
            f, d_cur, u = heapq.heappop(pq)
            if d_cur > dist.get(u, 10**9):
                continue
            iters += 1
            l, x, y = u
            if u in main_gnd_set:
                return u, parent, iters
            tg = t_grid[l]
            for dx, dy, sc in DIRS:
                nx, ny = x + dx, y + dy
                if nx < 0 or nx >= mr.NX or ny < 0 or ny >= mr.NY:
                    continue
                if tg[nx * mr.NY + ny] and (l, nx, ny) not in main_gnd_set:
                    continue
                if dx != 0 and dy != 0:
                    if tg[(x + dx) * mr.NY + y] or tg[x * mr.NY + (y + dy)]:
                        continue
                nd = d_cur + sc
                v = (l, nx, ny)
                if nd < dist.get(v, 10**9):
                    dist[v] = nd
                    parent[v] = u
                    heapq.heappush(pq, (nd + int(math.hypot(nx - tx0, ny - ty0) * 8), nd, v))
            idx = x * mr.NY + y
            if (x, y) in existing_gnd_via_cells:
                nl = 1 - l
                nd = d_cur + 5
                v = (nl, x, y)
                if nd < dist.get(v, 10**9):
                    dist[v] = nd
                    parent[v] = u
                    heapq.heappush(pq, (nd + int(math.hypot(x - tx0, y - ty0) * 8), nd, v))
            elif not vg_use[0][idx] and not vg_use[1][idx]:
                nl = 1 - l
                nd = d_cur + 35
                v = (nl, x, y)
                if nd < dist.get(v, 10**9):
                    dist[v] = nd
                    parent[v] = u
                    heapq.heappush(pq, (nd + int(math.hypot(x - tx0, y - ty0) * 8), nd, v))
        return None, parent, iters

    reached, parent, iters = run_astar(v_grid)
    if reached is None:
        reached, parent, iters = run_astar(v_grid_no_smd)
    if reached is None:
        print(f"  FAIL {ref}.{num} ({p['x']},{p['y']}) after {iters} iters")
        return False

    path = []
    cur = reached
    while cur is not None:
        path.append(cur)
        cur = parent[cur]
    path.reverse()

    segs, vias = [], []
    sx_r, sy_r = path[0][1] * mr.STEP, path[0][2] * mr.STEP
    if math.hypot(sx_r - p["x"], sy_r - p["y"]) > 0.1:
        segs.append((path[0][0], p["x"], p["y"], sx_r, sy_r))
    run_start = path[0]
    prev_dir = None
    for k in range(1, len(path)):
        l0, x0, y0 = path[k - 1]
        l1, x1, y1 = path[k]
        if l1 != l0:
            if (x0, y0) != (run_start[1], run_start[2]):
                segs.append((l0, run_start[1] * mr.STEP, run_start[2] * mr.STEP, x0 * mr.STEP, y0 * mr.STEP))
            if (x1, y1) not in existing_gnd_via_cells:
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

    for l, x1, y1, x2, y2 in segs:
        new_gnd_tracks.append((l, x1, y1, x2, y2))
        mr.paint_seg(t_grid[l], x1, y1, x2, y2, mr.T_EXPAND)
        mr.paint_seg(v_grid[l], x1, y1, x2, y2, mr.V_EXPAND)
        mr.paint_seg(v_grid_no_smd[l], x1, y1, x2, y2, mr.V_EXPAND)
    for vx, vy in vias:
        new_gnd_vias.append((vx, vy))
        for l in (0, 1):
            mr.paint_circle(v_grid[l], vx, vy, 12.0 + 18.0)
            mr.paint_circle(v_grid_no_smd[l], vx, vy, 12.0 + 18.0)
            mr.paint_circle(t_grid[l], vx, vy, 12.0 + mr.T_EXPAND)
    for l, x, y in path:
        main_gnd_set.add((l, x, y))
        main_gnd_pts.append((l, x, y))
    print(f"  OK   {ref}.{num} -> {reached} ({len(segs)} segs, {len(vias)} vias, {iters} iters)")
    return True

ok_cnt = sum(1 for ref, num in BAD_PADS if route_to_main(ref, num))
print(f"Main GND links: {ok_cnt}/{len(BAD_PADS)}, tracks={len(new_gnd_tracks)}, vias={len(new_gnd_vias)}")
if ok_cnt != len(BAD_PADS):
    sys.exit(2)

# Now rebuild grids with ALL GND pads/tracks/vias (including newly routed GND links) and route CS3_D cleanly!
d_cs3 = json.load(open(r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\pcb_poured2.json", encoding="utf-8"))
d_cs3["copper"]["lines"] = [ln for ln in d_cs3["copper"]["lines"] if ln["primitiveId"] not in del_l_ids]
d_cs3["copper"]["vias"] = [v for v in d_cs3["copper"]["vias"] if v["primitiveId"] not in del_v_ids]
for l, x1, y1, x2, y2 in new_gnd_tracks:
    d_cs3["copper"]["lines"].append({"layer": 1 if l == 0 else 2, "startX": x1, "startY": y1, "endX": x2, "endY": y2, "lineWidth": 6, "net": "GND"})
for vx, vy in new_gnd_vias:
    d_cs3["copper"]["vias"].append({"x": vx, "y": vy, "diameter": 24, "holeDiameter": 12, "net": "GND"})

mr.CLR = 7.0
mr.T_EXPAND = mr.TRACE_W / 2.0 + mr.CLR
mr.V_EXPAND = mr.VIA_DIA / 2.0 + mr.CLR
tg3, vg3 = mr.build_base_grids(d_cs3, {"CS3_D"})
for comp in d_cs3["components"]:
    for p in comp["pads"]:
        if p.get("layer", 12) == 12:
            for l in (0, 1):
                mr.paint_pad(vg3[l], p, 24.0)
p_a, p_b = get_pad("H_B1", "29"), get_pad("R_CS3_D", "2")
res_cs3, msg_cs3 = mr.astar_route(tg3, vg3, p_a, p_b)
if res_cs3 is None:
    res_cs3, msg_cs3 = mr.astar_route(tg3, vg3, p_b, p_a)
if res_cs3 is None:
    print(f"  FAIL CS3_D re-route: {msg_cs3}")
    sys.exit(3)
cs3_segs, cs3_vias = res_cs3
print(f"  OK   CS3_D -> {msg_cs3}")

if "--apply" in sys.argv:
    EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
    WIN = sys.argv[sys.argv.index("--apply") + 1]
    PCB = "86cbf146df172191"
    def rcli(args):
        r = subprocess.run([EXE] + args + ["--window", WIN, "--doc", PCB], capture_output=True, text=True, encoding="utf-8", errors="replace")
        if r.returncode != 0:
            raise RuntimeError(f"{' '.join(args)}\n{r.stdout}\n{r.stderr}")
    dl = [x["primitiveId"] for x in del_cs3d_lines]
    dv = [x["primitiveId"] for x in del_cs3d_vias]
    if dl: rcli(["pcb", "track-delete", "--ids", ",".join(dl)])
    if dv: rcli(["pcb", "via-delete", "--ids", ",".join(dv)])
    for vx, vy in new_gnd_vias:
        rcli(["pcb", "via", "--net", "GND", "--x", str(round(vx, 2)), "--y", str(round(vy, 2)), "--hole", "12", "--diameter", "24"])
    for l, x1, y1, x2, y2 in new_gnd_tracks:
        rcli(["pcb", "track", "--net", "GND", "--layer", str(1 if l == 0 else 2), "--width", "6",
              "--x1", str(round(x1, 2)), "--y1", str(round(y1, 2)), "--x2", str(round(x2, 2)), "--y2", str(round(y2, 2))])
    for vx, vy in cs3_vias:
        rcli(["pcb", "via", "--net", "CS3_D", "--x", str(round(vx, 2)), "--y", str(round(vy, 2)), "--hole", "12", "--diameter", "24"])
    for l, x1, y1, x2, y2 in cs3_segs:
        rcli(["pcb", "track", "--net", "CS3_D", "--layer", str(1 if l == 0 else 2), "--width", "6",
              "--x1", str(round(x1, 2)), "--y1", str(round(y1, 2)), "--x2", str(round(x2, 2)), "--y2", str(round(y2, 2))])
    rcli(["pcb", "pour-rebuild"])
    rcli(["pcb", "save"])
    rcli(["doc", "reload"])
    print("Applied 13/13 GND links + CS3_D reroute + rebuilt pours!")
