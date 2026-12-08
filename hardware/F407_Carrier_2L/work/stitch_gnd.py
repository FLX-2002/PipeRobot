import collections
import importlib.util
import json
import math
import subprocess
import sys

spec = importlib.util.spec_from_file_location("mr", r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\maze_route_21.py")
mr = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mr)

d = json.load(open(r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\pcb_poured.json", encoding="utf-8"))

DISCONNECTED_PADS = [
    ("U_CAN", "2"), ("C_CAN", "2"), ("C_COMP", "2"), ("U_BUCK", "7"), ("C_HF", "2"),
    ("U_ENC", "15"), ("U_ENC", "12"), ("C_CS2_D", "2"), ("C_CS1_D", "2"), ("C_CS3_D", "2"),
    ("U_CAN", "8"), ("C_5V_MCU", "2"), ("C_BUCK_OUT1", "2"), ("R_VS2", "2"), ("J_DRV_D", "1"),
    ("U_ENC", "8"), ("J_HALL_A", "2"), ("C_ENC", "2"), ("J_DRV_A", "1"), ("J_UART", "4"),
    ("J_ENC_D", "3"), ("J_HALL_C", "2"), ("C_VS", "2"), ("J_CAN", "4"),
]
disc_set = set(DISCONNECTED_PADS)

by_ref = {c["designator"]: c for c in d["components"]}
def get_pad(ref, num):
    for p in by_ref[ref]["pads"]:
        if str(p["padNumber"]) == str(num):
            return p
    raise KeyError((ref, num))

# Build grids blocking ALL non-GND copper/pads!
t_grid, v_grid = mr.build_base_grids(d, {"GND"})

# Separate v_grid without SMD GND-pad keepout for last-resort via-in-pad fallback (like C_ENC.2 enclosed pocket)
for comp in d["components"]:
    for p in comp["pads"]:
        if p.get("layer", 12) == 12:
            for l in (0, 1):
                mr.paint_pad(v_grid[l], p, 24.0)

for v in d["copper"]["vias"]:
    if v.get("net") == "GND":
        for l in (0, 1):
            mr.paint_circle(v_grid[l], v["x"], v["y"], v["diameter"] / 2.0 + 18.0)

v_grid_no_smd_keepout = [bytearray(v_grid[0]), bytearray(v_grid[1])]
for comp in d["components"]:
    for p in comp["pads"]:
        if p.get("layer", 12) != 12 and p.get("net") == "GND":
            l = 0 if p["layer"] == 1 else 1
            mr.paint_pad(v_grid[l], p, 14.0)

def is_open_pour(l, gx, gy):
    if gx < 8 or gx >= mr.NX - 8 or gy < 8 or gy >= mr.NY - 8:
        return False
    for dx in range(-4, 5):
        for dy in range(-4, 5):
            if t_grid[l][(gx + dx) * mr.NY + (gy + dy)]:
                return False
    return True

# Anchor cells = ONLY already-connected GND pads/vias + newly placed open-board lattice vias!
anchor_cells = set()
for comp in d["components"]:
    ref = comp["designator"]
    for p in comp["pads"]:
        if p.get("net") == "GND" and (ref, str(p["padNumber"])) not in disc_set:
            gx, gy = round(p["x"] / mr.STEP), round(p["y"] / mr.STEP)
            ly = p.get("layer", 12)
            for l in ((0, 1) if ly == 12 else ([0] if ly == 1 else [1])):
                anchor_cells.add((l, gx, gy))
for v in d["copper"]["vias"]:
    if v.get("net") == "GND":
        gx, gy = round(v["x"] / mr.STEP), round(v["y"] / mr.STEP)
        anchor_cells.add((0, gx, gy))
        anchor_cells.add((1, gx, gy))

stitch_vias = []
for x in range(150, 3850, 350):
    for y in range(150, 3850, 350):
        gx, gy = round(x / mr.STEP), round(y / mr.STEP)
        if not v_grid[0][gx * mr.NY + gy] and not v_grid[1][gx * mr.NY + gy]:
            if is_open_pour(0, gx, gy) and is_open_pour(1, gx, gy):
                stitch_vias.append((gx * mr.STEP, gy * mr.STEP))
                for l in (0, 1):
                    mr.paint_circle(v_grid[l], gx * mr.STEP, gy * mr.STEP, 12.0 + 18.0)
                    mr.paint_circle(v_grid_no_smd_keepout[l], gx * mr.STEP, gy * mr.STEP, 12.0 + 18.0)
                    mr.paint_circle(t_grid[l], gx * mr.STEP, gy * mr.STEP, 12.0 + mr.T_EXPAND)
                anchor_cells.add((0, gx, gy))
                anchor_cells.add((1, gx, gy))

print(f"Planned {len(stitch_vias)} lattice GND stitching vias")

new_tracks = []
new_vias = []
DIRS = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)]

def connect_gnd_pad(ref, num):
    p = get_pad(ref, num)
    ly = p.get("layer", 12)
    layers = (0, 1) if ly == 12 else ((0,) if ly == 1 else (1,))
    sx0, sy0 = round(p["x"] / mr.STEP), round(p["y"] / mr.STEP)

    def run_bfs(vg_use):
        q = collections.deque()
        parent = {}
        for l in layers:
            for dx, dy in [(0,0),(1,0),(-1,0),(0,1),(0,-1),(1,1),(-1,1),(1,-1),(-1,-1)]:
                nx, ny = sx0 + dx, sy0 + dy
                if 0 <= nx < mr.NX and 0 <= ny < mr.NY and not t_grid[l][nx * mr.NY + ny]:
                    st = (l, nx, ny)
                    if st not in parent:
                        parent[st] = None
                        q.append(st)
                        break
        iters = 0
        while q and iters < 80000:
            u = q.popleft()
            iters += 1
            l, x, y = u
            if u in anchor_cells:
                return u, False, parent, iters
            # Require at least 4 cells displacement for open Bottom pour so a pad never stays in its own tiny island
            if l == 1 and (abs(x - sx0) + abs(y - sy0) >= 6) and is_open_pour(1, x, y):
                return u, False, parent, iters
            idx = x * mr.NY + y
            if l == 0 and not vg_use[0][idx] and not vg_use[1][idx] and is_open_pour(1, x, y):
                return u, True, parent, iters

            tg = t_grid[l]
            for dx, dy in DIRS:
                nx, ny = x + dx, y + dy
                if nx < 0 or nx >= mr.NX or ny < 0 or ny >= mr.NY:
                    continue
                if tg[nx * mr.NY + ny]:
                    continue
                if dx != 0 and dy != 0:
                    if tg[(x + dx) * mr.NY + y] or tg[x * mr.NY + (y + dy)]:
                        continue
                st = (l, nx, ny)
                if st not in parent:
                    parent[st] = u
                    q.append(st)
            if not vg_use[0][idx] and not vg_use[1][idx]:
                st = (1 - l, x, y)
                if st not in parent:
                    parent[st] = u
                    q.append(st)
        return None, False, parent, iters

    reached, via_here, parent, iters = run_bfs(v_grid)
    if reached is None:
        reached, via_here, parent, iters = run_bfs(v_grid_no_smd_keepout)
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
    if via_here:
        vias.append((lx, ly))

    for l, x1, y1, x2, y2 in segs:
        new_tracks.append((l, x1, y1, x2, y2))
        mr.paint_seg(t_grid[l], x1, y1, x2, y2, 4.0 + mr.T_EXPAND)
        mr.paint_seg(v_grid[l], x1, y1, x2, y2, 4.0 + mr.V_EXPAND)
        mr.paint_seg(v_grid_no_smd_keepout[l], x1, y1, x2, y2, 4.0 + mr.V_EXPAND)
    for vx, vy in vias:
        new_vias.append((vx, vy))
        for l in (0, 1):
            mr.paint_circle(v_grid[l], vx, vy, 12.0 + 18.0)
            mr.paint_circle(v_grid_no_smd_keepout[l], vx, vy, 12.0 + 18.0)
            mr.paint_circle(t_grid[l], vx, vy, 12.0 + mr.T_EXPAND)
        anchor_cells.add((0, round(vx / mr.STEP), round(vy / mr.STEP)))
        anchor_cells.add((1, round(vx / mr.STEP), round(vy / mr.STEP)))
    for l, x, y in path:
        anchor_cells.add((l, x, y))
    print(f"  OK   {ref}.{num} -> {len(segs)} seg(s), {len(vias)} via(s), via_here={via_here}")
    return True

ok_cnt = sum(1 for ref, num in DISCONNECTED_PADS if connect_gnd_pad(ref, num))
print(f"GND pad bridges: {ok_cnt}/{len(DISCONNECTED_PADS)}, tracks={len(new_tracks)}, vias={len(new_vias)}+{len(stitch_vias)}")

if ok_cnt == len(DISCONNECTED_PADS) and "--apply" in sys.argv:
    EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
    WIN = sys.argv[sys.argv.index("--apply") + 1]
    PCB = "86cbf146df172191"
    def rcli(args):
        r = subprocess.run([EXE] + args + ["--window", WIN, "--doc", PCB], capture_output=True, text=True, encoding="utf-8", errors="replace")
        if r.returncode != 0:
            raise RuntimeError(f"{' '.join(args)}\n{r.stdout}\n{r.stderr}")
    for vx, vy in stitch_vias + new_vias:
        rcli(["pcb", "via", "--net", "GND", "--x", str(round(vx, 2)), "--y", str(round(vy, 2)), "--hole", "12", "--diameter", "24"])
    for l, x1, y1, x2, y2 in new_tracks:
        rcli(["pcb", "track", "--net", "GND", "--layer", str(1 if l == 0 else 2), "--width", "8",
              "--x1", str(round(x1, 2)), "--y1", str(round(y1, 2)), "--x2", str(round(x2, 2)), "--y2", str(round(y2, 2))])
    rcli(["pcb", "pour-rebuild"])
    rcli(["pcb", "save"])
    rcli(["doc", "reload"])
    print("Applied GND stitching + bridges and rebuilt pours!")
