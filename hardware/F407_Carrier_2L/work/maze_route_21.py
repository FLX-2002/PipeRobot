import heapq
import json
import math
import subprocess
import sys
import time

STEP = 5.0  # mil per grid cell
NX = 787    # 0..3930 mil
NY = 787
TRACE_W = 6.0
VIA_HOLE = 12.0
VIA_DIA = 24.0
CLR = 7.5   # > 6.0 mil safe spacing including diagonal grid rounding

MARGIN_EDGE = 20.0
T_EXPAND = TRACE_W / 2.0 + CLR       # 9.3 mil around other copper for trace center
V_EXPAND = VIA_DIA / 2.0 + CLR       # 16.3 mil around other copper for via center

TARGETS = [
    ("EN_A",     ("H_B1", "21"), ("J_DRV_A", "3")),
    ("EN_B",     ("H_B2", "20"), ("J_DRV_B", "3")),
    ("EN_C",     ("H_B1", "23"), ("J_DRV_C", "3")),
    ("PWM_U_A",  ("H_A2", "14"), ("J_DRV_A", "9")),
    ("PWM_V_A",  ("H_A2", "13"), ("J_DRV_A", "7")),
    ("PWM_W_A",  ("H_A2", "12"), ("J_DRV_A", "5")),
    ("PWM_W_B",  ("H_B2", "7"),  ("J_DRV_B", "5")),
    ("PWM_W_C",  ("H_A1", "11"), ("J_DRV_C", "5")),
    ("PWM_V_D",  ("H_B1", "18"), ("J_DRV_D", "7")),
    ("PWM_W_D",  ("H_A1", "22"), ("J_DRV_D", "5")),
    ("CS1_A",    ("H_A2", "28"), ("R_CS1_A", "2")),
    ("CS2_A",    ("H_A1", "28"), ("R_CS2_A", "2")),
    ("CS3_A",    ("H_A2", "29"), ("R_CS3_A", "2")),
    ("CS1_B",    ("H_A1", "25"), ("R_CS1_B", "2")),
    ("CS2_B",    ("H_A2", "25"), ("R_CS2_B", "2")),
    ("CS3_B",    ("H_A1", "24"), ("R_CS3_B", "2")),
    ("CS1_C",    ("H_A2", "21"), ("R_CS1_C", "2")),
    ("CS2_C",    ("H_A1", "20"), ("R_CS2_C", "2")),
    ("CS3_C",    ("H_A2", "20"), ("R_CS3_C", "2")),
    ("CS2_D",    ("H_B2", "28"), ("R_CS2_D", "2")),
    ("CS3_D",    ("H_B1", "29"), ("R_CS3_D", "2")),
]


def paint_seg(grid_l, x1, y1, x2, y2, rad):
    minx = max(0, int((min(x1, x2) - rad) // STEP))
    maxx = min(NX - 1, int((max(x1, x2) + rad) // STEP) + 1)
    miny = max(0, int((min(y1, y2) - rad) // STEP))
    maxy = min(NY - 1, int((max(y1, y2) + rad) // STEP) + 1)
    dx, dy = x2 - x1, y2 - y1
    l2 = dx * dx + dy * dy
    r2 = rad * rad
    for gx in range(minx, maxx + 1):
        px = gx * STEP
        for gy in range(miny, maxy + 1):
            py = gy * STEP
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
                grid_l[gx * NY + gy] = 1


def paint_circle(grid_l, cx, cy, rad):
    minx = max(0, int((cx - rad) // STEP))
    maxx = min(NX - 1, int((cx + rad) // STEP) + 1)
    miny = max(0, int((cy - rad) // STEP))
    maxy = min(NY - 1, int((cy + rad) // STEP) + 1)
    r2 = rad * rad
    for gx in range(minx, maxx + 1):
        dx = gx * STEP - cx
        dx2 = dx * dx
        base = gx * NY
        for gy in range(miny, maxy + 1):
            dy = gy * STEP - cy
            if dx2 + dy * dy <= r2:
                grid_l[base + gy] = 1


def paint_pad(grid_l, p, expand):
    px, py = p["x"], p["y"]
    w, h = p["width"], p["height"]
    raw_rot = float(p.get("rotation", 0.0) or 0.0)
    # EasyEDA pcb dump width/height already include 90-degree orientation
    rot = 0.0 if abs(raw_rot % 90.0) < 1e-3 else math.radians(raw_rot)
    # Bounding circle conservative vs oriented box: use exact oriented box + rounded corner expand
    c, s = math.cos(rot), math.sin(rot)
    hw, hh = w / 2.0, h / 2.0
    # AABB of rotated box + expand
    aw = abs(hw * c) + abs(hh * s) + expand
    ah = abs(hw * s) + abs(hh * c) + expand
    minx = max(0, int((px - aw) // STEP))
    maxx = min(NX - 1, int((px + aw) // STEP) + 1)
    miny = max(0, int((py - ah) // STEP))
    maxy = min(NY - 1, int((py + ah) // STEP) + 1)
    e2 = expand * expand
    for gx in range(minx, maxx + 1):
        rx = gx * STEP - px
        base = gx * NY
        for gy in range(miny, maxy + 1):
            ry = gy * STEP - py
            # Transform to pad local frame
            lx = rx * c + ry * s
            ly = -rx * s + ry * c
            dx = max(0.0, abs(lx) - hw)
            dy = max(0.0, abs(ly) - hh)
            if dx * dx + dy * dy <= e2:
                grid_l[base + gy] = 1


def build_base_grids(data, skip_nets):
    # Separate trace-blocked and via-blocked grids per layer (0=Top/layer1, 1=Bot/layer2)
    t_grid = [bytearray(NX * NY), bytearray(NX * NY)]
    v_grid = [bytearray(NX * NY), bytearray(NX * NY)]

    # Board boundary margin
    b_min = int(MARGIN_EDGE // STEP)
    b_max = int((3930.0 - MARGIN_EDGE) // STEP)
    for lyr in (0, 1):
        tg, vg = t_grid[lyr], v_grid[lyr]
        for gx in range(NX):
            base = gx * NY
            for gy in range(NY):
                if gx < b_min or gx > b_max or gy < b_min or gy > b_max:
                    tg[base + gy] = 1
                    vg[base + gy] = 1

    # Pads
    for comp in data["components"]:
        for p in comp["pads"]:
            net = p.get("net", "")
            if net in skip_nets:
                continue
            ly = p.get("layer", 12)
            layers = (0, 1) if ly == 12 else ([0] if ly == 1 else [1])
            for l in layers:
                paint_pad(t_grid[l], p, T_EXPAND)
                paint_pad(v_grid[l], p, V_EXPAND)

    # Copper lines
    for ln in data["copper"]["lines"]:
        net = ln.get("net", "")
        if net in skip_nets:
            continue
        l = 0 if ln["layer"] == 1 else 1
        w = ln["lineWidth"]
        paint_seg(t_grid[l], ln["startX"], ln["startY"], ln["endX"], ln["endY"], w / 2.0 + T_EXPAND)
        paint_seg(v_grid[l], ln["startX"], ln["startY"], ln["endX"], ln["endY"], w / 2.0 + V_EXPAND)

    # Copper vias
    for v in data["copper"]["vias"]:
        net = v.get("net", "")
        if net in skip_nets:
            continue
        r = v["diameter"] / 2.0
        for l in (0, 1):
            paint_circle(t_grid[l], v["x"], v["y"], r + T_EXPAND)
            paint_circle(v_grid[l], v["x"], v["y"], r + V_EXPAND)

    return t_grid, v_grid


def add_net_obstacles(t_grid, v_grid, pads, segs, vias):
    for p in pads:
        ly = p.get("layer", 12)
        layers = (0, 1) if ly == 12 else ([0] if ly == 1 else [1])
        for l in layers:
            paint_pad(t_grid[l], p, T_EXPAND)
            paint_pad(v_grid[l], p, V_EXPAND)
    for l, x1, y1, x2, y2 in segs:
        paint_seg(t_grid[l], x1, y1, x2, y2, TRACE_W / 2.0 + T_EXPAND)
        paint_seg(v_grid[l], x1, y1, x2, y2, TRACE_W / 2.0 + V_EXPAND)
    for vx, vy in vias:
        r = VIA_DIA / 2.0
        for l in (0, 1):
            paint_circle(t_grid[l], vx, vy, r + T_EXPAND)
            paint_circle(v_grid[l], vx, vy, r + V_EXPAND)


def astar_route(t_grid, v_grid, p1, p2):
    # Find valid start/goal nodes near pad centers (within 10 mil, matching pad layers)
    def pad_layers(p):
        ly = p.get("layer", 12)
        return (0, 1) if ly == 12 else ((0,) if ly == 1 else (1,))

    sx0, sy0 = round(p1["x"] / STEP), round(p1["y"] / STEP)
    gx0, gy0 = round(p2["x"] / STEP), round(p2["y"] / STEP)

    # Ensure start & goal cells on pad layers are unblocked (because own pads are cleared)
    starts = []
    for l in pad_layers(p1):
        for dx in (0, 1, -1):
            for dy in (0, 1, -1):
                nx, ny = sx0 + dx, sy0 + dy
                if 0 <= nx < NX and 0 <= ny < NY and not t_grid[l][nx * NY + ny]:
                    starts.append((l, nx, ny))
                    break
            else:
                continue
            break

    goals = set()
    for l in pad_layers(p2):
        for dx in (0, 1, -1):
            for dy in (0, 1, -1):
                nx, ny = gx0 + dx, gy0 + dy
                if 0 <= nx < NX and 0 <= ny < NY and not t_grid[l][nx * NY + ny]:
                    goals.add((l, nx, ny))
    if not starts or not goals:
        return None, f"no free start/goal ({len(starts)}, {len(goals)})"

    # 8-neighbor moves (cost: orthogonal=10, diag=14, wrong-layer penalty +1, via=80)
    DIRS = [(1, 0, 10), (-1, 0, 10), (0, 1, 10), (0, -1, 10), (1, 1, 14), (1, -1, 14), (-1, 1, 14), (-1, -1, 14)]
    TOTAL = 2 * NX * NY
    dist = [10**9] * TOTAL
    parent = [-1] * TOTAL
    pq = []

    def enc(l, x, y):
        return (l * NX + x) * NY + y

    for l, sx, sy in starts:
        id0 = enc(l, sx, sy)
        dist[id0] = 0
        h = int((abs(sx - gx0) + abs(sy - gy0)) * 10)
        heapq.heappush(pq, (h, 0, id0))

    tg0, tg1 = t_grid[0], t_grid[1]
    vg0, vg1 = v_grid[0], v_grid[1]
    reached = -1
    iters = 0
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
        if iters > 4000000:
            break
        tg = tg0 if l == 0 else tg1
        # Layer preference: layer 0 prefers horizontal, layer 1 prefers vertical
        for dx, dy, step_cost in DIRS:
            nx, ny = x + dx, y + dy
            if nx < 0 or nx >= NX or ny < 0 or ny >= NY:
                continue
            idx_xy = nx * NY + ny
            if tg[idx_xy]:
                continue
            # Also block diagonal corner pinch if either adjacent orthogonal cell is blocked
            if dx != 0 and dy != 0:
                if tg[(x + dx) * NY + y] or tg[x * NY + (y + dy)]:
                    continue
            bias = 0
            if l == 0 and dx == 0:
                bias = 2
            elif l == 1 and dy == 0:
                bias = 2
            nd = d + step_cost + bias
            v = (l * NX + nx) * NY + ny
            if nd < dist[v]:
                dist[v] = nd
                parent[v] = u
                h = int((abs(nx - gx0) + abs(ny - gy0)) * 20)
                heapq.heappush(pq, (nd + h, nd, v))
        # Via transition
        idx_xy = x * NY + y
        if not vg0[idx_xy] and not vg1[idx_xy]:
            nl = 1 - l
            v = (nl * NX + x) * NY + y
            nd = d + 40
            if nd < dist[v]:
                dist[v] = nd
                parent[v] = u
                h = int((abs(x - gx0) + abs(y - gy0)) * 20)
                heapq.heappush(pq, (nd + h, nd, v))

    if reached == -1:
        return None, f"search exhausted after {iters} iters"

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

    # Compress collinear segments & record vias
    segs = []
    vias = []
    # Optional tiny stub from exact p1 to path[0] if > 0.1 mil
    sx_real, sy_real = path[0][1] * STEP, path[0][2] * STEP
    if math.hypot(sx_real - p1["x"], sy_real - p1["y"]) > 0.1:
        segs.append((path[0][0], p1["x"], p1["y"], sx_real, sy_real))

    run_start = path[0]
    prev_dir = None
    for k in range(1, len(path)):
        l0, x0, y0 = path[k - 1]
        l1, x1, y1 = path[k]
        if l1 != l0:
            if (x0, y0) != (run_start[1], run_start[2]):
                segs.append((l0, run_start[1] * STEP, run_start[2] * STEP, x0 * STEP, y0 * STEP))
            vias.append((x1 * STEP, y1 * STEP))
            run_start = (l1, x1, y1)
            prev_dir = None
        else:
            d_dir = (x1 - x0, y1 - y0)
            if prev_dir is not None and d_dir != prev_dir:
                segs.append((l0, run_start[1] * STEP, run_start[2] * STEP, x0 * STEP, y0 * STEP))
                run_start = (l0, x0, y0)
            prev_dir = d_dir
    lx, ly = path[-1][1] * STEP, path[-1][2] * STEP
    if (path[-1][1], path[-1][2]) != (run_start[1], run_start[2]):
        segs.append((path[-1][0], run_start[1] * STEP, run_start[2] * STEP, lx, ly))
    if math.hypot(p2["x"] - lx, p2["y"] - ly) > 0.1:
        segs.append((path[-1][0], lx, ly, p2["x"], p2["y"]))

    return (segs, vias), f"ok ({len(segs)} segs, {len(vias)} vias, {iters} iters)"


def main():
    dry = "--apply" not in sys.argv
    win = sys.argv[1] if len(sys.argv) > 1 and not sys.argv[1].startswith("--") else ""
    t0 = time.time()
    d = json.load(open(r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\pcb_after_short.json", encoding="utf-8"))
    by_ref = {c["designator"]: c for c in d["components"]}

    def get_pad(ref, num):
        for p in by_ref[ref]["pads"]:
            if str(p["padNumber"]) == str(num):
                return p
        raise KeyError((ref, num))

    target_nets = {t[0] for t in TARGETS}
    print(f"Building base 5-mil obstacle grids (excluding {len(target_nets)} target nets temporarily)...", flush=True)
    t_grid, v_grid = build_base_grids(d, target_nets)

    # Collect all pads of target_nets; temporarily add ALL target pads EXCEPT current net!
    # Wait: building once and removing/re-adding is tricky on bytearray; instead build base WITHOUT target_nets,
    # and wait — target nets only have ~42 pads! We can clone bytearray in 0.5 ms and paint the other 40 pads!
    all_target_pads = []
    for net, a, b in TARGETS:
        all_target_pads.append((net, get_pad(*a)))
        all_target_pads.append((net, get_pad(*b)))
    # Also include C_CS* pad and any existing copper on target_nets (like R_CS<->C_CS)!
    for comp in d["components"]:
        for p in comp["pads"]:
            n = p.get("net", "")
            if n in target_nets:
                all_target_pads.append((n, p))
    target_existing_lines = [ln for ln in d["copper"]["lines"] if ln.get("net", "") in target_nets]
    target_existing_vias = [v for v in d["copper"]["vias"] if v.get("net", "") in target_nets]

    print(f"Grid built in {time.time()-t0:.2f}s. Solving {len(TARGETS)} nets...", flush=True)

    routed_plan = []
    failures = []
    # Persistent grids accumulate newly routed nets; we clone + paint other target nets per solve
    for net, a, b in TARGETS:
        p1, p2 = get_pad(*a), get_pad(*b)
        tg = [bytearray(t_grid[0]), bytearray(t_grid[1])]
        vg = [bytearray(v_grid[0]), bytearray(v_grid[1])]
        for onet, op in all_target_pads:
            if onet == net:
                continue
            ly = op.get("layer", 12)
            for l in ((0, 1) if ly == 12 else ([0] if ly == 1 else [1])):
                paint_pad(tg[l], op, T_EXPAND)
                paint_pad(vg[l], op, V_EXPAND)
        for ln in target_existing_lines:
            if ln.get("net") == net:
                continue
            l = 0 if ln["layer"] == 1 else 1
            paint_seg(tg[l], ln["startX"], ln["startY"], ln["endX"], ln["endY"], ln["lineWidth"] / 2.0 + T_EXPAND)
            paint_seg(vg[l], ln["startX"], ln["startY"], ln["endX"], ln["endY"], ln["lineWidth"] / 2.0 + V_EXPAND)
        for v in target_existing_vias:
            if v.get("net") == net:
                continue
            for l in (0, 1):
                paint_circle(tg[l], v["x"], v["y"], v["diameter"] / 2.0 + T_EXPAND)
                paint_circle(vg[l], v["x"], v["y"], v["diameter"] / 2.0 + V_EXPAND)

        res, msg = astar_route(tg, vg, p1, p2)
        if res is None:
            print(f"  FAIL {net}: {msg}", flush=True)
            failures.append((net, msg))
        else:
            segs, vias = res
            print(f"  OK   {net:10s}: {msg}", flush=True)
            routed_plan.append((net, segs, vias))
            # Permanently commit into t_grid / v_grid (except own endpoints stay tied to net)
            add_net_obstacles(t_grid, v_grid, [], segs, vias)

    print(f"Solved {len(routed_plan)}/{len(TARGETS)} in {time.time()-t0:.2f}s; failures={len(failures)}")
    if failures:
        sys.exit(1)

    with open(r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\maze_21_plan.json", "w", encoding="utf-8") as f:
        json.dump([{"net": n, "segs": s, "vias": v} for n, s, v in routed_plan], f, indent=2)

    if dry:
        print("Dry-run complete. Pass <WIN> --apply to commit to EasyEDA.")
        return

    EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
    PCB = "86cbf146df172191"
    def run_cli(args):
        cmd = [EXE] + args + ["--window", win, "--doc", PCB]
        r = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace")
        if r.returncode != 0:
            raise RuntimeError(f"{' '.join(cmd)}\n{r.stdout}\n{r.stderr}")

    tot_s = sum(len(s) for _, s, _ in routed_plan)
    tot_v = sum(len(v) for _, _, v in routed_plan)
    print(f"Committing {tot_s} tracks and {tot_v} vias to PCB1...", flush=True)
    for net, segs, vias in routed_plan:
        for vx, vy in vias:
            run_cli(["pcb", "via", "--net", net, "--x", str(round(vx, 2)), "--y", str(round(vy, 2)), "--hole", str(VIA_HOLE), "--diameter", str(VIA_DIA)])
        for l, x1, y1, x2, y2 in segs:
            run_cli(["pcb", "track", "--net", net, "--layer", str(1 if l == 0 else 2), "--width", str(TRACE_W),
                     "--x1", str(round(x1, 2)), "--y1", str(round(y1, 2)), "--x2", str(round(x2, 2)), "--y2", str(round(y2, 2))])
    run_cli(["pcb", "save"])
    run_cli(["doc", "reload"])
    print("Committed and reloaded PCB1!")


if __name__ == "__main__":
    main()
