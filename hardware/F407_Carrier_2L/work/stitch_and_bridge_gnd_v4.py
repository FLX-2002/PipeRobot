import heapq
import importlib.util
import json
import math
import subprocess
import sys

spec = importlib.util.spec_from_file_location("mr", r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\maze_route_21.py")
mr = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mr)

spec2 = importlib.util.spec_from_file_location("s4", r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\solve_all_v4.py")
s4 = importlib.util.module_from_spec(spec2)
spec2.loader.exec_module(s4)

EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
PCB = "86cbf146df172191"
WORK = r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work"


def get_win():
    if len(sys.argv) > 1:
        return sys.argv[1]
    r = subprocess.run([EXE, "health"], capture_output=True, text=True, encoding="utf-8", errors="replace")
    return json.loads(r.stdout)["found"]["raw"]["windows"][0]["windowId"]


WIN = get_win()


def rcli(args, check=True):
    r = subprocess.run([EXE] + args + ["--window", WIN, "--doc", PCB], capture_output=True, text=True, encoding="utf-8", errors="replace")
    if check and r.returncode != 0:
        raise RuntimeError(f"{' '.join(args)}\n{r.stdout}\n{r.stderr}")
    return r.stdout


def fast_astar_gnd(t_g, v_g, p1, p2, max_iters=1500000):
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
        return None, "no start/goal"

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
            nd = du + 40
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


def main():
    rcli(["doc", "switch", PCB])

    # 1. Create Top & Bottom GND pours if missing
    pours = json.loads(rcli(["pcb", "pour-list"])).get("result", {}).get("pours", [])
    pts = "[[15,15],[3915,15],[3915,3915],[15,3915]]"
    if not any(p.get("layer") == 1 for p in pours):
        print("Adding Top GND pour (15 mil inset)...", flush=True)
        rcli(["pcb", "pour", "--points", pts, "--net", "GND", "--layer", "1", "--name", "GND_TOP", "--fill", "solid"])
    if not any(p.get("layer") == 2 for p in pours):
        print("Adding Bottom GND pour (15 mil inset)...", flush=True)
        rcli(["pcb", "pour", "--points", pts, "--net", "GND", "--layer", "2", "--name", "GND_BOT", "--fill", "solid"])

    rcli(["pcb", "pour-rebuild"])
    rcli(["pcb", "save"])
    rcli(["pcb", "dump", "--include-copper", "--out", rf"{WORK}\pcb_v4_poured.json"])
    d = json.load(open(rf"{WORK}\pcb_v4_poured.json", encoding="utf-8"))

    # 2. Place open-board 12/24 mil GND stitching vias on a 350 mil lattice
    _, v_grid = s4.build_base_for_expand(d, skip_nets=set(), texp=11.5)
    for comp in d["components"]:
        for p in comp["pads"]:
            ly = p.get("layer", 12)
            exp = 28.0 if ly == 12 else 22.0
            for l in (0, 1):
                mr.paint_pad(v_grid[l], p, exp)
    for ln in d["copper"]["lines"]:
        l = 0 if ln["layer"] == 1 else 1
        mr.paint_seg(v_grid[l], ln["startX"], ln["startY"], ln["endX"], ln["endY"], ln["lineWidth"] / 2.0 + 22.0)
    for v in d["copper"]["vias"]:
        for l in (0, 1):
            mr.paint_circle(v_grid[l], v["x"], v["y"], v["diameter"] / 2.0 + 28.0)

    v_spots = []
    for gx in range(250, 3760, 350):
        for gy in range(250, 3760, 350):
            ix, iy = round(gx / mr.STEP), round(gy / mr.STEP)
            if 10 <= ix < mr.NX - 10 and 10 <= iy < mr.NY - 10:
                if not v_grid[0][ix * mr.NY + iy] and not v_grid[1][ix * mr.NY + iy]:
                    v_spots.append((gx, gy))
                    for l in (0, 1):
                        mr.paint_circle(v_grid[l], gx, gy, 40.0)

    print(f"Placing {len(v_spots)} open-board GND stitching vias (12/24 mil)...", flush=True)
    for vx, vy in v_spots:
        rcli(["pcb", "via", "--net", "GND", "--x", str(vx), "--y", str(vy), "--hole", "12", "--diameter", "24"])

    rcli(["pcb", "pour-rebuild"])
    rcli(["pcb", "save"])
    drc = json.loads(rcli(["pcb", "drc"], check=False))["result"]
    print(f"After lattice stitching: DRC passed={drc['passed']}, groups={[g['name'] for g in drc['violations']]}")

    # 3. Bridge any remaining disconnected GND pads
    for round_idx in (1, 2):
        if drc["passed"]:
            break
        disconn = []
        for grp in drc["violations"]:
            if grp["name"] != "Connection Error":
                print("NON-CONN GROUP:", grp["name"], grp.get("count"))
                continue
            for sub in grp.get("list", []):
                for it in sub.get("list", []):
                    suf = it.get("obj1", {}).get("suffix", "")
                    if ":" in suf:
                        disconn.append((suf.split(":", 1)[1].strip(), it.get("pos")))
        if not disconn:
            break
        print(f"Round {round_idx}: bridging {len(disconn)} remaining GND pads: {[x[0] for x in disconn]}", flush=True)
        rcli(["pcb", "dump", "--include-copper", "--out", rf"{WORK}\pcb_v4_poured2.json"])
        d2 = json.load(open(rf"{WORK}\pcb_v4_poured2.json", encoding="utf-8"))

        all_gnd_pads = []
        for c in d2["components"]:
            for p in c["pads"]:
                if p.get("net") == "GND":
                    all_gnd_pads.append((f"{c['designator']}_{p.get('padNumber', p.get('number'))}", c["designator"], str(p.get("padNumber", p.get('number'))), p))

        disconn_keys = {x[0] for x in disconn}
        anchors = [item for item in all_gnd_pads if item[0] not in disconn_keys]
        targets = [item for item in all_gnd_pads if item[0] in disconn_keys]

        t_grid, v_grid = s4.build_base_for_expand(d2, skip_nets={"GND"}, texp=11.5)
        for v in d2["copper"]["vias"]:
            if v.get("net") == "GND":
                for l in (0, 1):
                    mr.paint_circle(v_grid[l], v["x"], v["y"], v["diameter"] / 2.0 + 20.0)

        for name, ref, num, p in targets:
            cands = sorted(anchors, key=lambda a: math.hypot(a[3]["x"] - p["x"], a[3]["y"] - p["y"]))[:6]
            solved = False
            for aname, aref, anum, ap in cands:
                res, msg = fast_astar_gnd(t_grid, v_grid, p, ap)
                if res is None:
                    res, msg = fast_astar_gnd(t_grid, v_grid, ap, p)
                if res is not None:
                    segs, vias = res
                    print(f"  GND BRIDGE {name} -> {aname}: {msg}", flush=True)
                    for vx, vy in vias:
                        rcli(["pcb", "via", "--net", "GND", "--x", str(round(vx, 2)), "--y", str(round(vy, 2)), "--hole", "12", "--diameter", "24"])
                        for l in (0, 1):
                            mr.paint_circle(v_grid[l], vx, vy, 30.0)
                    for l, x1, y1, x2, y2 in segs:
                        rcli(["pcb", "track", "--net", "GND", "--layer", str(1 if l == 0 else 2), "--width", "10",
                              "--x1", str(round(x1, 2)), "--y1", str(round(y1, 2)), "--x2", str(round(x2, 2)), "--y2", str(round(y2, 2))])
                        mr.paint_seg(t_grid[l], x1, y1, x2, y2, 11.5)
                    anchors.append((name, ref, num, p))
                    solved = True
                    break
            if not solved:
                print(f"  FAIL GND BRIDGE {name}!")

        rcli(["pcb", "pour-rebuild"])
        rcli(["pcb", "save"])
        drc = json.loads(rcli(["pcb", "drc"], check=False))["result"]
        print(f"After bridge round {round_idx}: DRC passed={drc['passed']}, groups={[(g['name'], g.get('count')) for g in drc['violations']]}")

    rcli(["pcb", "dump", "--include-copper", "--out", rf"{WORK}\pcb_v4_poured_final.json"])
    if not drc["passed"]:
        for grp in drc["violations"]:
            print("REMAINING DRC:", grp["name"], grp.get("count"))
            for sub in grp.get("list", [])[:5]:
                for it in sub.get("list", [])[:5]:
                    print(" ", it.get("errorObjType"), it.get("obj1", {}).get("suffix"), "vs", it.get("obj2", {}).get("suffix"), it.get("pos"))
        sys.exit(2)


if __name__ == "__main__":
    main()
