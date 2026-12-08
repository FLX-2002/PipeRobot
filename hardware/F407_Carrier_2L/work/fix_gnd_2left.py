import heapq, importlib.util, json, math, subprocess, sys

spec = importlib.util.spec_from_file_location("mr", r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\maze_route_21.py")
mr = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mr)
mr.CLR = 6.5
mr.T_EXPAND = mr.TRACE_W / 2.0 + mr.CLR
mr.V_EXPAND = mr.VIA_DIA / 2.0 + mr.CLR

d = json.load(open(r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\pcb_poured8.json", encoding="utf-8"))
by_ref = {c["designator"]: c for c in d["components"]}
def get_pad(ref, num):
    for p in by_ref[ref]["pads"]:
        if str(p["padNumber"]) == str(num): return p
    raise KeyError((ref, num))

t_grid, v_grid = mr.build_base_grids(d, {"GND"})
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

# Guaranteed northern power-ground targets (main input & MCU/Buck ground)!
NORTH_TARGETS = [
    ("J_PWR_IN", "2"), ("J_PWR_IN", "3"), ("J_PWR_IN", "4"),
    ("U_BUCK", "7"), ("U_BUCK", "9"),
    ("H_A1", "1"), ("H_A1", "2"), ("H_A2", "1"), ("H_A2", "2"),
    ("C_5V_MCU", "2"), ("C_BUCK_OUT1", "2"), ("C_BUCK_OUT2", "2"),
]
target_map = {}
for ref, num in NORTH_TARGETS:
    p = get_pad(ref, num)
    ly = p.get("layer", 12)
    for l in ((0,1) if ly==12 else ([0] if ly==1 else [1])):
        target_map[(l, round(p["x"]/mr.STEP), round(p["y"]/mr.STEP))] = f"{ref}.{num}"

DIRS = [(1,0,10),(-1,0,10),(0,1,10),(0,-1,10),(1,1,14),(1,-1,14),(-1,1,14),(-1,-1,14)]

def route_cluster_north(cluster, label):
    dist, parent, pq, seed_pts = {}, {}, [], {}
    for ref, num in cluster:
        p = get_pad(ref, num)
        ly = p.get("layer", 12)
        layers = (0, 1) if ly == 12 else ((0,) if ly == 1 else (1,))
        sx0, sy0 = round(p["x"]/mr.STEP), round(p["y"]/mr.STEP)
        for l in layers:
            for dx, dy in [(0,0),(1,0),(-1,0),(0,1),(0,-1),(1,1),(-1,1),(1,-1),(-1,-1)]:
                nx, ny = sx0+dx, sy0+dy
                if 0<=nx<mr.NX and 0<=ny<mr.NY and not t_grid[l][nx*mr.NY+ny]:
                    st = (l, nx, ny)
                    if st not in dist:
                        dist[st] = 0; parent[st] = None; seed_pts[st] = p
                        # Slight northward guide (y -> 3700)
                        heapq.heappush(pq, (max(0, 740 - ny)*8, 0, st))
                    break
    reached, iters = None, 0
    while pq and iters < 2500000:
        f, dc, u = heapq.heappop(pq)
        if dc > dist.get(u, 10**9): continue
        iters += 1
        l, x, y = u
        if u in target_map: reached = u; break
        tg = t_grid[l]
        for dx, dy, sc in DIRS:
            nx, ny = x+dx, y+dy
            if nx<0 or nx>=mr.NX or ny<0 or ny>=mr.NY: continue
            if tg[nx*mr.NY+ny] and (l,nx,ny) not in target_map: continue
            if dx!=0 and dy!=0 and (tg[(x+dx)*mr.NY+y] or tg[x*mr.NY+(y+dy)]): continue
            nd = dc+sc; v = (l,nx,ny)
            if nd < dist.get(v, 10**9):
                dist[v] = nd; parent[v] = u
                heapq.heappush(pq, (nd + max(0, 740 - ny)*8, nd, v))
        ix = x*mr.NY+y
        if not v_grid[0][ix] and not v_grid[1][ix]:
            nl=1-l; v=(nl,x,y); nd=dc+35
            if nd < dist.get(v, 10**9):
                dist[v]=nd; parent[v]=u; heapq.heappush(pq, (nd + max(0, 740 - y)*8, nd, v))
    if reached is None:
        print(f"FAIL {label} after {iters} iters"); sys.exit(2)
    path, cur = [], reached
    while cur is not None: path.append(cur); cur = parent[cur]
    path.reverse()
    p1 = seed_pts[path[0]]
    segs, vias = [], []
    sxr, syr = path[0][1]*mr.STEP, path[0][2]*mr.STEP
    if math.hypot(sxr-p1["x"], syr-p1["y"]) > 0.1: segs.append((path[0][0], p1["x"], p1["y"], sxr, syr))
    rs, pd = path[0], None
    for k in range(1, len(path)):
        l0,x0,y0=path[k-1]; l1,x1,y1=path[k]
        if l1!=l0:
            if (x0,y0)!=(rs[1],rs[2]): segs.append((l0,rs[1]*mr.STEP,rs[2]*mr.STEP,x0*mr.STEP,y0*mr.STEP))
            vias.append((x1*mr.STEP,y1*mr.STEP)); rs,pd=(l1,x1,y1),None
        else:
            dd=(x1-x0,y1-y0)
            if pd is not None and dd!=pd: segs.append((l0,rs[1]*mr.STEP,rs[2]*mr.STEP,x0*mr.STEP,y0*mr.STEP)); rs=(l0,x0,y0)
            pd=dd
    lx,ly = path[-1][1]*mr.STEP, path[-1][2]*mr.STEP
    if (path[-1][1],path[-1][2])!=(rs[1],rs[2]): segs.append((path[-1][0],rs[1]*mr.STEP,rs[2]*mr.STEP,lx,ly))
    for l,x1,y1,x2,y2 in segs:
        mr.paint_seg(t_grid[l], x1, y1, x2, y2, mr.T_EXPAND)
        mr.paint_seg(v_grid[l], x1, y1, x2, y2, mr.V_EXPAND)
    for vx, vy in vias:
        for l in (0,1):
            mr.paint_circle(v_grid[l], vx, vy, 12.0+18.0); mr.paint_circle(t_grid[l], vx, vy, 12.0+mr.T_EXPAND)
    print(f"OK   {label} (from {p1['x']},{p1['y']}) -> {target_map[reached]} ({len(segs)} segs, {len(vias)} vias, {iters} iters)")
    return segs, vias

s1, v1 = route_cluster_north([("R_VS2","2"),("C_VS","2"),("J_CAN","4"),("J_HALL_C","2")], "R_VS2_cluster")
s2, v2 = route_cluster_north([("J_DRV_D","1"),("C_CS1_D","2"),("C_DRV_D","2")], "J_DRV_D_cluster")
new_tracks = s1 + s2
new_vias = v1 + v2

if "--apply" in sys.argv:
    EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
    WIN = sys.argv[sys.argv.index("--apply") + 1]
    PCB = "86cbf146df172191"
    def rcli(args):
        r = subprocess.run([EXE]+args+["--window",WIN,"--doc",PCB], capture_output=True, text=True, encoding="utf-8", errors="replace")
        if r.returncode != 0: raise RuntimeError(f"{args}\n{r.stdout}\n{r.stderr}")
    for vx, vy in new_vias: rcli(["pcb","via","--net","GND","--x",str(round(vx,2)),"--y",str(round(vy,2)),"--hole","12","--diameter","24"])
    for l,x1,y1,x2,y2 in new_tracks: rcli(["pcb","track","--net","GND","--layer",str(1 if l==0 else 2),"--width","6","--x1",str(round(x1,2)),"--y1",str(round(y1,2)),"--x2",str(round(x2,2)),"--y2",str(round(y2,2))])
    rcli(["pcb", "pour-rebuild"])
    rcli(["pcb", "save"])
    rcli(["doc", "reload"])
    print("Applied 2/2 north-GND backbone bridges + rebuilt pours!")
