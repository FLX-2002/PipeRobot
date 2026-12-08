import heapq, importlib.util, json, math, subprocess, sys

spec = importlib.util.spec_from_file_location("mr", r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\maze_route_21.py")
mr = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mr)
mr.CLR = 6.5
mr.T_EXPAND = mr.TRACE_W / 2.0 + mr.CLR
mr.V_EXPAND = mr.VIA_DIA / 2.0 + mr.CLR

d = json.load(open(r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\pcb_poured7.json", encoding="utf-8"))
d["copper"]["vias"] = [v for v in d["copper"]["vias"] if v["primitiveId"] != "66dc91295b222ebd"]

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

DIRS = [(1,0,10),(-1,0,10),(0,1,10),(0,-1,10),(1,1,14),(1,-1,14),(-1,1,14),(-1,-1,14)]
def route(p1, p2, max_iters=2000000):
    def ply(p): ly=p.get("layer",12); return (0,1) if ly==12 else ((0,) if ly==1 else (1,))
    sx0, sy0 = round(p1["x"]/mr.STEP), round(p1["y"]/mr.STEP)
    gx0, gy0 = round(p2["x"]/mr.STEP), round(p2["y"]/mr.STEP)
    starts = []
    for l in ply(p1):
        f = False
        for r in range(0, 3):
            for dx in range(-r, r+1):
                for dy in range(-r, r+1):
                    nx, ny = sx0+dx, sy0+dy
                    if 0<=nx<mr.NX and 0<=ny<mr.NY and not t_grid[l][nx*mr.NY+ny]:
                        starts.append((l, nx, ny)); f=True; break
                if f: break
            if f: break
    goals = set()
    for l in ply(p2):
        for dx in (-1,0,1):
            for dy in (-1,0,1):
                nx, ny = gx0+dx, gy0+dy
                if 0<=nx<mr.NX and 0<=ny<mr.NY and not t_grid[l][nx*mr.NY+ny]:
                    goals.add((l, nx, ny))
    if not starts or not goals: return None, f"no start/goal ({len(starts)},{len(goals)})"
    dist = [10**9]*(2*mr.NX*mr.NY); parent=[-1]*(2*mr.NX*mr.NY); pq=[]
    def heur(x,y): dx,dy=abs(x-gx0),abs(y-gy0); mn,mx=(dx,dy) if dx<dy else (dy,dx); return int((mn*14+(mx-mn)*10)*1.25)
    for l,sx,sy in starts:
        i0=(l*mr.NX+sx)*mr.NY+sy; dist[i0]=0; heapq.heappush(pq,(heur(sx,sy),0,i0))
    tg0,tg1,vg0,vg1 = t_grid[0],t_grid[1],v_grid[0],v_grid[1]
    reached, iters = -1, 0
    while pq:
        f,dc,u = heapq.heappop(pq)
        if dc > dist[u]: continue
        iters += 1
        l = u//(mr.NX*mr.NY); rem = u%(mr.NX*mr.NY); x=rem//mr.NY; y=rem%mr.NY
        if (l,x,y) in goals: reached=u; break
        if iters > max_iters: break
        tg = tg0 if l==0 else tg1
        for dx,dy,sc in DIRS:
            nx,ny=x+dx,y+dy
            if nx<0 or nx>=mr.NX or ny<0 or ny>=mr.NY or tg[nx*mr.NY+ny]: continue
            if dx!=0 and dy!=0 and (tg[(x+dx)*mr.NY+y] or tg[x*mr.NY+(y+dy)]): continue
            nd = dc+sc
            v = (l*mr.NX+nx)*mr.NY+ny
            if nd < dist[v]: dist[v]=nd; parent[v]=u; heapq.heappush(pq,(nd+heur(nx,ny),nd,v))
        ix = x*mr.NY+y
        if not vg0[ix] and not vg1[ix]:
            nl=1-l; v=(nl*mr.NX+x)*mr.NY+y; nd=dc+35
            if nd < dist[v]: dist[v]=nd; parent[v]=u; heapq.heappush(pq,(nd+heur(x,y),nd,v))
    if reached == -1: return None, f"exhausted {iters}"
    path,cur = [], reached
    while cur != -1: l=cur//(mr.NX*mr.NY); rem=cur%(mr.NX*mr.NY); path.append((l,rem//mr.NY,rem%mr.NY)); cur=parent[cur]
    path.reverse()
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
    if math.hypot(p2["x"]-lx, p2["y"]-ly) > 0.1: segs.append((path[-1][0], lx, ly, p2["x"], p2["y"]))
    return (segs, vias), f"ok ({len(segs)} segs, {len(vias)} vias, {iters} iters)"

p1, p2 = get_pad("J_HALL_C", "2"), get_pad("J_CAN", "4")
res, msg = route(p1, p2)
if res is None: res, msg = route(p2, p1)
if res is None: print("FAIL:", msg); sys.exit(2)
segs, vias = res
print("OK J_HALL_C.2 -> J_CAN.4:", msg)

if "--apply" in sys.argv:
    EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
    WIN = sys.argv[sys.argv.index("--apply") + 1]
    PCB = "86cbf146df172191"
    def rcli(args, check=True):
        r = subprocess.run([EXE]+args+["--window",WIN,"--doc",PCB], capture_output=True, text=True, encoding="utf-8", errors="replace")
        if check and r.returncode != 0: raise RuntimeError(f"{args}\n{r.stdout}\n{r.stderr}")
    rcli(["pcb", "via-delete", "--ids", "66dc91295b222ebd"], check=False)
    for vx, vy in vias: rcli(["pcb","via","--net","GND","--x",str(round(vx,2)),"--y",str(round(vy,2)),"--hole","12","--diameter","24"])
    for l,x1,y1,x2,y2 in segs: rcli(["pcb","track","--net","GND","--layer",str(1 if l==0 else 2),"--width","6","--x1",str(round(x1,2)),"--y1",str(round(y1,2)),"--x2",str(round(x2,2)),"--y2",str(round(y2,2))])
    rcli(["pcb", "pour-rebuild"])
    rcli(["pcb", "save"])
    rcli(["doc", "reload"])
    print("Applied J_HALL_C.2 fix + rebuilt pours!")
