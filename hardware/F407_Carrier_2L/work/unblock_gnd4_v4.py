from array import array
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

spec3 = importlib.util.spec_from_file_location("st4", r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\stitch_and_bridge_gnd_v4.py")
st4 = importlib.util.module_from_spec(spec3)
spec3.loader.exec_module(st4)

EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
PCB = "86cbf146df172191"
WORK = r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work"


def rcli(win, args, check=True):
    r = subprocess.run([EXE] + args + ["--window", win, "--doc", PCB], capture_output=True, text=True, encoding="utf-8", errors="replace")
    if check and r.returncode != 0:
        raise RuntimeError(f"{' '.join(args)}\n{r.stdout}\n{r.stderr}")
    return r.stdout


def fast_astar_soft(t_g, v_g, p1, p2, soft_owner, hist=None, max_iters=600000, soft_pen=120):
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
        return None, f"no free start/goal ({len(starts)}, {len(goals)})"

    DIRS = [(1, 0, 10), (-1, 0, 10), (0, 1, 10), (0, -1, 10), (1, 1, 14), (1, -1, 14), (-1, 1, 14), (-1, -1, 14)]
    NX, NY = mr.NX, mr.NY
    TOTAL = 2 * NX * NY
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
        id0 = (l * NX + sx) * NY + sy
        dist[id0] = 0
        s4.heapq.heappush(pq, (heur(sx, sy), 0, id0))

    tg0, tg1 = t_g[0], t_g[1]
    vg0, vg1 = v_g[0], v_g[1]
    reached = -1
    iters = 0
    while pq:
        _, d, u = s4.heapq.heappop(pq)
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
        if iters > max_iters:
            break
        tg = tg0 if l == 0 else tg1
        so = soft_owner[l]
        hl = hist[l] if hist is not None else None
        for dx, dy, step_cost in DIRS:
            nx, ny = x + dx, y + dy
            if nx < 0 or nx >= NX or ny < 0 or ny >= NY:
                continue
            nidx = nx * NY + ny
            if tg[nidx]:
                continue
            if dx != 0 and dy != 0:
                if tg[(x + dx) * NY + y] or tg[x * NY + (y + dy)]:
                    continue
            bias = 6 if ((l == 0 and dx == 0) or (l == 1 and dy == 0)) else 0
            pen = (soft_pen if so[nidx] >= 0 else 0) + (hl[nidx] if hl is not None else 0)
            nd = d + step_cost + bias + pen
            v = (l * NX + nx) * NY + ny
            if nd < dist[v]:
                dist[v] = nd
                parent[v] = u
                s4.heapq.heappush(pq, (nd + heur(nx, ny), nd, v))
        idx_xy = x * NY + y
        if not vg0[idx_xy] and not vg1[idx_xy]:
            nl = 1 - l
            v = (nl * NX + x) * NY + y
            nd = d + 45
            if nd < dist[v]:
                dist[v] = nd
                parent[v] = u
                s4.heapq.heappush(pq, (nd + heur(x, y), nd, v))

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
    tags = []
    seen = set()
    for i, (l, x, y) in enumerate(path):
        cells = [(l, x, y)]
        if i > 0 and path[i - 1][0] == l:
            px, py = path[i - 1][1], path[i - 1][2]
            if px != x and py != y:
                cells.append((l, x, py))
                cells.append((l, px, y))
        for cl, cx, cy in cells:
            t = soft_owner[cl][cx * NY + cy]
            if t >= 0 and t not in seen:
                seen.add(t)
                tags.append(t)
    return (None, tags, path), f"soft ({len(tags)} blockers, {iters} iters)"


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else "--apply"
    h = json.loads(subprocess.run([EXE, "health"], capture_output=True, text=True).stdout)
    win = h["found"]["raw"]["windows"][0]["windowId"]
    rcli(win, ["doc", "switch", PCB])

    snap = rf"{WORK}\pcb_v4_poured_final.json"
    rcli(win, ["pcb", "dump", "--include-copper", "--out", snap])
    d = json.load(open(snap, encoding="utf-8"))

    drc = json.loads(rcli(win, ["pcb", "drc"], check=False))["result"]
    disconn_ids = set()
    disconn_names = set()
    orphan_gnd_tracks = []
    for grp in drc.get("violations", []):
        if grp["name"] == "Connection Error":
            for sub in grp.get("list", []):
                for it in sub.get("list", []):
                    for oid in it.get("objs", []):
                        disconn_ids.add(oid)
                    suf = it.get("obj1", {}).get("suffix", "")
                    if ":" in suf:
                        disconn_names.add(suf.split(":", 1)[1].strip())
                    if it.get("errorObjType") == "Track":
                        orphan_gnd_tracks.extend(it.get("objs", []))

    print("Initial DRC:", [(g["name"], g.get("count")) for g in drc.get("violations", [])])
    print("Orphan GND tracks to delete:", orphan_gnd_tracks)

    # Identify trapped GND pad targets
    trapped_pads = []
    anchors = []
    for c in d["components"]:
        for p in c["pads"]:
            if p.get("net") == "GND":
                name = f"{c['designator']}_{p.get('padNumber', p.get('number'))}"
                if p.get("primitiveId") in disconn_ids or name in disconn_names:
                    trapped_pads.append((name, p))
                else:
                    anchors.append((name, p))
    for v in d["copper"]["vias"]:
        if v.get("net") == "GND" and v["primitiveId"] not in disconn_ids:
            anchors.append((f"via_{v['primitiveId'][:6]}", {"x": v["x"], "y": v["y"], "layer": 12, "width": v["diameter"], "height": v["diameter"], "net": "GND"}))

    print(f"Trapped GND pads ({len(trapped_pads)}): {[t[0] for t in trapped_pads]}")

    # Build hard base skipping GND AND skipping unlocked signal nets (we tag unlocked non-power signals in soft_owner)
    locked_power = {"VM_RAW", "VM_24V", "+5V", "+5V_MCU", "BUCK_SW", "BUCK_BOOT"}
    # Tag each unlocked non-power signal net by an integer index
    rip_candidates = sorted({
        ln.get("net") for ln in d["copper"]["lines"]
        if ln.get("net") and ln.get("net") != "GND" and ln.get("net") not in locked_power and not ln.get("locked")
    })
    net_to_tag = {n: i for i, n in enumerate(rip_candidates)}

    # Base hard grid: skips GND and skips all rip_candidates (so pads of rip_candidates still hard block if != GND!)
    hard_tg, hard_vg = s4.build_base_for_expand(d, skip_nets={"GND"}, texp=10.0)
    # Remove rip_candidates' lines/vias from hard_tg, wait build_base_for_expand with skip_nets={"GND"} painted rip_candidates!
    # So rebuild hard_tg with skip_nets = {"GND"} | set(rip_candidates), then paint rip_candidates' pads HARD and lines/vias SOFT!
    hard_tg, hard_vg = s4.build_base_for_expand(d, skip_nets={"GND"} | set(rip_candidates), texp=10.0)
    soft_owner = [array("h", [-1]) * (mr.NX * mr.NY), array("h", [-1]) * (mr.NX * mr.NY)]
    for onet in rip_candidates:
        tag = net_to_tag[onet]
        for c in d["components"]:
            for op in c["pads"]:
                if op.get("net") == onet:
                    ly = op.get("layer", 12)
                    for l in ((0, 1) if ly == 12 else ([0] if ly == 1 else [1])):
                        mr.paint_pad(hard_tg[l], op, 10.0)
                        mr.paint_pad(hard_vg[l], op, 18.0)
        for ln in d["copper"]["lines"]:
            if ln.get("net") == onet:
                l = 0 if ln["layer"] == 1 else 1
                s4.paint_seg_tag(soft_owner[l], tag, ln["startX"], ln["startY"], ln["endX"], ln["endY"], ln["lineWidth"] / 2.0 + 10.0)
        for v in d["copper"]["vias"]:
            if v.get("net") == onet:
                for l in (0, 1):
                    s4.paint_circle_tag(soft_owner[l], tag, v["x"], v["y"], v["diameter"] / 2.0 + 10.0)
                    mr.paint_circle(hard_vg[l], v["x"], v["y"], v["diameter"] / 2.0 + 18.0)

    # Also keep GND vias from blocking each other gently in hard_vg
    for v in d["copper"]["vias"]:
        if v.get("net") == "GND":
            for l in (0, 1):
                mr.paint_circle(hard_vg[l], v["x"], v["y"], v["diameter"] / 2.0 + 18.0)

    blocking_nets = set()
    chosen_anchors = {}
    for name, p in trapped_pads:
        cands = sorted(anchors, key=lambda a: math.hypot(a[1]["x"] - p["x"], a[1]["y"] - p["y"]))[:12]
        best = None
        for aname, ap in cands:
            sres, smsg = s4.fast_astar(hard_tg, hard_vg, p, ap, max_iters=400000, soft_owner=soft_owner)
            if sres is None:
                sres, smsg = s4.fast_astar(hard_tg, hard_vg, ap, p, max_iters=400000, soft_owner=soft_owner)
            if sres is not None:
                path, tags, _ = sres
                cand = (len(tags), len(path), aname, ap, tags, smsg)
                if best is None or (cand[0], cand[1]) < (best[0], best[1]):
                    best = cand
                    if len(tags) <= 1:
                        break
        if best is None:
            print(f"  FAIL soft escape {name}!")
            sys.exit(2)
        _, _, aname, ap, tags, smsg = best
        chosen_anchors[name] = (aname, ap)
        bnets = [rip_candidates[t] for t in tags]
        print(f"  Soft escape {name} -> {aname}: {smsg}, blocking={bnets}", flush=True)
        blocking_nets.update(bnets)

    print(f"Total blocking signal nets to rip & re-route ({len(blocking_nets)}): {sorted(blocking_nets)}")
    if len(blocking_nets) > 12:
        print("ABORT: > 12 blocking nets!")
        sys.exit(3)

    # Simulate in-memory: strip blocking_nets & orphan_gnd_tracks, route the 4 GND bridges cleanly, then re-route blocking_nets!
    d_sim = json.loads(json.dumps(d))
    del_track_ids = set(orphan_gnd_tracks)
    del_via_ids = set()
    for ln in d_sim["copper"]["lines"]:
        if ln.get("net") in blocking_nets and not ln.get("locked"):
            del_track_ids.add(ln["primitiveId"])
    for v in d_sim["copper"]["vias"]:
        if v.get("net") in blocking_nets and not v.get("locked"):
            del_via_ids.add(v["primitiveId"])

    d_sim["copper"]["lines"] = [ln for ln in d_sim["copper"]["lines"] if ln["primitiveId"] not in del_track_ids]
    d_sim["copper"]["vias"] = [v for v in d_sim["copper"]["vias"] if v["primitiveId"] not in del_via_ids]

    # Unified Rip-Up-and-Reroute over the 4 GND bridges + ripped blocking signal edges
    sig_edges = [e for e in s4.compute_edges(d_sim) if e[0] in blocking_nets]
    sig_edges.sort(key=s4.priority)
    gnd_edges = []
    for name, p in trapped_pads:
        aname, ap = chosen_anchors[name]
        dm = math.hypot(ap["x"] - p["x"], ap["y"] - p["y"])
        gnd_edges.append(("GND", (name, "pad", p), (aname, "GND", ap), dm))
    all_edges = sig_edges + gnd_edges
    print(f"Unified RRR over {len(sig_edges)} signal edge(s) + {len(gnd_edges)} GND bridge(s)...", flush=True)

    skip_nets = set(blocking_nets)
    pads_of = {}
    for c in d_sim["components"]:
        for op in c["pads"]:
            n = op.get("net") or ""
            if n in skip_nets:
                pads_of.setdefault(n, []).append(op)

    b_sig_cache = {}
    for tw in sorted({s4.net_width(e[0]) for e in sig_edges}):
        b_sig_cache[tw] = s4.build_base_for_expand(d_sim, skip_nets, tw / 2.0 + s4.CLR)
    b_gnd_tg, b_gnd_vg = s4.build_base_for_expand(d_sim, skip_nets | {"GND"}, 9.5)
    for v in d_sim["copper"]["vias"]:
        if v.get("net") == "GND":
            for l in (0, 1):
                mr.paint_circle(b_gnd_vg[l], v["x"], v["y"], v["diameter"] / 2.0 + 18.0)

    routed_map = {}
    hist = [s4.array("i", [0]) * (mr.NX * mr.NY), s4.array("i", [0]) * (mr.NX * mr.NY)]

    def ew(net):
        return 6.5 if net == "GND" else s4.net_width(net)

    def build_hard_grid(net, include_routed=True):
        tw = ew(net)
        texp = tw / 2.0 + s4.CLR
        b_tg, b_vg = (b_gnd_tg, b_gnd_vg) if net == "GND" else b_sig_cache[tw]
        tg = [bytearray(b_tg[0]), bytearray(b_tg[1])]
        vg = [bytearray(b_vg[0]), bytearray(b_vg[1])]
        for onet in skip_nets:
            if onet == net:
                continue
            for op in pads_of.get(onet, []):
                ly = op.get("layer", 12)
                for l in ((0, 1) if ly == 12 else ([0] if ly == 1 else [1])):
                    mr.paint_pad(tg[l], op, texp)
                    mr.paint_pad(vg[l], op, s4.V_EXPAND)
        if include_routed:
            for oei, (onet, ow, segs, vias) in routed_map.items():
                if onet == net:
                    if net == "GND":
                        for vx, vy in vias:
                            for l in (0, 1):
                                mr.paint_circle(vg[l], vx, vy, s4.VIA_DIA / 2.0 + s4.V_EXPAND)
                    continue
                for l, x1, y1, x2, y2 in segs:
                    mr.paint_seg(tg[l], x1, y1, x2, y2, ow / 2.0 + texp)
                    mr.paint_seg(vg[l], x1, y1, x2, y2, ow / 2.0 + s4.V_EXPAND)
                for vx, vy in vias:
                    for l in (0, 1):
                        mr.paint_circle(tg[l], vx, vy, s4.VIA_DIA / 2.0 + texp)
                        mr.paint_circle(vg[l], vx, vy, s4.VIA_DIA / 2.0 + s4.V_EXPAND)
        return tg, vg

    def route_one(ei, max_iters=500000):
        net, (r1, _, p1), (r2, _, p2), _ = all_edges[ei]
        tg, vg = build_hard_grid(net, include_routed=True)
        res, msg = s4.fast_astar(tg, vg, p1, p2, max_iters=max_iters, hist=hist)
        if res is None:
            res, msg = s4.fast_astar(tg, vg, p2, p1, max_iters=max_iters, hist=hist)
        return res, msg

    fails = []
    for ei, (net, (r1, _, _), (r2, _, _), _) in enumerate(all_edges):
        res, msg = route_one(ei, max_iters=500000)
        if res is None:
            print(f"  [P1 {ei+1}/{len(all_edges)}] DEFER {net} ({r1}->{r2}): {msg}", flush=True)
            fails.append(ei)
        else:
            segs, vias = res
            routed_map[ei] = (net, ew(net), segs, vias)
            print(f"  [P1 {ei+1}/{len(all_edges)}] OK    {net} ({r1}->{r2}): {msg}", flush=True)

    rrr_steps = 0
    while fails and rrr_steps < 40:
        ei = fails.pop(0)
        rrr_steps += 1
        net, (r1, _, p1), (r2, _, p2), _ = all_edges[ei]
        res, msg = route_one(ei, max_iters=600000)
        if res is not None:
            segs, vias = res
            routed_map[ei] = (net, ew(net), segs, vias)
            print(f"  [RRR {rrr_steps:2d}] OK direct {net} ({r1}->{r2}): {msg}", flush=True)
            continue
        hard_tg2, hard_vg2 = build_hard_grid(net, include_routed=False)
        texp = ew(net) / 2.0 + s4.CLR
        so2 = [s4.array("h", [-1]) * (mr.NX * mr.NY), s4.array("h", [-1]) * (mr.NX * mr.NY)]
        for oei, (onet, ow, segs, vias) in routed_map.items():
            if onet == net:
                continue
            for l, x1, y1, x2, y2 in segs:
                s4.paint_seg_tag(so2[l], oei, x1, y1, x2, y2, ow / 2.0 + texp)
            for vx, vy in vias:
                for l in (0, 1):
                    s4.paint_circle_tag(so2[l], oei, vx, vy, s4.VIA_DIA / 2.0 + texp)
        sres, smsg = fast_astar_soft(hard_tg2, hard_vg2, p1, p2, so2, hist=hist, max_iters=600000, soft_pen=120)
        if sres is None:
            sres, smsg = fast_astar_soft(hard_tg2, hard_vg2, p2, p1, so2, hist=hist, max_iters=600000, soft_pen=120)
        if sres is None:
            print(f"  [RRR {rrr_steps:2d}] HARD FAIL {net} ({r1}->{r2}): {smsg}", flush=True)
            fails.append(ei)
            continue
        _, blockers, path = sres
        for l, x, y in path:
            if so2[l][x * mr.NY + y] >= 0:
                hist[l][x * mr.NY + y] += 80
        ripped = blockers[:5]
        for bei in ripped:
            routed_map.pop(bei, None)
        print(f"  [RRR {rrr_steps:2d}] {net} ({r1}->{r2}) ripped {len(ripped)}: {[all_edges[b][0] for b in ripped]}", flush=True)
        res2, msg2 = route_one(ei, max_iters=600000)
        if res2 is not None:
            segs, vias = res2
            routed_map[ei] = (net, ew(net), segs, vias)
            print(f"  [RRR {rrr_steps:2d}]   routed {net}: {msg2}", flush=True)
        else:
            fails.append(ei)
        for bei in ripped:
            if bei not in fails and bei not in routed_map:
                fails.append(bei)

    if len(routed_map) != len(all_edges):
        print(f"UNIFIED RRR INCOMPLETE: {len(routed_map)}/{len(all_edges)} routed after {rrr_steps} steps!")
        sys.exit(2)

    gnd_bridges = [(segs, vias) for ei, (net, tw, segs, vias) in routed_map.items() if net == "GND"]
    rerouted = [(net, tw, segs, vias) for ei, (net, tw, segs, vias) in routed_map.items() if net != "GND"]

    if mode != "--apply":
        print("DRY-RUN VERIFIED! Run with --apply to commit.")
        return

    # Commit live to PCB1
    print(f"Deleting {len(del_via_ids)} vias & {len(del_track_ids)} tracks...", flush=True)
    vlist = sorted(del_via_ids)
    for i in range(0, len(vlist), 150):
        rcli(win, ["pcb", "via-delete", "--ids", ",".join(vlist[i:i + 150])], check=False)
    tlist = sorted(del_track_ids)
    for i in range(0, len(tlist), 150):
        rcli(win, ["pcb", "track-delete", "--ids", ",".join(tlist[i:i + 150])], check=False)

    print("Writing 4 GND bridges...", flush=True)
    for segs, vias in gnd_bridges:
        for vx, vy in vias:
            rcli(win, ["pcb", "via", "--net", "GND", "--x", str(round(vx, 2)), "--y", str(round(vy, 2)), "--hole", "12", "--diameter", "24"])
        for l, x1, y1, x2, y2 in segs:
            rcli(win, ["pcb", "track", "--net", "GND", "--layer", str(1 if l == 0 else 2), "--width", "6.5",
                       "--x1", str(round(x1, 2)), "--y1", str(round(y1, 2)), "--x2", str(round(x2, 2)), "--y2", str(round(y2, 2))])

    print(f"Writing {len(rerouted)} re-routed signal edges...", flush=True)
    for net, tw, segs, vias in rerouted:
        for vx, vy in vias:
            rcli(win, ["pcb", "via", "--net", net, "--x", str(round(vx, 2)), "--y", str(round(vy, 2)), "--hole", "12", "--diameter", "24"])
        for l, x1, y1, x2, y2 in segs:
            rcli(win, ["pcb", "track", "--net", net, "--layer", str(1 if l == 0 else 2), "--width", str(tw),
                       "--x1", str(round(x1, 2)), "--y1", str(round(y1, 2)), "--x2", str(round(x2, 2)), "--y2", str(round(y2, 2))])

    rcli(win, ["pcb", "pour-rebuild"])
    rcli(win, ["pcb", "save"])

    # Clean any dangling stubs if reported by pcb check
    chk = rcli(win, ["pcb", "check"], check=False)
    for ln in chk.splitlines():
        if "dangling" in ln.lower():
            print("CHK:", ln[:180])

    rcli(win, ["pcb", "dump", "--include-copper", "--out", rf"{WORK}\pcb_v4_drc0.json"])
    drc2 = json.loads(rcli(win, ["pcb", "drc"], check=False))["result"]
    print(f"FINAL STEP 3 DRC: passed={drc2['passed']}, violations={[(g['name'], g.get('count')) for g in drc2['violations']]}")
    if not drc2["passed"]:
        for grp in drc2["violations"]:
            for sub in grp.get("list", [])[:5]:
                for it in sub.get("list", [])[:10]:
                    print(" ", it.get("errorObjType"), it.get("obj1", {}).get("suffix"), "vs", it.get("obj2", {}).get("suffix"), it.get("pos"))
        sys.exit(2)


if __name__ == "__main__":
    main()
