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


def main():
    h = json.loads(subprocess.run([EXE, "health"], capture_output=True, text=True).stdout)
    win = h["found"]["raw"]["windows"][0]["windowId"]
    rcli(win, ["doc", "switch", PCB])

    rcli(win, ["pcb", "dump", "--include-copper", "--out", rf"{WORK}\pcb_v4_poured_final.json"])
    d = json.load(open(rf"{WORK}\pcb_v4_poured_final.json", encoding="utf-8"))

    # 1. Remove standalone orphan stitching via f17bc4e1bc50ea4f if still present & trackless
    ov = next((v for v in d["copper"]["vias"] if v["primitiveId"] == "f17bc4e1bc50ea4f"), None)
    if ov:
        att = [ln for ln in d["copper"]["lines"] if (abs(ln["startX"] - ov["x"]) < 2 and abs(ln["startY"] - ov["y"]) < 2) or (abs(ln["endX"] - ov["x"]) < 2 and abs(ln["endY"] - ov["y"]) < 2)]
        if not att:
            print("Removing trackless island stitching via f17bc4e1bc50ea4f...", flush=True)
            rcli(win, ["pcb", "via-delete", "--ids", ov["primitiveId"]])
            rcli(win, ["pcb", "pour-rebuild"])

    drc = json.loads(rcli(win, ["pcb", "drc"], check=False))["result"]
    disconn_ids = set()
    disconn_names = set()
    for grp in drc.get("violations", []):
        if grp["name"] == "Connection Error":
            for sub in grp.get("list", []):
                for it in sub.get("list", []):
                    for oid in it.get("objs", []):
                        disconn_ids.add(oid)
                    suf = it.get("obj1", {}).get("suffix", "")
                    if ":" in suf:
                        disconn_names.add(suf.split(":", 1)[1].strip())

    anchors = []
    targets = []
    for c in d["components"]:
        for p in c["pads"]:
            if p.get("net") == "GND":
                name = f"{c['designator']}_{p.get('padNumber', p.get('number'))}"
                if p.get("primitiveId") in disconn_ids or name in disconn_names:
                    targets.append((name, p))
                else:
                    anchors.append((name, p))
    for v in d["copper"]["vias"]:
        if v.get("net") == "GND":
            vp = {"x": v["x"], "y": v["y"], "layer": 12, "width": v["diameter"], "height": v["diameter"], "net": "GND"}
            if v["primitiveId"] in disconn_ids:
                targets.append((f"via_{v['primitiveId'][:6]}", vp))
            else:
                anchors.append((f"via_{v['primitiveId'][:6]}", vp))

    print(f"Targets ({len(targets)}): {[t[0] for t in targets]} | Anchors: {len(anchors)}", flush=True)

    # Use width=6.5 mil (texp=9.5 mil) so 0603 pads and dense header cages can escape cleanly!
    t_grid, v_grid = s4.build_base_for_expand(d, skip_nets={"GND"}, texp=9.5)
    for v in d["copper"]["vias"]:
        if v.get("net") == "GND":
            for l in (0, 1):
                mr.paint_circle(v_grid[l], v["x"], v["y"], v["diameter"] / 2.0 + 18.0)

    # First solve ALL targets offline (<15s total)
    bridges = []
    for name, p in targets:
        cands = sorted(anchors, key=lambda a: math.hypot(a[1]["x"] - p["x"], a[1]["y"] - p["y"]))[:8]
        solved = False
        for aname, ap in cands:
            res, msg = st4.fast_astar_gnd(t_grid, v_grid, p, ap, max_iters=150000)
            if res is None:
                res, msg = st4.fast_astar_gnd(t_grid, v_grid, ap, p, max_iters=150000)
            if res is not None:
                segs, vias = res
                print(f"  SOLVED {name} -> {aname}: {msg}", flush=True)
                bridges.append((segs, vias))
                for vx, vy in vias:
                    for l in (0, 1):
                        mr.paint_circle(v_grid[l], vx, vy, 28.0)
                for l, x1, y1, x2, y2 in segs:
                    mr.paint_seg(t_grid[l], x1, y1, x2, y2, 9.5)
                anchors.append((name, p))
                solved = True
                break
        if not solved:
            print(f"  COULD NOT SOLVE {name} @( {p['x']}, {p['y']} )!", flush=True)

    if bridges:
        print(f"Writing {len(bridges)} GND bridge(s) to PCB1...", flush=True)
        for segs, vias in bridges:
            for vx, vy in vias:
                rcli(win, ["pcb", "via", "--net", "GND", "--x", str(round(vx, 2)), "--y", str(round(vy, 2)), "--hole", "12", "--diameter", "24"])
            for l, x1, y1, x2, y2 in segs:
                rcli(win, ["pcb", "track", "--net", "GND", "--layer", str(1 if l == 0 else 2), "--width", "6.5",
                           "--x1", str(round(x1, 2)), "--y1", str(round(y1, 2)), "--x2", str(round(x2, 2)), "--y2", str(round(y2, 2))])

    rcli(win, ["pcb", "pour-rebuild"])
    rcli(win, ["pcb", "save"])
    rcli(win, ["pcb", "dump", "--include-copper", "--out", rf"{WORK}\pcb_v4_poured_final.json"])
    drc2 = json.loads(rcli(win, ["pcb", "drc"], check=False))["result"]
    print(f"FINAL DRC: passed={drc2['passed']}, violations={[(g['name'], g.get('count')) for g in drc2['violations']]}")
    if not drc2["passed"]:
        for grp in drc2["violations"]:
            for sub in grp.get("list", [])[:5]:
                for it in sub.get("list", [])[:12]:
                    print(" ", it.get("errorObjType"), it.get("obj1", {}).get("suffix"), it.get("pos"))
        sys.exit(2)


if __name__ == "__main__":
    main()
