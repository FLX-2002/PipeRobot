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

d = json.load(open(r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\pcb_poured4.json", encoding="utf-8"))

DEL_STUBS = [
    "308d688685601e3e", "7c0ae0c9cbd7e925", "5b1ca3e0fbf46875", "7d7d1374228d10da",
    "f7fc2b42d4308b67", "be5853d3ffc1b239",
    "726ca7a42775b258", "d6bc44c3617a3e3a", "d6c753e502363c07",
    "16ec7af3b65f5099", "b243304169da2c9a", "075273b3f8b50321",
    "9eae46cb96e6d24f", "cb0af1163a1836be", "b463b7c3df9d5258", "40c360f8b8afbbfd",
    "3a73caff41c4ccca", "a870534ac3519aa7", "3d25c01c2911e2c4",
]
del_set = set(DEL_STUBS)
d["copper"]["lines"] = [ln for ln in d["copper"]["lines"] if ln["primitiveId"] not in del_set]

by_ref = {c["designator"]: c for c in d["components"]}
def get_pad(ref, num):
    for p in by_ref[ref]["pads"]:
        if str(p["padNumber"]) == str(num):
            return p
    raise KeyError((ref, num))

# Pairwise targets: each disconnected pad -> exact DRC-verified connected GND pad!
TARGETS = [
    ("C_CAN", "2",   "J_UART", "4"),
    ("U_CAN", "2",   "U_CAN", "8"),
    ("J_DRV_D", "1", "C_CS1_D", "2"),
]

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

new_tracks = []
new_vias = []

for r1, n1, r2, n2 in TARGETS:
    p1, p2 = get_pad(r1, n1), get_pad(r2, n2)
    res, msg = mr.astar_route(t_grid, v_grid, p1, p2)
    if res is None:
        res, msg = mr.astar_route(t_grid, v_grid, p2, p1)
    if res is None:
        print(f"FAIL {r1}.{n1} -> {r2}.{n2}: {msg}")
        sys.exit(2)
    segs, vias = res
    print(f"OK   {r1}.{n1} -> {r2}.{n2}: {msg}")
    new_tracks.extend(segs)
    new_vias.extend(vias)
    mr.add_net_obstacles(t_grid, v_grid, [], segs, vias)

if "--apply" in sys.argv:
    EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
    WIN = sys.argv[sys.argv.index("--apply") + 1]
    PCB = "86cbf146df172191"
    def rcli(args, check=True):
        r = subprocess.run([EXE] + args + ["--window", WIN, "--doc", PCB], capture_output=True, text=True, encoding="utf-8", errors="replace")
        if check and r.returncode != 0:
            raise RuntimeError(f"{' '.join(args)}\n{r.stdout}\n{r.stderr}")
    rcli(["pcb", "track-delete", "--ids", ",".join(DEL_STUBS)], check=False)
    for vx, vy in new_vias:
        rcli(["pcb", "via", "--net", "GND", "--x", str(round(vx, 2)), "--y", str(round(vy, 2)), "--hole", "12", "--diameter", "24"])
    for l, x1, y1, x2, y2 in new_tracks:
        rcli(["pcb", "track", "--net", "GND", "--layer", str(1 if l == 0 else 2), "--width", "6",
              "--x1", str(round(x1, 2)), "--y1", str(round(y1, 2)), "--x2", str(round(x2, 2)), "--y2", str(round(y2, 2))])
    rcli(["pcb", "pour-rebuild"])
    rcli(["pcb", "save"])
    rcli(["doc", "reload"])
    print("Applied final GND fixes + deleted stubs + rebuilt pours!")
