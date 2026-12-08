import json
import math
import subprocess
import sys

EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
WIN = sys.argv[1] if len(sys.argv) > 1 else "d3af2c5e-07c4-4012-93d7-65889e190a16"
PCB = "86cbf146df172191"
WORK = r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work"


def rcli(args, check=True):
    r = subprocess.run([EXE] + args + ["--window", WIN, "--doc", PCB], capture_output=True, text=True, encoding="utf-8", errors="replace")
    if check and r.returncode != 0:
        raise RuntimeError(f"{' '.join(args)}\nSTDOUT:{r.stdout}\nSTDERR:{r.stderr}")
    return r.stdout


def rotated_bbox(c, nx, ny, nrot):
    ox, oy = c["x"], c["y"]
    dr = math.radians(nrot - c["rotation"])
    cd, sd = math.cos(dr), math.sin(dr)
    bb = c["bbox"]
    corners = [
        (bb["minX"] - ox, bb["minY"] - oy),
        (bb["maxX"] - ox, bb["minY"] - oy),
        (bb["minX"] - ox, bb["maxY"] - oy),
        (bb["maxX"] - ox, bb["maxY"] - oy),
    ]
    xs = [nx + x * cd - y * sd for x, y in corners]
    ys = [ny + x * sd + y * cd for x, y in corners]
    return (min(xs), min(ys), max(xs), max(ys))


raw = json.load(open(rf"{WORK}\pcb_v3_raw.json", encoding="utf-8"))
ref_placed = json.load(open(rf"{WORK}\pcb_placed2.json", encoding="utf-8"))
targets = {c["designator"]: (c["x"], c["y"], c["rotation"]) for c in ref_placed["components"]}

DRV_Y = {"D": 2480, "A": 1850, "B": 1220, "C": 590}
for ch, y in DRV_Y.items():
    targets[f"R_EN_{ch}"] = (2165, y + 150, 90)

# Rotate upgraded 1206 R_ENC_A/B/I to vertical (90 deg) so they fit cleanly between U_ENC, C_ENC, J_ENC_D, and J_DRV_D
targets["R_ENC_A"] = (2170, 2890, 90)
targets["R_ENC_B"] = (2320, 2890, 90)
targets["R_ENC_I"] = (2470, 2890, 90)

by_ref = {c["designator"]: c for c in raw["components"]}
assert len(by_ref) == 92 and len(targets) == 92, f"Count mismatch: {len(by_ref)} vs {len(targets)}"

boxes = {ref: rotated_bbox(by_ref[ref], *targets[ref]) for ref in targets}
oob = [(r, [round(v, 1) for v in bb]) for r, bb in boxes.items() if bb[0] < 5 or bb[1] < 5 or bb[2] > 3925 or bb[3] > 3925]
overlaps = []
refs = sorted(boxes.keys())
for i in range(len(refs)):
    r1 = refs[i]
    a1, b1, a2, b2 = boxes[r1]
    for j in range(i + 1, len(refs)):
        r2 = refs[j]
        if {r1, r2} in ({"H_A1", "H_A2"}, {"H_B1", "H_B2"}):
            continue
        c1, d1, c2, d2 = boxes[r2]
        if a1 < c2 + 10 and a2 + 10 > c1 and b1 < d2 + 10 and b2 + 10 > d1:
            overlaps.append((r1, r2, [round(v, 1) for v in boxes[r1]], [round(v, 1) for v in boxes[r2]]))

print(f"Pre-flight 92 components: OutOfBoard={len(oob)}, Overlaps(<10mil)={len(overlaps)}")
if oob:
    print("OOB:", oob)
if overlaps:
    print("OVERLAPS:", overlaps[:10])
if oob or overlaps:
    sys.exit(2)

rcli(["pcb", "lock", "--all", "--unlock"], check=False)
moved = 0
for ref, (tx, ty, trot) in targets.items():
    c = by_ref[ref]
    if abs(c["x"] - tx) > 0.2 or abs(c["y"] - ty) > 0.2 or abs((c["rotation"] - trot) % 360) > 0.5:
        rcli(["pcb", "modify", "--id", c["primitiveId"], "--patch", json.dumps({"x": tx, "y": ty, "rotation": trot})])
        moved += 1
print(f"Moved/rotated {moved} components into final 92-component layout.")

lock_refs = [
    "H_A1", "H_A2", "H_B1", "H_B2",
    "J_DRV_A", "J_DRV_B", "J_DRV_C", "J_DRV_D",
    "J_PWR_IN", "J_PWR_A", "J_PWR_B", "J_PWR_C", "J_PWR_D",
    "J_HALL_A", "J_HALL_B", "J_HALL_C", "J_ENC_D", "F1",
]
rcli(["pcb", "lock", "--ids", ",".join(by_ref[r]["primitiveId"] for r in lock_refs)], check=False)
rcli(["pcb", "save"])
rcli(["pcb", "dump", "--include-copper", "--out", rf"{WORK}\pcb_v3_placed.json"])

placed = json.load(open(rf"{WORK}\pcb_v3_placed.json", encoding="utf-8"))
for ref in ("J_PWR_IN", "F1", "D_TVS", "U_BUCK", "J_PWR_D", "J_PWR_A", "J_PWR_B", "J_PWR_C", "C_DRV_D", "J_DRV_D", "R_EN_D", "R_EN_A", "R_EN_B", "R_EN_C"):
    c = next(x for x in placed["components"] if x["designator"] == ref)
    pads = [(p.get("padNumber", p.get("number")), p.get("net"), round(p["x"], 1), round(p["y"], 1)) for p in c["pads"]]
    print(f"  {ref:10} ({c['x']},{c['y']}) rot={c['rotation']} pads={pads}")
