import json
import math
import subprocess
import sys

EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
WIN = sys.argv[1]
PCB = "86cbf146df172191"
WORK = r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work"

d = json.load(open(rf"{WORK}\pcb_cleared.json", encoding="utf-8"))
by_ref = {c["designator"]: c for c in d["components"]}

def rotated_bbox(c, nx, ny, nrot):
    # Transform local (bbox - pos) by delta rotation around (0,0) and add (nx, ny)
    # Note EasyEDA screen coords: y up -> rotation is CCW in (x, y)
    ox, oy = c["x"], c["y"]
    orad = math.radians(c["rotation"])
    nrad = math.radians(nrot)
    dr = nrad - orad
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

# Target placements ONLY for the moved/updated right-side + F1 + D-channel components
PLANS = {
    "J_PWR_IN": (3620, 3580, 0),    # XT30PW-M facing UP (+Y) toward top edge y=3930
    "F1":       (3460, 3160, 0),    # Automotive blade fuse holder
    "D_TVS":    (3480, 2820, 0),    # 24V surge diode between F1 and C_DRV_D
}

# Right-edge driver power terminals (opening RIGHT +X outward) & inboard bulk caps
PWR_Y = {"D": 2440, "A": 1820, "B": 1200, "C": 580}
for ch, y in PWR_Y.items():
    PLANS[f"J_PWR_{ch}"] = (3730, y, -90)
    PLANS[f"C_DRV_{ch}"] = (3270, y, 180)

# Middle-right drivers: D grouped directly below J_ENC_D (y=3190), followed by A, B, C
DRV_Y = {"D": 2480, "A": 1850, "B": 1220, "C": 590}
for ch, y in DRV_Y.items():
    PLANS[f"J_DRV_{ch}"] = (2360, y, -90)
    for i, dy in enumerate((185, 0, -185), start=1):
        PLANS[f"R_CS{i}_{ch}"] = (2585, y + dy, 90)
        PLANS[f"C_CS{i}_{ch}"] = (2685, y + dy, 90)

# Verify ALL 88 component bboxes stay inside [10..3920, 10..3920] and have ZERO overlaps!
boxes = {}
for c in d["components"]:
    ref = c["designator"]
    if ref in PLANS:
        nx, ny, nrot = PLANS[ref]
        boxes[ref] = rotated_bbox(c, nx, ny, nrot)
    else:
        bb = c["bbox"]
        boxes[ref] = (bb["minX"], bb["minY"], bb["maxX"], bb["maxY"])

oob = []
for ref, (x1, y1, x2, y2) in boxes.items():
    if x1 < 5 or y1 < 5 or x2 > 3925 or y2 > 3925:
        oob.append((ref, round(x1,1), round(y1,1), round(x2,1), round(y2,1)))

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
            overlaps.append((r1, r2, boxes[r1], boxes[r2]))

print(f"Checked 88 components: OutOfBoard={len(oob)}, Overlaps(<10mil)={len(overlaps)}")
if oob:
    print("OOB:", oob)
if overlaps:
    for ov in overlaps:
        print("OV:", ov[0], ov[1], [round(v,1) for v in ov[2]], [round(v,1) for v in ov[3]])
if oob or overlaps:
    sys.exit(2)

if "--apply" in sys.argv:
    def rcli(args, check=True):
        r = subprocess.run([EXE] + args + ["--window", WIN, "--doc", PCB], capture_output=True, text=True, encoding="utf-8", errors="replace")
        if check and r.returncode != 0:
            raise RuntimeError(f"{' '.join(args)}\n{r.stdout}\n{r.stderr}")
        return r.stdout

    rcli(["pcb", "lock", "--all", "--unlock"], check=False)
    for ref, (nx, ny, nrot) in PLANS.items():
        pid = by_ref[ref]["primitiveId"]
        patch = json.dumps({"x": nx, "y": ny, "rotation": nrot})
        rcli(["pcb", "modify", "--id", pid, "--patch", patch])
    lock_refs = ["H_A1","H_A2","H_B1","H_B2","J_DRV_A","J_DRV_B","J_DRV_C","J_DRV_D","J_PWR_IN","J_PWR_A","J_PWR_B","J_PWR_C","J_PWR_D","J_HALL_A","J_HALL_B","J_HALL_C","J_ENC_D","F1"]
    lock_ids = ",".join(by_ref[r]["primitiveId"] for r in lock_refs)
    rcli(["pcb", "lock", "--ids", lock_ids], check=False)
    rcli(["pcb", "save"])
    rcli(["doc", "reload"])
    print(f"Applied {len(PLANS)} component moves, locked mechanical connectors, saved & reloaded!")
