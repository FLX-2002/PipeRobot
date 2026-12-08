import json, math, os, subprocess, sys

BIN = r"C:\Users\zy\.local\bin\easyeda.exe"
PROJ = "3980c5a72a2b5187a1c0acb4c773435abf436a7aa77b3a4e2ed78a1ff8d174fb"
PCB = "bd72e44179f90a0c"
WORK_PCB = r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb"

with open(os.path.join(WORK_PCB, "board_imported.json"), "r", encoding="utf-8") as f:
    bd = json.load(f)

comps = {c["designator"]: c for c in bd["components"]}

def comp_wh(des, rot):
    b = comps[des]["bbox"]
    w0 = b["maxX"] - b["minX"]
    h0 = b["maxY"] - b["minY"]
    r0 = int(round(comps[des].get("rotation") or 0)) % 360
    dr = (int(rot) - r0) % 360
    if dr in (90, 270):
        return h0, w0
    return w0, h0

P = {}

# === 1. Board Edge Connectors (avoiding 4 corner M3 holes) ===
P["J3"]  = (310,  1480, 90)   # XT30 on left edge
P["J5"]  = (660,  2645, 0)    # CAN1 PH2.0-4P top edge
P["J6"]  = (1150, 2645, 0)    # USART6 PH2.0-4P top edge
P["J2"]  = (1640, 2675, 0)    # SWD 4P top edge
P["J1"]  = (2040, 2675, 0)    # BOOT0 2P top edge
P["SW1"] = (2380, 2675, 0)    # NRST switch top edge

P["J7"]  = (3800, 2130, 270)  # Motor A XH2.54-3P right edge
P["J9"]  = (3800, 1380, 270)  # Motor B XH2.54-3P right edge
P["J11"] = (3800, 630,  270)  # Motor C XH2.54-3P right edge

P["J8"]  = (2040, 115, 180)   # Hall A PH2.0-5P bottom edge
P["J10"] = (2640, 115, 180)   # Hall B PH2.0-5P bottom edge
P["J12"] = (3240, 115, 180)   # Hall C PH2.0-5P bottom edge

# === 2. MCU Core, Crystal, Reset, Debug, CAN Transceiver ===
P["U1"]  = (1400, 1920, 0)    # STM32F407ZGT6 ([935.5..1864.5, 1451.5..2388.5])

# Crystal + load caps right below HSE_IN/OUT (1488.5, 1508.2 @ y=1499)
P["Y1"]  = (1495, 1265, 0)
P["C1"]  = (1345, 1265, 90)
P["C2"]  = (1635, 1265, 90)

# NRST & BOOT0 passives near top edge
P["R1"]  = (2310, 2530, 0)
P["C3"]  = (2460, 2530, 0)
P["R2"]  = (2040, 2530, 0)

# Status LEDs & series Rs
P["R3"]  = (1700, 2460, 0)
P["D1"]  = (1850, 2460, 0)
P["R4"]  = (1700, 2550, 0)
P["D2"]  = (1850, 2550, 0)

# VCAP1 & VCAP2 tightly hugging pins
P["C4"]  = (1915, 2245, 90)
P["C5"]  = (1095, 2440, 0)

# VDDA filter tightly hugging U1.32/33 (+3V3_A @ x=1666/1685, y=1499)
P["C15"] = (1675, 1407, 0)    # dist=92 mil to U1.32/33
P["C16"] = (1835, 1405, 0)
P["FB1"] = (1800, 1295, 0)

# VDD decoupling caps (C6..C14) hugging U1's +3V3 pads (<=94 mil)
P["C6"]  = (1154, 1407, 0)
P["C7"]  = (1370, 1407, 0)
P["C8"]  = (1915, 1619, 90)
P["C9"]  = (1915, 1875, 90)
P["C10"] = (1915, 2072, 90)
P["C11"] = (1528, 2440, 0)
P["C12"] = (1311, 2440, 0)
P["C13"] = (885,  2032, 90)
P["C14"] = (883,  1590, 90)

# CAN1 Transceiver (U4 @ 600, 2320; U4.3 +3V3 @ 625, 2222)
P["U4"]  = (600,  2320, 0)
P["C27"] = (625,  2132, 0)    # dist=90 mil to U4.3
P["R12"] = (785,  2125, 90)
P["J4"]  = (825,  2310, 90)   # >370 mil from J5

# === 3. Power Input, Protection, 5V Buck, 3.3V LDO, VBUS Sense ===
P["F1"]  = (540,  1060, 0)
P["Q1"]  = (875,  940,  0)
P["D3"]  = (540,  890,  0)
P["R5"]  = (540,  790,  0)
P["D4"]  = (1165, 780,  0)

# 18V -> 5V Buck (TPS54360B + B360A + SWPA6045)
P["C17"] = (420,  580,  90)
P["C18"] = (530,  580,  90)
P["C19"] = (640,  580,  90)
P["U2"]  = (840,  480,  0)
P["C20"] = (650,  420,  0)
P["L1"]  = (1140, 560,  0)
P["D7"]  = (1140, 330,  0)
P["C21"] = (1380, 620,  90)
P["C22"] = (1380, 440,  90)
P["R6"]  = (1560, 480,  90)
P["R7"]  = (1560, 320,  90)
P["R13"] = (840,  260,  0)
P["R14"] = (1000, 180,  0)
P["C28"] = (1000, 90,   0)
P["C29"] = (840,  160,  0)
P["R8"]  = (1420, 270,  90)
P["D5"]  = (1560, 150,  90)

# 5V -> 3.3V LDO (AMS1117-3.3 rot=180: +5V input bottom-left toward L1, +3V3 right toward load)
# Center (1640, 820): U3.3(+5V)=(1541, 729), U3.4(+3V3)=(1775, 820)
P["U3"]  = (1640, 820,  180)
P["C23"] = (1540, 640,  0)    # hugs U3.3(+5V) bottom -> dist=89
P["C25"] = (1865, 820,  90)   # hugs U3.4(+3V3) right -> dist=90
P["C24"] = (1970, 820,  90)   # adjacent to C25
P["R9"]  = (1600, 1020, 0)
P["D6"]  = (1760, 1020, 0)

P["R10"] = (1940, 1060, 0)
P["R11"] = (1940, 960,  0)
P["C26"] = (1940, 680,  0)

# === 4. Three Symmetric Motor Driver Channels (A / B / C) ===
def place_motor_channel(ch, y0):
    pfx = {"A": "1", "B": "2", "C": "3"}[ch]
    u_des = {"A": "U5", "B": "U6", "C": "U7"}[ch]

    # U5 @ (3180, y0, 90): [3034.2..3325.8, y0-118.8..y0+118.8]
    # U5.32(AVDD) @ (3072, y0+107), U5.37(+3V3_A) @ (3046, y0+3)
    P[u_des]          = (3180, y0,       90)
    P[f"C{pfx}01"]    = (2540, y0 + 130, 0)    # 470uF/35V

    # Bottom decoupling & CP caps hugging U5 bottom (VM/CP)
    P[f"C{pfx}02"]    = (2940, y0 - 225, 90)
    P[f"C{pfx}03"]    = (3060, y0 - 225, 90)
    P[f"C{pfx}04"]    = (3180, y0 - 225, 90)
    P[f"C{pfx}05"]    = (3300, y0 - 225, 90)
    P[f"C{pfx}06"]    = (3420, y0 - 225, 90)

    # Top AVDD cap hugging U5.32 (y0+107) -> center y0+192 (dist=85!)
    P[f"C{pfx}07"]    = (3070, y0 + 195, 0)
    # Left +3V3_A cap hugging U5.37 (3046, y0+3) -> center (2960, y0+5, 90) (dist=86!)
    P[f"C{pfx}08"]    = (2960, y0 + 5,   90)
    P[f"R{pfx}01"]    = (3340, y0 + 205, 0)
    P[f"C{pfx}09"]    = (3445, y0 + 115, 0)

    # Mode config resistors & fault LED
    P[f"R{pfx}02"]    = (2950, y0 + 305, 0)
    P[f"R{pfx}03"]    = (3090, y0 + 305, 0)
    P[f"R{pfx}04"]    = (3230, y0 + 305, 0)
    P[f"R{pfx}05"]    = (3370, y0 + 305, 0)
    P[f"R{pfx}06"]    = (3510, y0 + 305, 0)
    P[f"D{pfx}01"]    = (3510, y0 + 210, 0)

    # CSA 3-phase RC filters
    P[f"R{pfx}07"]    = (2440, y0 - 135, 0)
    P[f"C{pfx}10"]    = (2600, y0 - 135, 0)
    P[f"R{pfx}08"]    = (2440, y0 - 225, 0)
    P[f"C{pfx}11"]    = (2600, y0 - 225, 0)
    P[f"R{pfx}09"]    = (2440, y0 - 315, 0)
    P[f"C{pfx}12"]    = (2600, y0 - 315, 0)

    # Hall 4.7k pullups
    P[f"R{pfx}10"]    = (3520, y0 - 100, 90)
    P[f"R{pfx}11"]    = (3605, y0 - 100, 90)
    P[f"R{pfx}12"]    = (3605, y0 + 40,  90)

place_motor_channel("A", 2130)
place_motor_channel("B", 1380)
place_motor_channel("C", 630)

assert len(P) == len(comps), f"Count mismatch: {len(P)} vs {len(comps)}"

# Fix C16/FB1 spacing and U3 C23/C24 spacing check
HOLES = [(192, 2568), (3748, 2568), (192, 192), (3748, 192)]
HOLE_R = 122
BOARD_X0, BOARD_Y0, BOARD_X1, BOARD_Y1 = 10, 10, 3930, 2750

boxes = {}
errors = 0
for des, (cx, cy, rot) in P.items():
    w, h = comp_wh(des, rot)
    x0, y0, x1, y1 = cx - w/2, cy - h/2, cx + w/2, cy + h/2
    boxes[des] = (x0, y0, x1, y1)
    if x0 < BOARD_X0 or y0 < BOARD_Y0 or x1 > BOARD_X1 or y1 > BOARD_Y1:
        print(f"OUT OF BOARD: {des} box={[round(v,1) for v in (x0,y0,x1,y1)]}")
        errors += 1
    for hx, hy in HOLES:
        nx = max(x0, min(hx, x1))
        ny = max(y0, min(hy, y1))
        dist = math.hypot(hx - nx, hy - ny)
        if dist < HOLE_R:
            print(f"HOLE HIT: {des} dist={dist:.1f} to M3 ({hx},{hy}) box={[round(v,1) for v in (x0,y0,x1,y1)]}")
            errors += 1

names = sorted(boxes.keys())
decap_pairs = {frozenset((d, "U1")) for d in ("C4","C5","C6","C7","C8","C9","C10","C11","C12","C13","C14","C15","C16")}
decap_pairs |= {frozenset((d, "U3")) for d in ("C23","C24","C25")}
decap_pairs |= {frozenset((d, "U4")) for d in ("C27",)}
decap_pairs |= {frozenset((d, "U5")) for d in ("C102","C103","C104","C105","C106","C107","C108","C109")}
decap_pairs |= {frozenset((d, "U6")) for d in ("C202","C203","C204","C205","C206","C207","C208","C209")}
decap_pairs |= {frozenset((d, "U7")) for d in ("C302","C303","C304","C305","C306","C307","C308","C309")}

for i in range(len(names)):
    a = boxes[names[i]]
    for j in range(i+1, len(names)):
        b = boxes[names[j]]
        gx = max(b[0] - a[2], a[0] - b[2])
        gy = max(b[1] - a[3], a[1] - b[3])
        gap = max(gx, gy)
        req = 10 if frozenset((names[i], names[j])) in decap_pairs else 16
        if gap < req:
            print(f"OVERLAP/TIGHT ({gap:.1f} mil < {req}): {names[i]} {[round(v,1) for v in a]} vs {names[j]} {[round(v,1) for v in b]}")
            errors += 1

print(f"Offline pre-check errors: {errors}")
if errors > 0:
    sys.exit(1)

if "--apply" in sys.argv:
    def run(args):
        r = subprocess.run([BIN] + args, capture_output=True, text=True, encoding="utf-8", errors="replace")
        return r.returncode, r.stdout, r.stderr

    rc_l, ol, _ = run(["pcb", "list", "--project", PROJ, "--doc", PCB, "--include-bbox"])
    live_comps = {c["designator"]: c for c in json.loads(ol).get("result", {}).get("components", [])}
    patch_file = os.path.join(WORK_PCB, "_rot_patch.json")

    for idx, (des, (cx, cy, rot)) in enumerate(sorted(P.items()), 1):
        lc = live_comps[des]
        pid = lc["primitiveId"]
        cur_rot = int(round(lc.get("rotation") or 0)) % 360
        target_rot = int(rot) % 360
        rotated = False
        if cur_rot != target_rot:
            with open(patch_file, "w", encoding="utf-8") as pf:
                json.dump({"rotation": target_rot}, pf)
            rc_r, _, er = run(["pcb", "modify", "--id", pid, "--patch-file", patch_file, "--project", PROJ, "--doc", PCB])
            if rc_r != 0:
                print(f"ROT ERR {des}: {er[:150]}")
            rotated = True
        b = lc.get("bbox") or {}
        cur_cx = (b.get("minX", 0) + b.get("maxX", 0)) / 2 if b else 1e9
        cur_cy = (b.get("minY", 0) + b.get("maxY", 0)) / 2 if b else 1e9
        if rotated or abs(cur_cx - cx) > 0.5 or abs(cur_cy - cy) > 0.5:
            rc_m, _, em = run(["pcb", "modify", "--id", pid, "--center", "--x", str(cx), "--y", str(cy), "--project", PROJ, "--doc", PCB])
            if rc_m != 0:
                print(f"MOVE ERR {des}: {em[:150]}")
        if idx % 30 == 0 or idx == len(P):
            print(f"Checked/placed {idx}/{len(P)} components...")

    run(["view", "fit", "--project", PROJ, "--doc", PCB])
    print("Applied all 150 placements and fit view.")
