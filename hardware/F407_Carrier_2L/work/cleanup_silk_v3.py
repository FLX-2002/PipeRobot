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
        raise RuntimeError(f"{' '.join(args)}\n{r.stdout}\n{r.stderr}")
    return r.stdout


# 1. Remove the 4 dangling GND stub lines reported by pcb check
print("1. Removing 4 dangling GND track stubs...", flush=True)
rcli(["pcb", "track-delete", "--ids", "6e3ae495a8985ac5,43265aaebfdb6a7a,b1e090a2879bff16,6cdcd5ea52be76a3"], check=False)

# 2. Delete all stale free silkscreen strings (no CompID)
d0 = json.load(open(rf"{WORK}\pcb_v3_routed.json", encoding="utf-8"))
free_ids = [s["ID"] for s in d0.get("silk", []) if not s.get("CompID")]
print(f"2. Deleting {len(free_ids)} stale free silkscreen strings...", flush=True)
for sid in free_ids:
    rcli(["pcb", "silk-delete", "--id", sid], check=False)

# 3. Run pcb silk-align (best-effort) then dump fresh pcb_v3_aligned.json
print("3. Running pcb silk-align + fresh dump...", flush=True)
rcli(["pcb", "silk-align"], check=False)
rcli(["pcb", "dump", "--include-copper", "--out", rf"{WORK}\pcb_v3_aligned.json"])

d = json.load(open(rf"{WORK}\pcb_v3_aligned.json", encoding="utf-8"))
by_id = {c["primitiveId"]: c for c in d["components"]}
by_ref = {c["designator"]: c for c in d["components"]}

# Pad clearance boxes (14 mil margin to satisfy EasyEDA silk-over-pad with wide margin)
PAD_CLR = 14.0
pad_boxes = []
for c in d["components"]:
    for p in c["pads"]:
        hw, hh = p["width"] / 2.0 + PAD_CLR, p["height"] / 2.0 + PAD_CLR
        pad_boxes.append((p["x"] - hw, p["y"] - hh, p["x"] + hw, p["y"] + hh))


def overlaps(box, others, pad=0.0):
    x1, y1, x2, y2 = box
    if x1 < 40 or y1 < 40 or x2 > 3890 or y2 > 3890:
        return True
    for ox1, oy1, ox2, oy2 in others:
        if x1 < ox2 + pad and x2 + pad > ox1 and y1 < oy2 + pad and y2 + pad > oy1:
            return True
    return False


visible = [s for s in d["silk"] if s.get("visible") and s.get("Key") == "Designator"]


def cur_box(s):
    bb = s["BBox"]
    return (bb["MinX"], bb["MinY"], bb["MaxX"], bb["MaxY"])


fixed_boxes = []
to_move = []
for s in visible:
    bb = cur_box(s)
    w, h = bb[2] - bb[0], bb[3] - bb[1]
    if w <= 0 or h <= 0:
        to_move.append(s)
        continue
    if s.get("Rotation", 0) == 0 and not s.get("Mirror") and not s.get("Reverse") and not overlaps(bb, pad_boxes) and not overlaps(bb, fixed_boxes, 6.0):
        fixed_boxes.append(bb)
    else:
        to_move.append(s)

print(f"4. Designators: {len(fixed_boxes)} clean, {len(to_move)} to reposition", flush=True)

moves = []
for s in to_move:
    comp = by_id.get(s.get("CompID"))
    cx, cy = (comp["x"], comp["y"]) if comp else (s["X"], s["Y"])
    bb = cur_box(s)
    orig_w = max(45.0, bb[2] - bb[0])
    orig_h = max(35.0, bb[3] - bb[1])
    placed = False
    for fs, lw, scale in [(s.get("FontSize", 45), s.get("lineWidth", 6), 1.0), (32, 5, 34.0 / max(45.0, s.get("FontSize", 45)))]:
        w, h = orig_w * scale + 6.0, orig_h * scale + 6.0
        best = None
        for rad in range(25, 700, 15):
            for ang_deg in range(0, 360, 15):
                ang = math.radians(ang_deg)
                tx = round(cx + rad * math.cos(ang) - w / 2.0, 1)
                ty = round(cy + rad * math.sin(ang) - h / 2.0, 1)
                cand = (tx, ty, tx + w, ty + h)
                if not overlaps(cand, pad_boxes) and not overlaps(cand, fixed_boxes, 8.0):
                    best = (tx, ty, fs, lw, cand)
                    break
            if best:
                break
        if best:
            tx, ty, fs, lw, cand = best
            fixed_boxes.append(cand)
            moves.append((s["ID"], s["Text"], tx, ty, fs, lw, fs != s.get("FontSize") or lw != s.get("lineWidth")))
            placed = True
            break
    if not placed:
        raise RuntimeError(f"Could not place silk for {s['Text']} near ({cx},{cy})")

# Clean Top silkscreen board title & connector markings matching updated v3 layout
LABELS = [
    ("PipeRobot_F407_Carrier_2L", 880, 2200, 48, 6),
    ("24V IN", 3160, 3580, 42, 6),
    ("FUSE",   3460, 2940, 40, 6),
    ("UART",   420,  860,  40, 6),
    ("CAN",    1060, 860,  40, 6),
    ("HALL A", 370,  430,  40, 6),
    ("HALL B", 950,  430,  40, 6),
    ("HALL C", 1530, 430,  40, 6),
    ("ENC D",  2475, 3430, 40, 6),
    ("DRV D",  2100, 2480, 40, 6),
    ("DRV A",  2100, 1850, 40, 6),
    ("DRV B",  2100, 1220, 40, 6),
    ("DRV C",  2100, 590,  40, 6),
    ("PWR D",  3480, 2600, 38, 6),
    ("PWR A",  3480, 1980, 38, 6),
    ("PWR B",  3480, 1360, 38, 6),
    ("PWR C",  3480, 740,  38, 6),
]

add_labels = []
for text, ax, ay, fs, lw in LABELS:
    est_w = len(text) * fs * 0.68 + 14.0
    est_h = fs + 12.0
    found = None
    for rad in range(0, 900, 20):
        angles = [0] if rad == 0 else range(0, 360, 20)
        for ang_deg in angles:
            ang = math.radians(ang_deg)
            tx = round(ax + rad * math.cos(ang) - est_w / 2.0, 1)
            ty = round(ay + rad * math.sin(ang) - est_h / 2.0, 1)
            cand = (tx, ty, tx + est_w, ty + est_h)
            if not overlaps(cand, pad_boxes) and not overlaps(cand, fixed_boxes, 8.0):
                found = (text, tx, ty, fs, lw, cand)
                break
        if found:
            break
    if not found:
        raise RuntimeError(f"Could not place label {text}")
    fixed_boxes.append(found[5])
    add_labels.append(found[:5])

print(f"5. Applying {len(moves)} designator moves + {len(add_labels)} connector/board labels...", flush=True)
for sid, name, tx, ty, fs, lw, restyle in moves:
    args = ["pcb", "silk-set", "--ids", sid, "--x", str(tx), "--y", str(ty), "--rotation", "0", "--mirror=false", "--reverse=false"]
    if restyle:
        args += ["--font-size", str(fs), "--line-width", str(lw)]
    rcli(args)

for text, tx, ty, fs, lw in add_labels:
    rcli(["pcb", "silk-add", "--text", text, "--x", str(tx), "--y", str(ty), "--layer", "3", "--font-size", str(fs), "--line-width", str(lw)])

rcli(["pcb", "pour-rebuild"])
rcli(["pcb", "save"])
rcli(["doc", "reload"])
print("6. Running final pcb drc and pcb check...", flush=True)
drc = json.loads(rcli(["pcb", "drc"], check=False))["result"]
print(f"FINAL DRC: passed={drc['passed']}, violations={len(drc['violations'])}")
chk = rcli(["pcb", "check"], check=False)
for ln in chk.splitlines():
    if ln.startswith("pcb check:") or "ERROR=" in ln or "dangling" in ln or "silk-over-pad" in ln or "silk-off-board" in ln or "silkFlipped" in ln:
        print("CHK:", ln[:180])
