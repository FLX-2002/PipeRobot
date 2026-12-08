import json, math, subprocess, sys

d = json.load(open(r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\pcb_drc_clean.json", encoding="utf-8"))
by_id = {c["primitiveId"]: c for c in d["components"]}
by_ref = {c["designator"]: c for c in d["components"]}

# Build pad clearance boxes (8 mil margin)
PAD_CLR = 8.0
pad_boxes = []
for c in d["components"]:
    for p in c["pads"]:
        hw, hh = p["width"] / 2.0 + PAD_CLR, p["height"] / 2.0 + PAD_CLR
        pad_boxes.append((p["x"] - hw, p["y"] - hh, p["x"] + hw, p["y"] + hh))

def overlaps(box, others, pad=0.0):
    x1, y1, x2, y2 = box
    if x1 < 30 or y1 < 30 or x2 > 3900 or y2 > 3900:
        return True
    for ox1, oy1, ox2, oy2 in others:
        if x1 < ox2 + pad and x2 + pad > ox1 and y1 < oy2 + pad and y2 + pad > oy1:
            return True
    return False

visible = [s for s in d["silk"] if s.get("visible") and s.get("Key") == "Designator"]

def cur_box(s):
    bb = s["BBox"]
    return (bb["MinX"], bb["MinY"], bb["MaxX"], bb["MaxY"])

# Keep non-overlapping upright designators fixed first
fixed_boxes = []
to_move = []
for s in visible:
    bb = cur_box(s)
    w, h = bb[2] - bb[0], bb[3] - bb[1]
    if w <= 0 or h <= 0:
        to_move.append(s)
        continue
    if s.get("Rotation", 0) == 0 and not s.get("Mirror") and not s.get("Reverse") and not overlaps(bb, pad_boxes) and not overlaps(bb, fixed_boxes, 4.0):
        fixed_boxes.append(bb)
    else:
        to_move.append(s)

print(f"Designators: {len(fixed_boxes)} clean, {len(to_move)} to reposition")

moves = []
for s in to_move:
    comp = by_id.get(s.get("CompID"))
    cx, cy = (comp["x"], comp["y"]) if comp else (s["X"], s["Y"])
    bb = cur_box(s)
    orig_w = max(40.0, bb[2] - bb[0])
    orig_h = max(35.0, bb[3] - bb[1])

    placed = False
    for fs, lw, scale in [(s.get("FontSize", 45), s.get("lineWidth", 6), 1.0), (32, 5, 34.0 / max(40.0, s.get("FontSize", 45)))]:
        w, h = orig_w * scale + 4.0, orig_h * scale + 4.0
        # Spiral search around component center
        best = None
        for rad in range(20, 600, 15):
            for ang_deg in range(0, 360, 15):
                ang = math.radians(ang_deg)
                # Candidate positions where bbox center is at (cx + rad*cos, cy + rad*sin)
                tx = round(cx + rad * math.cos(ang) - w / 2.0, 1)
                ty = round(cy + rad * math.sin(ang) - h / 2.0, 1)
                cand = (tx, ty, tx + w, ty + h)
                if not overlaps(cand, pad_boxes) and not overlaps(cand, fixed_boxes, 6.0):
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

# Plan clean Top silkscreen board title & connector markings
LABELS = [
    ("PipeRobot_F407_Carrier_2L", 950, 2200, 48, 6),
    ("24V IN", 3580, 3150, 42, 6),
    ("UART",   420,  860,  40, 6),
    ("CAN",    1060, 860,  40, 6),
    ("HALL A", 370,  430,  40, 6),
    ("HALL B", 950,  430,  40, 6),
    ("HALL C", 1530, 430,  40, 6),
    ("ENC D",  2375, 3360, 40, 6),
    ("DRV A",  2750, 3050, 40, 6),
    ("DRV B",  2750, 1950, 40, 6),
    ("DRV C",  2750, 840,  40, 6),
    ("DRV D",  1920, 920,  40, 6),
]

add_labels = []
for text, ax, ay, fs, lw in LABELS:
    est_w = len(text) * fs * 0.65 + 10.0
    est_h = fs + 8.0
    found = None
    for rad in range(0, 900, 20):
        angles = [0] if rad == 0 else range(0, 360, 20)
        for ang_deg in angles:
            ang = math.radians(ang_deg)
            tx = round(ax + rad * math.cos(ang) - est_w / 2.0, 1)
            ty = round(ay + rad * math.sin(ang) - est_h / 2.0, 1)
            cand = (tx, ty, tx + est_w, ty + est_h)
            if not overlaps(cand, pad_boxes) and not overlaps(cand, fixed_boxes, 6.0):
                found = (text, tx, ty, fs, lw, cand)
                break
        if found:
            break
    if not found:
        raise RuntimeError(f"Could not place label {text}")
    fixed_boxes.append(found[5])
    add_labels.append(found[:5])

print(f"Planned {len(moves)} designator adjustments + {len(add_labels)} new board/connector labels")

if "--apply" in sys.argv:
    EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
    WIN = sys.argv[sys.argv.index("--apply") + 1]
    PCB = "86cbf146df172191"
    def rcli(args, check=True):
        r = subprocess.run([EXE] + args + ["--window", WIN, "--doc", PCB], capture_output=True, text=True, encoding="utf-8", errors="replace")
        if check and r.returncode != 0:
            raise RuntimeError(f"{' '.join(args)}\n{r.stdout}\n{r.stderr}")
        return r.stdout

    # 1. Remove the 2 dead-end GND stub tails reported by pcb check
    rcli(["pcb", "track-delete", "--ids", "f69f782a61b994ae,6af309610a96645f"], check=False)

    # 2. Reposition designators
    for sid, name, tx, ty, fs, lw, restyle in moves:
        args = ["pcb", "silk-set", "--ids", sid, "--x", str(tx), "--y", str(ty), "--rotation", "0", "--mirror=false", "--reverse=false"]
        if restyle:
            args += ["--font-size", str(fs), "--line-width", str(lw)]
        rcli(args)

    # 3. Add board title & connector labels
    for text, tx, ty, fs, lw in add_labels:
        rcli(["pcb", "silk-add", "--text", text, "--x", str(tx), "--y", str(ty), "--layer", "3", "--font-size", str(fs), "--line-width", str(lw)])

    rcli(["pcb", "pour-rebuild"])
    rcli(["pcb", "save"])
    rcli(["doc", "reload"])
    print("Applied silkscreen cleanup + board labels + rebuilt pours + saved/reloaded!")
