import json
import math
import subprocess
import sys

WORK = r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work"
EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
PROJ = "55b4d46b5afa4e7f81e35e14e34f89f7"
DOC = "86cbf146df172191"

PAD_CLR = 14.0
SILK_GAP = 8.0
EDGE_MIN = 25.0
EDGE_MAX = 3905.0

LABELS = [
    ("PipeRobot_F407_Carrier_2L", 1400.0, 2600.0, 60, 8),
    ("24V IN", 3665.0, 1540.0, 45, 6),
    ("FUSE", 2985.0, 1310.0, 45, 6),
    ("ENC D", 2150.0, 1340.0, 45, 6),
    ("DRV A", 1960.0, 3550.0, 45, 6),
    ("DRV B", 3090.0, 3550.0, 45, 6),
    ("DRV C", 1960.0, 2370.0, 45, 6),
    ("DRV D", 3090.0, 2370.0, 45, 6),
    ("PWR A", 2030.0, 220.0, 42, 6),
    ("PWR B", 2570.0, 220.0, 42, 6),
    ("PWR C", 3110.0, 220.0, 42, 6),
    ("PWR D", 3650.0, 220.0, 42, 6),
    ("HALL A", 275.0, 270.0, 42, 6),
    ("HALL B", 855.0, 270.0, 42, 6),
    ("HALL C", 1435.0, 270.0, 42, 6),
    ("UART", 545.0, 780.0, 45, 6),
    ("CAN", 1185.0, 780.0, 45, 6),
]


def cli(args, check=True):
    cmd = [EXE] + args + ["--project", PROJ, "--doc", DOC]
    res = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8")
    if check and res.returncode != 0:
        raise RuntimeError(f"CLI failed ({' '.join(cmd)}): {res.stdout}\n{res.stderr}")
    return res.stdout


def pad_box(p):
    w = float(p.get("width") or p.get("holeRadius", 15) * 2 or 30)
    h = float(p.get("height") or p.get("holeRadius", 15) * 2 or 30)
    rot = abs(float(p.get("rotation") or 0)) % 180
    if 45 < rot < 135:
        w, h = h, w
    x, y = float(p["x"]), float(p["y"])
    return (x - w / 2.0 - PAD_CLR, y - h / 2.0 - PAD_CLR, x + w / 2.0 + PAD_CLR, y + h / 2.0 + PAD_CLR)


def overlaps(b1, b2, pad=0.0):
    return not (b1[2] + pad <= b2[0] or b2[2] + pad <= b1[0] or b1[3] + pad <= b2[1] or b2[3] + pad <= b1[1])


def in_bounds(b):
    return b[0] >= EDGE_MIN and b[1] >= EDGE_MIN and b[2] <= EDGE_MAX and b[3] <= EDGE_MAX


def est_text_size(t):
    txt = t.get("text") or "X"
    fs = float(t.get("fontSize") or 40)
    w = max(fs, len(txt) * fs * 0.62)
    h = fs * 1.1
    bb = t.get("bbox") or {}
    bw = float(bb.get("maxX", 0)) - float(bb.get("minX", 0))
    bh = float(bb.get("maxY", 0)) - float(bb.get("minY", 0))
    if bw > 5 and bh > 5:
        if t.get("rotation", 0) in (90, -90, 270, -270):
            return bh, bw
        return bw, bh
    return w, h


def find_free_box(cx, cy, w, h, pad_boxes, placed_boxes, max_r=600):
    # Spiral scan around (cx, cy) on 15-mil grid
    candidates = []
    step = 15
    for r in range(0, max_r + step, step):
        for dx in range(-r, r + 1, step):
            for dy in (-r, r) if abs(dx) < r else range(-r, r + 1, step):
                bx = cx + dx - w / 2.0
                by = cy + dy - h / 2.0
                box = (bx, by, bx + w, by + h)
                if not in_bounds(box):
                    continue
                if any(overlaps(box, pb) for pb in pad_boxes):
                    continue
                if any(overlaps(box, ob, SILK_GAP) for ob in placed_boxes):
                    continue
                return (bx, by, box)
    return None


def main():
    board = json.load(open(rf"{WORK}\pcb_v4_drc0.json", encoding="utf-8"))
    pad_boxes = []
    comp_centers = {}
    for c in board["components"]:
        comp_centers[c["primitiveId"]] = (float(c["x"]), float(c["y"]))
        for p in c["pads"]:
            pad_boxes.append(pad_box(p))

    # 1. Remove any stale free strings
    slist = json.loads(cli(["pcb", "silk-list"]))["result"]["texts"]
    free_strs = [t for t in slist if t.get("kind") == "string"]
    for t in free_strs:
        print(f"Deleting old free string: {t['text']} ({t['primitiveId']})")
        cli(["pcb", "silk-delete", "--id", t["primitiveId"]])

    # 2. Align component designators natively first
    print("Running pcb silk-align...", flush=True)
    cli(["pcb", "silk-align"], check=False)

    # 3. Normalize rotation=0, mirror=false, reverse=false on any flipped/rotated designators
    slist = json.loads(cli(["pcb", "silk-list"]))["result"]["texts"]
    designators = [t for t in slist if t.get("kind") == "attribute" and t.get("key") == "Designator" and t.get("visible")]
    to_upright = [
        t["primitiveId"] for t in designators
        if t.get("mirror") or t.get("reverse") or (float(t.get("rotation") or 0) % 360) not in (0.0,)
    ]
    if to_upright:
        print(f"Normalizing {len(to_upright)} rotated/flipped designators to upright rot=0...", flush=True)
        for i in range(0, len(to_upright), 40):
            cli(["pcb", "silk-set", "--ids", ",".join(to_upright[i:i + 40]), "--rotation", "0", "--mirror=false", "--reverse=false"])

    # Refresh silk list after normalization
    slist = json.loads(cli(["pcb", "silk-list"]))["result"]["texts"]
    designators = [t for t in slist if t.get("kind") == "attribute" and t.get("key") == "Designator" and t.get("visible")]

    # Check collisions & board bounds
    placed_boxes = []
    need_move = []
    for t in designators:
        bb = t.get("bbox") or {}
        box = (float(bb["minX"]), float(bb["minY"]), float(bb["maxX"]), float(bb["maxY"]))
        bad = (not in_bounds(box)) or any(overlaps(box, pb) for pb in pad_boxes) or any(overlaps(box, ob, SILK_GAP) for ob in placed_boxes)
        if bad:
            need_move.append(t)
        else:
            placed_boxes.append(box)

    print(f"Designators clean as-is: {len(placed_boxes)}/{len(designators)}, moving {len(need_move)}...", flush=True)
    for t in need_move:
        w, h = est_text_size(t)
        cx, cy = comp_centers.get(t.get("componentId"), (float(t["x"]), float(t["y"])))
        spot = find_free_box(cx, cy, w, h, pad_boxes, placed_boxes, max_r=650)
        if spot is None:
            print(f"  WARN: could not find free box for {t['text']}, keeping at ({cx}, {cy})")
            continue
        nx, ny, nbox = spot
        cli(["pcb", "silk-set", "--ids", t["primitiveId"], "--x", str(round(nx, 1)), "--y", str(round(ny, 1)), "--rotation", "0", "--mirror=false", "--reverse=false"])
        placed_boxes.append(nbox)
        print(f"  Moved {t['text']} -> ({nx:.1f}, {ny:.1f})")

    # 4. Add Top silkscreen port & board labels in verified collision-free positions
    print(f"Adding {len(LABELS)} Top silkscreen labels...", flush=True)
    for txt, cx, cy, fs, lw in LABELS:
        w = max(fs, len(txt) * fs * 0.62)
        h = fs * 1.1
        spot = find_free_box(cx, cy, w, h, pad_boxes, placed_boxes, max_r=900)
        if spot is None:
            print(f"  SKIP label '{txt}': no collision-free spot near ({cx}, {cy})")
            continue
        nx, ny, nbox = spot
        res = json.loads(cli(["pcb", "silk-add", "--text", txt, "--x", str(round(nx, 1)), "--y", str(round(ny, 1)), "--layer", "3", "--font-size", str(fs), "--line-width", str(lw)]))
        bb = res.get("result", {}).get("bbox")
        if bb:
            placed_boxes.append((float(bb["minX"]), float(bb["minY"]), float(bb["maxX"]), float(bb["maxY"])))
        else:
            placed_boxes.append(nbox)
        print(f"  Added '{txt}' @ ({nx:.1f}, {ny:.1f})")

    # 5. Rebuild pours, save (verify saved=True), dump pcb_v4_routed.json, run DRC & check
    print("Rebuilding pours & saving...", flush=True)
    cli(["pcb", "pour-rebuild"])
    sv = json.loads(cli(["pcb", "save"]))["result"]
    print("Save result:", sv)
    if not sv.get("saved"):
        raise RuntimeError(f"Save failed: {sv}")

    cli(["pcb", "dump", "--include-copper", "--out", rf"{WORK}\pcb_v4_routed.json"])
    drc = json.loads(cli(["pcb", "drc"]))["result"]
    print(f"DRC: passed={drc['passed']}, violations={[(g['name'], g.get('count')) for g in drc['violations']]}")

    chk_raw = json.loads(cli(["pcb", "check", "--json"]))
    chk = chk_raw.get("result", chk_raw)
    s = chk.get("summary", {})
    print(
        f"CHECK SUMMARY: danglingEnds={s.get('danglingEnds')}, silkOverPad={s.get('silkOverPad')}, "
        f"silkOffBoard={s.get('silkOffBoard')}, silkscreenFlipped={s.get('silkscreenFlipped')}"
    )
    if s.get("danglingEnds") or s.get("silkOverPad") or s.get("silkOffBoard") or s.get("silkscreenFlipped"):
        for f in chk.get("findings", []):
            if f.get("type") in ("dangling-end", "silk-over-pad", "silk-off-board", "silkscreen-flipped"):
                print(" ", f.get("type"), f.get("primitives"), f.get("message"), f.get("at"))


if __name__ == "__main__":
    main()
