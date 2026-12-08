import json
import math
import subprocess
import sys

EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
DOC = "86cbf146df172191"
BOARD_MAX = 3930.0

DRV_LOCAL_X = (-540.75, 540.75)   # 1081.5 mil = 27.47 mm
DRV_LOCAL_Y = (-920.28, 140.75)   # 1061.0 mil = 26.95 mm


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


def rotated_pads(c, nx, ny, nrot):
    ox, oy = c["x"], c["y"]
    dr = math.radians(nrot - c["rotation"])
    cd, sd = math.cos(dr), math.sin(dr)
    out = []
    for p in c.get("pads", []):
        px, py = p["x"] - ox, p["y"] - oy
        out.append((nx + px * cd - py * sd, ny + px * sd + py * cd))
    return out


def drv_3d_bbox(nx, ny, rot_deg):
    rad = math.radians(rot_deg)
    cd, sd = math.cos(rad), math.sin(rad)
    corners = [
        (DRV_LOCAL_X[0], DRV_LOCAL_Y[0]),
        (DRV_LOCAL_X[1], DRV_LOCAL_Y[0]),
        (DRV_LOCAL_X[0], DRV_LOCAL_Y[1]),
        (DRV_LOCAL_X[1], DRV_LOCAL_Y[1]),
    ]
    xs = [nx + x * cd - y * sd for x, y in corners]
    ys = [ny + x * sd + y * cd for x, y in corners]
    return (min(xs), min(ys), max(xs), max(ys))


def rect_gap(a, b):
    dx = max(a[0] - b[2], b[0] - a[2], 0.0)
    dy = max(a[1] - b[3], b[1] - a[3], 0.0)
    if dx == 0.0 and dy == 0.0:
        return -min(min(a[2], b[2]) - max(a[0], b[0]), min(a[3], b[3]) - max(a[1], b[1]))
    return math.hypot(dx, dy)


def build_moves(components):
    by_ref = {c["designator"]: c for c in components}
    p = {
        # 2x2 SimpleFOCMini-v2 Matrix (rot=90)
        "J_DRV_A": (1960.0, 3550.0, 90.0),
        "J_DRV_B": (3090.0, 3550.0, 90.0),
        "J_DRV_C": (1960.0, 2370.0, 90.0),
        "J_DRV_D": (3090.0, 2370.0, 90.0),

        # Middle-Right Power & Encoder Strip
        "J_ENC_D":  (2150.0, 1340.0, 0.0),
        "F1":       (2985.0, 1310.0, 0.0),
        "D_TVS":    (3080.0, 1650.0, 0.0),
        "J_PWR_IN": (3665.0, 1540.0, -90.0),

        # Aligned Lower-Right A-B-C-D Power & Bulk Caps (540 mil pitch)
        "C_DRV_A": (2030.0, 805.0, 180.0),
        "C_DRV_B": (2570.0, 805.0, 180.0),
        "C_DRV_C": (3110.0, 805.0, 180.0),
        "C_DRV_D": (3650.0, 805.0, 180.0),

        "J_PWR_A": (2030.0, 220.0, 0.0),
        "J_PWR_B": (2570.0, 220.0, 0.0),
        "J_PWR_C": (3110.0, 220.0, 0.0),
        "J_PWR_D": (3650.0, 220.0, 0.0),

        # Bottom-Left Micro-Clearance Polish (>= 22 mil everywhere)
        "U_CAN": (180.0, 765.0, 0.0),
        "C_CAN": (180.0, 558.0, 0.0),
    }
    for ch in ("A", "B", "C"):
        for idx in (1, 2, 3):
            ref = f"R_PU{idx}_{ch}"
            c = by_ref[ref]
            p[ref] = (c["x"], 425.0, c["rotation"])
    return p


def verify(components, moves):
    by_ref = {c["designator"]: c for c in components}
    boxes = {}
    pad_oob = []
    bbox_oob = []
    for ref, c in by_ref.items():
        nx, ny, nrot = moves.get(ref, (c["x"], c["y"], c["rotation"]))
        bb = rotated_bbox(c, nx, ny, nrot)
        boxes[ref] = bb
        if ref != "J_PWR_IN":
            if bb[0] < 10.0 or bb[1] < 10.0 or bb[2] > BOARD_MAX - 10.0 or bb[3] > BOARD_MAX - 10.0:
                bbox_oob.append((ref, [round(v, 1) for v in bb]))
        for px, py in rotated_pads(c, nx, ny, nrot):
            if px < 15.0 or py < 15.0 or px > BOARD_MAX - 15.0 or py > BOARD_MAX - 15.0:
                pad_oob.append((ref, round(px, 1), round(py, 1)))

    refs = sorted(boxes)
    tight_2d = []
    min_2d = 9999.0
    min_2d_pair = None
    for i in range(len(refs)):
        for j in range(i + 1, len(refs)):
            ra, rb = refs[i], refs[j]
            if {ra, rb} in ({"H_A1", "H_A2"}, {"H_B1", "H_B2"}):
                continue
            g = rect_gap(boxes[ra], boxes[rb])
            if g < min_2d:
                min_2d = g
                min_2d_pair = (ra, rb)
            if g < 20.0:
                tight_2d.append((ra, rb, round(g, 1)))

    drv_refs = ["J_DRV_A", "J_DRV_B", "J_DRV_C", "J_DRV_D"]
    drv_3d = {}
    for r in drv_refs:
        nx, ny, nrot = moves.get(r, (by_ref[r]["x"], by_ref[r]["y"], by_ref[r]["rotation"]))
        drv_3d[r] = drv_3d_bbox(nx, ny, nrot)

    drv_drv = []
    min_dd = 9999.0
    for i in range(len(drv_refs)):
        for j in range(i + 1, len(drv_refs)):
            ra, rb = drv_refs[i], drv_refs[j]
            g = rect_gap(drv_3d[ra], drv_3d[rb])
            min_dd = min(min_dd, g)
            if g < 20.0:
                drv_drv.append((ra, rb, round(g, 1)))

    drv_other = []
    min_do = 9999.0
    min_do_pair = None
    for dref, dbb in drv_3d.items():
        for oref, obb in boxes.items():
            if oref == dref:
                continue
            g = rect_gap(dbb, obb)
            if g < min_do:
                min_do = g
                min_do_pair = (dref, oref)
            if g < 20.0:
                drv_other.append((dref, oref, round(g, 1)))

    print("=== VERIFICATION ===")
    print(f"Total comps: {len(by_ref)}, moves: {len(moves)}")
    print(f"Pad OOB (<15 mil): {pad_oob}")
    print(f"BBox OOB (<10 mil, excl J_PWR_IN right edge): {bbox_oob}")
    print(f"2D tight/overlap (<20 mil): {tight_2d} | min_2d={min_2d:.1f} mil ({min_2d_pair})")
    for r in drv_refs:
        bb = drv_3d[r]
        print(f"  3D {r}: X=[{bb[0]:.1f}..{bb[2]:.1f}] Y=[{bb[1]:.1f}..{bb[3]:.1f}]")
    print(f"3D Driver-Driver (<20 mil): {drv_drv} | min={min_dd:.1f} mil")
    print(f"3D Driver-Other (<20 mil): {drv_other} | min={min_do:.1f} mil ({min_do_pair})")

    return not (pad_oob or bbox_oob or tight_2d or drv_drv or drv_other)


def run_cli(win, args):
    r = subprocess.run([EXE] + args + ["--window", win, "--doc", DOC],
                       capture_output=True, text=True, encoding="utf-8", errors="replace")
    return r.returncode, r.stdout, r.stderr


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else "--verify"
    snap = sys.argv[2] if len(sys.argv) > 2 else r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\pcb_v4_user_rough.json"
    with open(snap, "r", encoding="utf-8") as f:
        comps = json.load(f)["components"]
    moves = build_moves(comps)
    ok = verify(comps, moves)
    if mode != "--apply":
        sys.exit(0 if ok else 1)
    if not ok:
        print("ABORT: verification failed")
        sys.exit(2)

    p = subprocess.run([EXE, "health"], capture_output=True, text=True, encoding="utf-8", errors="replace")
    wins = json.loads(p.stdout)["found"]["raw"]["windows"]
    if not wins:
        print("NO WINDOW CONNECTED")
        sys.exit(1)
    win = wins[0]["windowId"]
    if wins[0].get("context", {}).get("documentUuid") != DOC:
        run_cli(win, ["doc", "switch", DOC])

    by_ref = {c["designator"]: c for c in comps}
    moved = 0
    for ref, (nx, ny, nrot) in moves.items():
        c = by_ref[ref]
        if (abs(c["x"] - nx) < 0.05 and abs(c["y"] - ny) < 0.05
                and abs(((c["rotation"] - nrot + 180) % 360) - 180) < 0.05):
            continue
        patch = json.dumps({"x": nx, "y": ny, "rotation": nrot})
        rc, o, e = run_cli(win, ["pcb", "modify", "--id", c["primitiveId"], "--patch", patch])
        if rc != 0:
            print(f"MODIFY FAILED {ref}: {o} {e}")
            sys.exit(1)
        moved += 1

    rc, o, e = run_cli(win, ["pcb", "save"])
    print("Save:", rc, json.loads(o).get("result") if rc == 0 else o[:200])
    out_opt = r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\pcb_v4_opt.json"
    rc, o, e = run_cli(win, ["pcb", "dump", "--include-copper", "--out", out_opt])
    print("Dump opt:", rc, "moved=", moved)
    if rc != 0:
        sys.exit(1)
    with open(out_opt, "r", encoding="utf-8") as f:
        comps2 = json.load(f)["components"]
    if not verify(comps2, build_moves(comps2)):
        sys.exit(2)


if __name__ == "__main__":
    main()
