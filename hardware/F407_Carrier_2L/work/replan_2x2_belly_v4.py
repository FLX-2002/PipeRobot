import json
import math
import subprocess
import sys
from pathlib import Path

EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
WIN = "ec59598e-7f4a-4540-990a-0fef1b44e4b0"
PCB_UUID = "86cbf146df172191"
BOARD_MAX = 3930.0
MIL_PER_MM = 1000.0 / 25.4

# SimpleFOCMini-v2.step measured bounds relative to H1 header origin:
#   STEP Board X = [-25.47, +2.00] mm (H1 at -11.56 -> local X in [-13.735, +13.735] mm)
#   STEP Board Y = [-4.60, +22.36] mm (H1 at +18.80 -> offsetY = -9.9 mm -> local Y in [-23.375, +3.575] mm)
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
        ix = min(a[2], b[2]) - max(a[0], b[0])
        iy = min(a[3], b[3]) - max(a[1], b[1])
        return -min(ix, iy)
    return math.hypot(dx, dy)


def build_plan():
    p = {}

    # 1. Right-half 2x2 SimpleFOC Mini V2 matrix (rot=90 deg CCW -> body extends +X RIGHT)
    #    Left col inside board: X=1890 -> 3D X=[1749.3, 2810.3] (40.9 mil clear of H_B1 maxX=1708.4)
    #    Right col near right edge (SimpleFOCMini overhangs right): X=3720 -> pads inside board, 3D X=[3579.3, 4640.3]
    #    Top row Y=2480 -> 3D Y=[1939.3, 3020.8]
    #    Bot row Y=1350 -> 3D Y=[809.3, 1890.8] (48.5 mil row gap)
    p["J_DRV_D"] = (1890.0, 2480.0, 90.0)
    p["J_DRV_B"] = (1890.0, 1350.0, 90.0)
    p["J_DRV_A"] = (3720.0, 2480.0, 90.0)
    p["J_DRV_C"] = (3720.0, 1350.0, 90.0)

    # 2. Top-Right strip (clear above 2x2 top Y=3020.8)
    p["J_PWR_IN"] = (3605.0, 3315.0, 270.0) # Flush on right edge facing right/outward
    p["F1"]       = (3060.0, 3780.0, 0.0)   # 24V fuse holder top-right
    p["D_TVS"]    = (3150.0, 3420.0, 0.0)   # SMBJ26A TVS below F1 & left of J_PWR_IN
    p["J_ENC_D"]  = (2200.0, 3700.0, 0.0)   # 10P Moons encoder header

    # 3. Spacious middle vertical corridor (X=3195, ~4.6 mm clear of both driver columns)
    #    + Bottom-Right strip (J_PWR_* at Y=220 with >10 mm clear wiring corridor below DRV_B/C)
    p["C_DRV_D"] = (3195.0, 2790.0, 180.0)
    p["C_DRV_A"] = (3195.0, 2240.0, 180.0)
    p["C_DRV_B"] = (3195.0, 1690.0, 180.0)
    p["C_DRV_C"] = (3195.0, 1140.0, 180.0)

    p["J_PWR_D"] = (2030.0, 220.0, 0.0)
    p["J_PWR_B"] = (2570.0, 220.0, 0.0)
    p["J_PWR_A"] = (3110.0, 220.0, 0.0)
    p["J_PWR_C"] = (3650.0, 220.0, 0.0)

    # 4. Core-Board Belly SMDs (X=275..1453, Y=1020..3850, height <= 3.5 mm)
    #    4A. Top Belly: 24V -> +5V Buck + OR-ing diode + 5V_MCU decoupling (Y=3100..3840)
    #        VM_24V enters from right (X~1400, Y~3250..3500); +5V_MCU exits right at Y=3791 into H_B2!
    p["D_OR"]        = (1375.0, 3760.0, 90.0)   # Close to H_B2 +5V_MCU pin (1553, 3791)
    p["C_5V_MCU"]    = (1375.0, 3510.0, 90.0)
    p["C_BUCK_OUT1"] = (1185.0, 3760.0, 90.0)
    p["C_BUCK_OUT2"] = (1055.0, 3760.0, 90.0)
    p["C_BUCK_OUT3"] = (935.0,  3760.0, 90.0)
    p["R_FB1"]       = (770.0,  3810.0, 0.0)
    p["R_FB2"]       = (770.0,  3695.0, 0.0)
    p["R_COMP"]      = (570.0,  3810.0, 0.0)
    p["C_COMP"]      = (375.0,  3810.0, 0.0)
    p["C_HF"]        = (460.0,  3660.0, 0.0)
    p["L_BUCK"]      = (780.0,  3440.0, 180.0)  # MWSA0603S 3.0mm height, tight SW node to U_BUCK
    p["U_BUCK"]      = (1140.0, 3360.0, 0.0)    # SCT2630ASTER SOIC-8
    p["C_BOOT"]      = (1140.0, 3570.0, 0.0)
    p["C_BUCK_IN1"]  = (1375.0, 3260.0, 90.0)
    p["C_BUCK_IN2"]  = (1170.0, 3120.0, 0.0)
    p["C_BUCK_IN3"]  = (950.0,  3120.0, 0.0)
    p["R_EN"]        = (720.0,  3120.0, 0.0)
    p["R_RT"]        = (510.0,  3120.0, 0.0)

    #    4B. Upper-Mid Belly: Differential Encoder Receiver + 120R Terminations (Y=2550..2980)
    p["U_ENC"]   = (700.0,  2770.0, 90.0)
    p["C_ENC"]   = (420.0,  2770.0, 90.0)
    p["R_ENC_A"] = (1180.0, 2890.0, 0.0)
    p["R_ENC_B"] = (1180.0, 2750.0, 0.0)
    p["R_ENC_I"] = (1180.0, 2610.0, 0.0)

    #    4C. Lower-Mid Belly: 4x Current Sense RC + Enable Pulldown rows (Y=1360..2360)
    #        7 cols per row: R_CS1, C_CS1, R_CS2, C_CS2, R_CS3, C_CS3, R_EN
    row_ys = {"D": 2270.0, "A": 1990.0, "B": 1710.0, "C": 1430.0}
    col_xs = [360.0, 480.0, 640.0, 760.0, 920.0, 1040.0, 1210.0]
    for ch, ry in row_ys.items():
        p[f"R_CS1_{ch}"] = (col_xs[0], ry, 90.0)
        p[f"C_CS1_{ch}"] = (col_xs[1], ry, 90.0)
        p[f"R_CS2_{ch}"] = (col_xs[2], ry, 90.0)
        p[f"C_CS2_{ch}"] = (col_xs[3], ry, 90.0)
        p[f"R_CS3_{ch}"] = (col_xs[4], ry, 90.0)
        p[f"C_CS3_{ch}"] = (col_xs[5], ry, 90.0)
        p[f"R_EN_{ch}"]  = (col_xs[6], ry, 90.0)

    #    4D. Bottom-Right Belly: 24V Bus Voltage Sense near H_B2 VM_SENSE (Y=991)
    p["R_VS1"] = (1320.0, 1200.0, 0.0)
    p["R_VS2"] = (1320.0, 1085.0, 0.0)
    p["C_VS"]  = (1100.0, 1140.0, 0.0)

    return p


def verify_plan(components, plan):
    by_ref = {c["designator"]: c for c in components}
    headers = {"H_A1", "H_A2", "H_B1", "H_B2"}
    tall_forbidden_in_belly = {
        "C_DRV_A", "C_DRV_B", "C_DRV_C", "C_DRV_D",
        "J_PWR_A", "J_PWR_B", "J_PWR_C", "J_PWR_D",
        "J_PWR_IN", "F1", "J_ENC_D",
        "J_DRV_A", "J_DRV_B", "J_DRV_C", "J_DRV_D",
    }

    # Verify target placement bbox of every component
    boxes = {}
    for ref, c in by_ref.items():
        nx, ny, nrot = plan.get(ref, (c["x"], c["y"], c["rotation"]))
        boxes[ref] = rotated_bbox(c, nx, ny, nrot)

    # Check board bounds (margin >= 15 mil from [0, 3930], except J_PWR_IN right-edge flush maxX <= 3930)
    oob = []
    for ref, bb in boxes.items():
        right_lim = BOARD_MAX if ref == "J_PWR_IN" else BOARD_MAX - 15.0
        if bb[0] < 15.0 or bb[1] < 15.0 or bb[2] > right_lim or bb[3] > BOARD_MAX - 15.0:
            oob.append((ref, tuple(round(v, 1) for v in bb)))

    # Check 2D pairwise clearance >= 20 mil
    refs = sorted(boxes.keys())
    overlaps_2d = []
    min_gap_2d = 9999.0
    min_pair_2d = None
    for i in range(len(refs)):
        for j in range(i + 1, len(refs)):
            ra, rb = refs[i], refs[j]
            # Adjacent core-board double headers are intentionally 100 mil apart
            if {ra, rb} in ({"H_A1", "H_A2"}, {"H_B1", "H_B2"}):
                continue
            g = rect_gap(boxes[ra], boxes[rb])
            if g < min_gap_2d:
                min_gap_2d = g
                min_pair_2d = (ra, rb)
            thresh = 25.0 if (ra in plan or rb in plan) else 10.0
            if g < thresh:
                overlaps_2d.append((ra, rb, round(g, 1)))

    # Check 3D driver envelopes
    drv_refs = ["J_DRV_D", "J_DRV_B", "J_DRV_A", "J_DRV_C"]
    drv_3d = {}
    for ref in drv_refs:
        nx, ny, nrot = plan[ref]
        drv_3d[ref] = drv_3d_bbox(nx, ny, nrot)

    drv_oob = []
    for ref, bb in drv_3d.items():
        # Right column (J_DRV_A, J_DRV_C) intentionally overhangs right edge (+X > BOARD_MAX)
        right_ok = True if ref in ("J_DRV_A", "J_DRV_C") else (bb[2] <= BOARD_MAX - 10.0)
        if bb[0] < 10.0 or bb[1] < 10.0 or not right_ok or bb[3] > BOARD_MAX - 10.0:
            drv_oob.append((ref, tuple(round(v, 1) for v in bb)))

    overlaps_3d = []
    min_gap_3d = 9999.0
    min_pair_3d = None
    for i in range(len(drv_refs)):
        for j in range(i + 1, len(drv_refs)):
            ra, rb = drv_refs[i], drv_refs[j]
            g = rect_gap(drv_3d[ra], drv_3d[rb])
            if g < min_gap_3d:
                min_gap_3d = g
                min_pair_3d = (ra, rb)
            if g < 25.0:
                overlaps_3d.append((ra, rb, round(g, 1)))

    # Check 3D driver shadow vs all non-driver components (especially H_B1, C_DRV_*, J_PWR_*, J_ENC_D, D_TVS, F1)
    shadow_hits = []
    min_shadow_gap = 9999.0
    min_shadow_pair = None
    for dref, dbb in drv_3d.items():
        for oref, obb in boxes.items():
            if oref == dref:
                continue
            g = rect_gap(dbb, obb)
            if g < min_shadow_gap:
                min_shadow_gap = g
                min_shadow_pair = (dref, oref)
            if g < 25.0:
                shadow_hits.append((dref, oref, round(g, 1)))

    # Check belly height safety (nothing tall inside X in [20..1710], Y in [936..3850])
    belly_box = (20.0, 936.0, 1710.0, 3850.0)
    tall_violations = []
    for ref in tall_forbidden_in_belly:
        if rect_gap(boxes[ref], belly_box) <= 0.0:
            tall_violations.append(ref)

    print("=== OFFLINE VERIFICATION ===")
    print(f"Total components: {len(by_ref)} (planned moves: {len(plan)})")
    print(f"2D OOB (<15 mil): {oob}")
    print(f"2D overlaps/tight (<20 mil): {overlaps_2d} | min_gap={min_gap_2d:.1f} mil ({min_pair_2d})")
    print(f"3D Driver bounds:")
    for r in drv_refs:
        bb = drv_3d[r]
        print(f"  {r}: X=[{bb[0]:.1f}..{bb[2]:.1f}] Y=[{bb[1]:.1f}..{bb[3]:.1f}]")
    print(f"3D Driver OOB (<10 mil): {drv_oob}")
    print(f"3D Driver-Driver overlaps (<25 mil): {overlaps_3d} | min_gap={min_gap_3d:.1f} mil ({min_pair_3d})")
    print(f"3D Shadow-Other overlaps (<25 mil): {shadow_hits} | min_gap={min_shadow_gap:.1f} mil ({min_shadow_pair})")
    print(f"Tall parts inside belly: {tall_violations}")

    ok = not (oob or overlaps_2d or drv_oob or overlaps_3d or shadow_hits or tall_violations)
    return ok


def run_cli(args):
    p = subprocess.run([EXE] + args, capture_output=True, text=True, encoding="utf-8", errors="replace")
    return p.returncode, p.stdout, p.stderr


def apply_live(base_json_path):
    with open(base_json_path, "r", encoding="utf-8") as f:
        data = json.load(f)
    comps = data["components"]
    plan = build_plan()
    if not verify_plan(comps, plan):
        print("ABORTING: plan failed geometry verification!")
        sys.exit(2)

    by_ref = {c["designator"]: c for c in comps}
    moved = 0
    for ref, (nx, ny, nrot) in plan.items():
        c = by_ref[ref]
        if (abs(c["x"] - nx) < 0.05 and abs(c["y"] - ny) < 0.05
                and abs(((c["rotation"] - nrot + 180) % 360) - 180) < 0.05):
            continue
        patch = json.dumps({"x": nx, "y": ny, "rotation": nrot})
        rc, o, e = run_cli(["pcb", "modify", "--window", WIN, "--id", c["primitiveId"], "--patch", patch])
        if rc != 0:
            print(f"MODIFY FAILED {ref}: {o} {e}")
            sys.exit(1)
        moved += 1

    # Lock mechanical / critical parts
    lock_refs = [
        "H_A1", "H_A2", "H_B1", "H_B2",
        "J_DRV_A", "J_DRV_B", "J_DRV_C", "J_DRV_D",
        "J_PWR_IN", "J_PWR_A", "J_PWR_B", "J_PWR_C", "J_PWR_D",
        "J_HALL_A", "J_HALL_B", "J_HALL_C", "J_ENC_D",
        "J_CAN", "J_UART", "F1",
    ]
    lock_ids = ",".join(by_ref[r]["primitiveId"] for r in lock_refs if r in by_ref)
    rc, o, e = run_cli(["pcb", "lock", "--window", WIN, "--ids", lock_ids])
    print("Lock mechanical:", rc)

    rc, o, e = run_cli(["pcb", "save", "--window", WIN])
    print("Save:", rc, o.strip()[:200])
    rc, o, e = run_cli(["doc", "reload", "--window", WIN])
    print("Reload:", rc, o.strip()[:200])
    placed_out = r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\pcb_v4_placed.json"
    rc, o, e = run_cli(["pcb", "dump", "--window", WIN, "--include-copper", "--out", placed_out])
    print("Dump placed:", rc, "moved=", moved)


if __name__ == "__main__":
    mode = sys.argv[1] if len(sys.argv) > 1 else "--verify"
    snap = sys.argv[2] if len(sys.argv) > 2 else r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\pcb_v3_aligned.json"
    if mode == "--apply":
        apply_live(snap)
    else:
        with open(snap, "r", encoding="utf-8") as f:
            comps = json.load(f)["components"]
        ok = verify_plan(comps, build_plan())
        sys.exit(0 if ok else 1)
