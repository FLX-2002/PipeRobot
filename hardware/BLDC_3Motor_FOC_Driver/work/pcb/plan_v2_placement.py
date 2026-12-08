#!/usr/bin/env python3
"""Plan and verify P0+P1 component placement on board_ripped.json before applying."""

import json
import math
import os

IN_BOARD = r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb\board_ripped.json"
OUT_APPLY = r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb\v2_place_apply.json"


def transform_pads(comp, nx, ny, nrot):
    """Compute pad world boxes under a new (nx, ny, nrot) assuming current rotation=rot."""
    cx, cy, crot = comp["x"], comp["y"], comp["rotation"]
    dr = (nrot - crot) % 360
    rad = math.radians(dr)
    ca, sa = math.cos(rad), math.sin(rad)
    pads = []
    for p in comp.get("pads", []):
        dx = p["x"] - cx
        dy = p["y"] - cy
        rx = dx * ca - dy * sa
        ry = dx * sa + dy * ca
        w, h = p["width"], p["height"]
        if dr in (90, 270):
            w, h = h, w
        pads.append({
            "padNumber": p["padNumber"],
            "net": p.get("net") or "",
            "x": nx + rx,
            "y": ny + ry,
            "w": w,
            "h": h,
        })
    return pads


def comp_box(pads, x, y):
    if not pads:
        return (x - 20, y - 20, x + 20, y + 20)
    return (
        min(p["x"] - p["w"] * 0.5 for p in pads),
        min(p["y"] - p["h"] * 0.5 for p in pads),
        max(p["x"] + p["w"] * 0.5 for p in pads),
        max(p["y"] + p["h"] * 0.5 for p in pads),
    )


def box_gap(a, b):
    dx = max(0.0, max(a[0], b[0]) - min(a[2], b[2]))
    dy = max(0.0, max(a[1], b[1]) - min(a[3], b[3]))
    if dx > 0 or dy > 0:
        return math.hypot(dx, dy)
    # Overlapping! return negative overlap depth
    return -min(min(a[2], b[2]) - max(a[0], b[0]), min(a[3], b[3]) - max(a[1], b[1]))


def main():
    with open(IN_BOARD, encoding="utf-8-sig") as f:
        board = json.load(f)

    by_des = {c["designator"]: c for c in board["components"]}

    # Proposed new poses: designator -> (x, y, rotation)
    moves = {
        # P1-2: Restore D4 SMBJ22A
        "D4": (1165.0, 780.0, 0),
        # P1-4: BOOT1 pull-down right next to U1.48 (1825.2, 1796.0)
        "R15": (1960.0, 1796.0, 0),
        # P1-3: CAN ESD between J5 (659.3, 2622.6) & U4 (nudge C27 south, U4 south, D8 rot=90 for >=20 mil clear)
        "C27": (625.0, 2105.0, 0),
        "U4": (600.0, 2295.0, 0),
        "D8": (665.0, 2512.0, 90),
        # P1-3: UART6 ESD right below J6 (1149.3, 2622.6); rot=90 keeps >=18 mil clear of C5/C12 (y=2440) and J6
        "D9": (1150.0, 2524.0, 90),
        # P1-6: Tighten U1.33 (+3V3_A) decaps (U1.32/33 at x=1665.8/1685.4, y=1498.7)
        "C15": (1600.0, 1405.0, 0),
        "C16": (1715.0, 1405.0, 0),
        # P1-6: Tighten U2.2 (815.1, 361.9) input decaps C17, C18, C19
        "R13": (955.0, 265.0, 0),
        "C19": (800.0, 265.0, 270),
        "C18": (715.0, 240.0, 270),
        "C17": (625.0, 240.0, 270),
        # P1-1 & P1-6: Tighten U3 (+5V @ 1541,729.5 & +3V3 @ 1774.9,820) caps
        "C21": (1585.0, 622.0, 90),
        "C23": (1515.0, 622.0, 90),
        "C22": (1405.0, 729.5, 0),
        "C24": (1943.0, 820.0, 0),
        "C25": (1860.0, 705.0, 90),
        # Reset button components R1 & C3 moved cleanly clear of R2 (2040,2530), J1, SW1, C101
        "R1": (2205.0, 2675.0, 90),
        "C3": (2040.0, 2465.0, 0),
        # P1-3: 9x Hall 1nF filter caps right behind J8 (2040,136.7), J10 (2640,136.7), J12 (3240,136.7)
        "C113": (2035.0, 240.0, 90),
        "C114": (2115.0, 240.0, 90),
        "C115": (2195.0, 240.0, 90),
        "C213": (2635.0, 240.0, 90),
        "C214": (2715.0, 240.0, 90),
        "C215": (2795.0, 240.0, 90),
        "C313": (3235.0, 240.0, 90),
        "C314": (3315.0, 240.0, 90),
        "C315": (3395.0, 240.0, 90),
    }

    # Motor A, B, C symmetric blocks around yc = 2142.4, 1392.4, 642.4
    motors = [
        ("A", "1", 2142.4, 2345.0, (2015.0, 1935.0, 1855.0)),
        ("B", "2", 1392.4, 1555.0, (1245.0, 1170.0, 1095.0)),
        ("C", "3",  642.4,  795.0, ( 480.0,  405.0,  330.0)),
    ]
    for s, pfx, yc, cy_bulk, (y07, y08, y09) in motors:
        # 50V 470uF electrolytic C*01 (x=2535 -> [2208..2862], >=20 mil clear from C*02 at 2910)
        moves[f"C{pfx}01"] = (2535.0, cy_bulk, 0)
        # Current sense RC filters nudged for >=30 mil clear from C*01
        for d, ry in ((f"R{pfx}07", y07), (f"R{pfx}08", y08), (f"R{pfx}09", y09)):
            moves[d] = (2440.0, ry, 0)
        for d, ry in ((f"C{pfx}10", y07), (f"C{pfx}11", y08), (f"C{pfx}12", y09)):
            moves[d] = (2600.0, ry, 0)
        # DRV8316 South-edge local Buck + Charge-Pump + VM decoupling (L1-only, 0 EPAD cross!)
        moves[f"R{pfx}01"] = (3118.0, yc - 148.0, 0)
        moves[f"C{pfx}06"] = (3225.0, yc - 148.0, 0)
        moves[f"C{pfx}04"] = (3320.0, yc - 170.0, 90)
        moves[f"C{pfx}09"] = (3085.0, yc - 215.0, 180)
        moves[f"C{pfx}05"] = (3240.0, yc - 215.0, 180)
        moves[f"C{pfx}03"] = (2975.0, yc - 210.0, 90)
        moves[f"C{pfx}02"] = (2905.0, yc - 210.0, 90)

    # Verify all 162 components
    final_boxes = {}
    final_pads = {}
    for des, c in by_des.items():
        if des in moves:
            nx, ny, nrot = moves[des]
            pads = transform_pads(c, nx, ny, nrot)
        else:
            nx, ny, nrot = c["x"], c["y"], c["rotation"]
            pads = [{"padNumber": p["padNumber"], "net": p.get("net") or "", "x": p["x"], "y": p["y"], "w": p["width"], "h": p["height"]} for p in c.get("pads", [])]
        final_boxes[des] = comp_box(pads, nx, ny)
        final_pads[des] = pads

    # Check pair gaps
    names = sorted(final_boxes.keys())
    bad = []
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            g = box_gap(final_boxes[names[i]], final_boxes[names[j]])
            if g < 15.0:
                bad.append((g, names[i], names[j], final_boxes[names[i]], final_boxes[names[j]]))
    bad.sort()
    print(f"Tight/overlapping component pairs (<15 mil): {len(bad)}")
    for item in bad:
        print(" ", item)

    # Check M3 mounting holes (centres at (192,192), (3748,192), (192,2568), (3748,2568), keepout r=130)
    m3 = [(192, 192), (3748, 192), (192, 2568), (3748, 2568)]
    for des, bb in final_boxes.items():
        for mx, my in m3:
            cx = max(bb[0], min(mx, bb[2]))
            cy = max(bb[1], min(my, bb[3]))
            d = math.hypot(mx - cx, my - cy)
            if d < 140.0:
                print(f"M3 WARN {des} dist={d:.1f} mil from ({mx},{my})")

    # Check board edge bounds [15..3925, 15..2745]
    for des, bb in final_boxes.items():
        if bb[0] < 15 or bb[1] < 15 or bb[2] > 3925 or bb[3] > 2745:
            print(f"EDGE WARN {des} bb={bb}")

    # Check decap pad distances
    def pad_dist(d1, p1, d2, p2):
        a = next(p for p in final_pads[d1] if str(p["padNumber"]) == str(p1))
        b = next(p for p in final_pads[d2] if str(p["padNumber"]) == str(p2))
        return math.hypot(a["x"] - b["x"], a["y"] - b["y"])

    print("\nDecap distances (mil):")
    print("  C16.1 -> U1.33 (+3V3_A):", round(pad_dist("C16", 1, "U1", 33), 1))
    print("  C21.2 -> U3.3  (+5V)   :", round(pad_dist("C21", 2, "U3", 3), 1))
    print("  C22.2 -> U3.3  (+5V)   :", round(pad_dist("C22", 2, "U3", 3), 1))
    print("  C23.2 -> U3.3  (+5V)   :", round(pad_dist("C23", 2, "U3", 3), 1))
    print("  C24.1 -> U3.4  (+3V3)  :", round(pad_dist("C24", 1, "U3", 4), 1))
    print("  C19.2 -> U2.2  (VM_18V):", round(pad_dist("C19", 2, "U2", 2), 1))
    print("  C18.2 -> U2.2  (VM_18V):", round(pad_dist("C18", 2, "U2", 2), 1))
    print("  C106.1-> U5.6  (CPL_A) :", round(pad_dist("C106", 1, "U5", 6), 1))
    print("  C106.2-> U5.7  (CPH_A) :", round(pad_dist("C106", 2, "U5", 7), 1))
    print("  C105.2-> U5.8  (CP_A)  :", round(pad_dist("C105", 2, "U5", 8), 1))
    print("  R101.1-> U5.3  (FB_BK) :", round(pad_dist("R101", 1, "U5", 3), 1))
    print("  R101.2-> U5.5  (SW_BK) :", round(pad_dist("R101", 2, "U5", 5), 1))

    if not bad:
        steps = []
        for idx, (des, (nx, ny, nrot)) in enumerate(sorted(moves.items())):
            c = by_des[des]
            steps.append({
                "id": f"m{idx}_{des}",
                "action": "pcb.component.modify",
                "payload": {"primitiveId": c["primitiveId"], "patch": {"x": nx, "y": ny, "rotation": nrot}},
            })
        with open(OUT_APPLY, "w", encoding="utf-8") as f:
            json.dump({"version": 1, "meta": {"name": "v2_place_apply", "doc": "bd72e44179f90a0c"}, "defaults": {"timeoutSec": 30, "retry": 1}, "steps": steps}, f, indent=2)
        print(f"\nWrote {OUT_APPLY} with {len(steps)} moves!")


if __name__ == "__main__":
    main()
