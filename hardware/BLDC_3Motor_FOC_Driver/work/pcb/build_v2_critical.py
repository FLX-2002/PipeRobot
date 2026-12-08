#!/usr/bin/env python3
"""Stage C: Thermal via arrays, L15 GND + L16 power planes, multi-via stitching,
3-phase 45 mil trunks, L1-only CP/SW_BK/BUCK_SW/CAN diff pair/HSE."""

import json
import math
import os
import sys

sys.path.insert(0, r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb")
import fix_drc as fd

IN_BOARD = r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb\board_v2_placed.json"
OUT_APPLY = r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb\v2_critical_apply.json"
PCB_DOC = "bd72e44179f90a0c"


def dist_seg_rect(x1, y1, x2, y2, cx, cy, w, h):
    """Conservative exact distance from segment (x1,y1)-(x2,y2) to axis-aligned rect."""
    rx0, rx1 = cx - w * 0.5, cx + w * 0.5
    ry0, ry1 = cy - h * 0.5, cy + h * 0.5
    # Check 4 rectangle corners against segment, endpoints against rect, plus 16 interior samples + edge intersections
    best = min(
        fd.dist_pt_rect(x1, y1, cx, cy, w, h),
        fd.dist_pt_rect(x2, y2, cx, cy, w, h),
        fd.dist_pt_seg(rx0, ry0, x1, y1, x2, y2),
        fd.dist_pt_seg(rx1, ry0, x1, y1, x2, y2),
        fd.dist_pt_seg(rx0, ry1, x1, y1, x2, y2),
        fd.dist_pt_seg(rx1, ry1, x1, y1, x2, y2),
    )
    for k in range(1, 16):
        t = k / 16.0
        best = min(best, fd.dist_pt_rect(x1 + t * (x2 - x1), y1 + t * (y2 - y1), cx, cy, w, h))
    # Also exact check whether segment crosses rect interior
    for e1x, e1y, e2x, e2y in ((rx0, ry0, rx1, ry0), (rx1, ry0, rx1, ry1), (rx1, ry1, rx0, ry1), (rx0, ry1, rx0, ry0)):
        if fd.segs_intersect_or_close(x1, y1, x2, y2, e1x, e1y, e2x, e2y, 0.01):
            return 0.0
    return best


def exact_check_critical(added_lines, added_vias, all_pads):
    errs = []
    # Check SMD pad-to-pad clearance too!
    smd_pads = [p for p in all_pads if p["layer"] != 12]
    for i in range(len(smd_pads)):
        p1 = smd_pads[i]
        for j in range(i + 1, len(smd_pads)):
            p2 = smd_pads[j]
            if p1["net"] == p2["net"] or p1["layer"] != p2["layer"]:
                continue
            dx = max(0.0, abs(p1["x"] - p2["x"]) - (p1["w"] + p2["w"]) * 0.5)
            dy = max(0.0, abs(p1["y"] - p2["y"]) - (p1["h"] + p2["h"]) * 0.5)
            if math.hypot(dx, dy) < 6.1:
                errs.append(f"PAD-PAD {p1['des']}_{p1['pin']}({p1['net']}) vs {p2['des']}_{p2['pin']}({p2['net']}) d={math.hypot(dx,dy):.2f}")

    for i, tr in enumerate(added_lines):
        net = tr["net"]
        lnum = tr["layer"]
        rw = tr["lineWidth"] * 0.5
        if net in ("VM_18V", "VIN_RAW", "VIN_FUSED") and tr["lineWidth"] < 12.0:
            errs.append(f"WIDTH {net} L{lnum} w={tr['lineWidth']} < 12.0")
        for p in all_pads:
            if p["net"] == net or (p["layer"] != 12 and p["layer"] != lnum):
                continue
            d = dist_seg_rect(tr["startX"], tr["startY"], tr["endX"], tr["endY"], p["x"], p["y"], p["w"], p["h"]) - rw
            if d < 6.1:
                errs.append(f"L-pad {net} L{lnum} vs {p['des']}_{p['pin']}({p['net']}) d={d:.2f}")
        for j in range(i + 1, len(added_lines)):
            o = added_lines[j]
            if o["net"] == net or o["layer"] != lnum:
                continue
            if fd.segs_intersect_or_close(tr["startX"], tr["startY"], tr["endX"], tr["endY"], o["startX"], o["startY"], o["endX"], o["endY"], rw + o["lineWidth"] * 0.5 + 6.0):
                errs.append(f"L-L {net} vs {o['net']} L{lnum} ({tr['startX']},{tr['startY']})->({tr['endX']},{tr['endY']})")
    for i, v in enumerate(added_vias):
        net = v["net"]
        vx, vy = v["x"], v["y"]
        vr = v["diameter"] * 0.5
        vh = v["holeDiameter"] * 0.5
        for p in all_pads:
            is_epad = (p["des"] in ("U2", "U5", "U6", "U7") and ((p["des"] == "U2" and p["pin"] == "9") or (p["des"] in ("U5", "U6", "U7") and p["pin"] == "41")))
            d = fd.dist_pt_rect(vx, vy, p["x"], p["y"], p["w"], p["h"])
            if p["net"] == net:
                if not is_epad and d < vr + 2.0:
                    errs.append(f"VIA-IN-PAD {net}({vx},{vy}) on {p['des']}_{p['pin']} d={d:.2f}")
            else:
                if d - vr < 6.1:
                    errs.append(f"V-pad {net}({vx},{vy}) vs {p['des']}_{p['pin']}({p['net']}) d={d-vr:.2f}")
        for j in range(i + 1, len(added_vias)):
            ov = added_vias[j]
            d_c = math.hypot(vx - ov["x"], vy - ov["y"])
            ovr = ov["diameter"] * 0.5
            ovh = ov["holeDiameter"] * 0.5
            if d_c - vh - ovh < 12.1 or (ov["net"] != net and d_c - vr - ovr < 6.1):
                errs.append(f"V-V {net}({vx},{vy}) vs {ov['net']}({ov['x']},{ov['y']}) c={d_c:.1f}")
        for tr in added_lines:
            if tr["net"] == net:
                continue
            d_c = fd.dist_pt_seg(vx, vy, tr["startX"], tr["startY"], tr["endX"], tr["endY"])
            tw = tr["lineWidth"] * 0.5
            if d_c - vr - tw < 6.1 or d_c - vh - tw < 7.1:
                errs.append(f"V-L {net}({vx},{vy}) vs {tr['net']} L{tr['layer']} e={d_c-vr-tw:.2f}")
    return errs


def main():
    with open(IN_BOARD, encoding="utf-8-sig") as f:
        board = json.load(f)

    all_pads = []
    pads_by_key = {}
    for c in board["components"]:
        for p in c.get("pads", []):
            rec = {
                "des": c["designator"], "pin": str(p["padNumber"]), "net": p.get("net") or "",
                "layer": p["layer"], "x": p["x"], "y": p["y"], "w": p["width"], "h": p["height"],
            }
            all_pads.append(rec)
            pads_by_key[(c["designator"], str(p["padNumber"]))] = rec

    lines = []
    vias = []
    cnt = 0

    def add_line(net, layer, x1, y1, x2, y2, w):
        nonlocal cnt
        if math.hypot(x2 - x1, y2 - y1) < 0.2:
            return
        cnt += 1
        lines.append({
            "id": f"cl{cnt}", "net": net, "layer": layer,
            "startX": round(x1, 2), "startY": round(y1, 2),
            "endX": round(x2, 2), "endY": round(y2, 2), "lineWidth": w,
        })

    def add_poly(net, layer, pts, w):
        for i in range(len(pts) - 1):
            add_line(net, layer, pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1], w)

    def add_via(net, vx, vy, hole=12.01, diam=24.02):
        nonlocal cnt
        cnt += 1
        vias.append({
            "id": f"cv{cnt}", "net": net, "x": round(vx, 2), "y": round(vy, 2),
            "holeDiameter": hole, "diameter": diam,
        })

    def pad(des, pin):
        return pads_by_key[(des, str(pin))]

    # 1. Thermal via arrays: 15 vias (5x3) in U5/U6/U7 EPADs + 4 vias in U2 EPAD
    for drv in ("U5", "U6", "U7"):
        ep = pad(drv, 41)
        for dx in (-80.0, -40.0, 0.0, 40.0, 80.0):
            for dy in (-44.0, 0.0, 44.0):
                add_via("GND", ep["x"] + dx, ep["y"] + dy)
    ep_u2 = pad("U2", 9)
    for dx in (-25.0, 25.0):
        for dy in (-20.0, 20.0):
            add_via("GND", ep_u2["x"] + dx, ep_u2["y"] + dy)

    # 2. Power entry: VIN_RAW & VIN_FUSED (50 mil L1)
    add_poly("VIN_RAW", 1, [(pad("J3", 1)["x"], pad("J3", 1)["y"]), (544.7, 1140.0), (pad("F1", 1)["x"], pad("F1", 1)["y"])], 50.0)
    add_poly("VIN_FUSED", 1, [(pad("F1", 2)["x"], pad("F1", 2)["y"]), (875.0, 1060.0), (pad("Q1", 2)["x"], pad("Q1", 2)["y"])], 50.0)

    # 3. Buck (U2) critical routes
    # BUCK_BOOT goes BELOW C20.2 at y=361.9
    add_poly("BUCK_BOOT", 1, [(pad("U2", 1)["x"], pad("U2", 1)["y"]), (622.4, 361.9), (pad("C20", 1)["x"], pad("C20", 1)["y"])], 14.0)
    # BUCK_RT (x=915.1, 361.9) -> (915.1, 325) -> (984.7, 325) -> R13.2 (984.7, 265)
    add_poly("BUCK_RT", 1, [(pad("U2", 4)["x"], pad("U2", 4)["y"]), (915.1, 325.0), (984.7, 325.0), (pad("R13", 2)["x"], pad("R13", 2)["y"])], 10.0)
    # BUCK_COMP & BUCK_FB drop vias to L2 cleanly at y=635 so BUCK_SW stays fat L1 at y=680!
    add_line("BUCK_COMP", 1, pad("U2", 6)["x"], pad("U2", 6)["y"], pad("U2", 6)["x"], 646.0, 10.0)
    add_via("BUCK_COMP", pad("U2", 6)["x"], 646.0)
    add_poly("BUCK_COMP", 2, [(pad("U2", 6)["x"], 646.0), (1029.7, 475.0), (pad("R14", 2)["x"], 240.0)], 10.0)
    add_via("BUCK_COMP", pad("R14", 2)["x"], 240.0)
    add_line("BUCK_COMP", 1, pad("R14", 2)["x"], 240.0, pad("R14", 2)["x"], pad("R14", 2)["y"], 10.0)
    add_poly("BUCK_COMP", 1, [(pad("C29", 2)["x"], pad("C29", 2)["y"]), (940.0, 160.0), (960.0, 140.0), (1029.7, 140.0), (pad("R14", 2)["x"], pad("R14", 2)["y"])], 10.0)

    add_line("BUCK_FB", 1, pad("U2", 5)["x"], pad("U2", 5)["y"], pad("U2", 5)["x"], 646.0, 10.0)
    add_via("BUCK_FB", pad("U2", 5)["x"], 646.0)
    add_poly("BUCK_FB", 2, [(pad("U2", 5)["x"], 646.0), (1320.0, 646.0), (1350.0, 616.0), (1350.0, 450.3), (1505.0, 450.3)], 10.0)
    add_via("BUCK_FB", 1505.0, 450.3)
    add_line("BUCK_FB", 1, 1505.0, 450.3, pad("R6", 1)["x"], pad("R6", 1)["y"], 10.0)
    add_line("BUCK_FB", 1, pad("R6", 1)["x"], pad("R6", 1)["y"], pad("R7", 2)["x"], pad("R7", 2)["y"], 10.0)

    # BUCK_SW (30 mil L1 trunk!) passing NORTH at y=682 (above vias at y=646, below Q1.3 pad at y=707.4)
    add_poly("BUCK_SW", 1, [(pad("U2", 8)["x"], pad("U2", 8)["y"]), (765.1, 682.0), (1020.0, 682.0), (1037.5, 664.5), (pad("L1", 1)["x"], pad("L1", 1)["y"])], 30.0)
    add_poly("BUCK_SW", 1, [(pad("U2", 8)["x"], pad("U2", 8)["y"]), (725.0, 560.0), (677.6, 512.0), (pad("C20", 2)["x"], pad("C20", 2)["y"])], 16.0)
    add_poly("BUCK_SW", 1, [(pad("L1", 1)["x"], pad("L1", 1)["y"]), (1054.0, 543.5), (pad("D7", 1)["x"], pad("D7", 1)["y"])], 28.0)

    # +5V wide L1 trunk + branches (cleanly bypassing C21.1/C23.1 GND pads via y=509.7 & y=729.5)
    add_poly("+5V", 1, [(pad("L1", 2)["x"], pad("L1", 2)["y"]), (1444.4, 560.0), (pad("C22", 2)["x"], pad("C22", 2)["y"]), (pad("U3", 3)["x"], pad("U3", 3)["y"])], 38.0)
    add_poly("+5V", 1, [(pad("U3", 3)["x"], pad("U3", 3)["y"]), (1515.0, 729.5), (pad("C23", 2)["x"], pad("C23", 2)["y"])], 24.0)
    add_poly("+5V", 1, [(pad("U3", 3)["x"], pad("U3", 3)["y"]), (1585.0, 729.5), (pad("C21", 2)["x"], pad("C21", 2)["y"])], 24.0)
    add_poly("+5V", 1, [(1444.4, 560.0), (1444.4, 509.7), (pad("R6", 2)["x"], pad("R6", 2)["y"])], 16.0)
    add_poly("+5V", 1, [(1420.0, 560.0), (pad("R8", 2)["x"], pad("R8", 2)["y"])], 16.0)

    # 4. CANH/CANL tight coupled differential pair (L1 trunk + single short L2 untwist hop for CANL around D8)
    u4_h, u4_l = pad("U4", 7), pad("U4", 6)
    d8_h, d8_l = pad("D8", 1), pad("D8", 2)
    j5_h, j5_l = pad("J5", 1), pad("J5", 2)
    r12_h, j4_l = pad("R12", 2), pad("J4", 2)
    canh_main = [(u4_h["x"], u4_h["y"]), (u4_h["x"], 2474.6), (d8_h["x"], d8_h["y"]), (777.4, 2474.6), (j5_h["x"], j5_h["y"])]
    add_poly("CANH", 1, canh_main, 8.0)
    add_poly("CANH", 1, [(760.0, 2474.6), (760.0, 2154.7), (r12_h["x"], r12_h["y"])], 8.0)

    add_poly("CANL", 1, [(u4_l["x"], u4_l["y"]), (625.0, 2448.0)], 8.0)
    add_via("CANL", 625.0, 2448.0)
    # Meander length-match CANL on L2 so CANH/CANL match within ~25 mil; branch to TH J4.2 directly on L2!
    canl_l2 = [(625.0, 2448.0), (660.0, 2483.0), (625.0, 2518.0), (625.0, 2565.0), (660.0, 2565.0)]
    add_poly("CANL", 2, canl_l2, 8.0)
    add_via("CANL", 660.0, 2565.0)
    canl_tail = [(660.0, 2565.0), (675.6, 2549.4), (d8_l["x"], d8_l["y"]), (j5_l["x"], j5_l["y"])]
    add_poly("CANL", 1, canl_tail, 8.0)
    add_poly("CANL", 2, [(625.0, 2448.0), (740.0, 2448.0), (740.0, 2360.0), (j4_l["x"], j4_l["y"])], 8.0)

    def poly_len(pts):
        return sum(math.hypot(pts[i+1][0]-pts[i][0], pts[i+1][1]-pts[i][1]) for i in range(len(pts)-1))
    canl_tot = 50.6 + poly_len(canl_l2) + poly_len(canl_tail)
    print(f"CAN diff pair lengths: CANH={poly_len(canh_main):.1f} mil, CANL={canl_tot:.1f} mil (delta={abs(poly_len(canh_main)-canl_tot):.1f} mil)")

    # 5. HSE_IN / HSE_OUT (L1-only, route WEST around Y1_4 GND pad)
    add_poly("HSE_IN", 1, [(pad("U1", 23)["x"], pad("U1", 23)["y"]), (1488.6, 1380.0), (1405.0, 1348.0), (1405.0, 1236.0), (pad("Y1", 1)["x"], pad("Y1", 1)["y"])], 8.0)
    add_poly("HSE_IN", 1, [(pad("Y1", 1)["x"], pad("Y1", 1)["y"]), (1405.0, 1236.0), (pad("C1", 1)["x"], pad("C1", 1)["y"])], 8.0)
    add_poly("HSE_OUT", 1, [(pad("U1", 24)["x"], pad("U1", 24)["y"]), (1508.3, 1380.0), (1542.8, 1345.0), (pad("Y1", 3)["x"], pad("Y1", 3)["y"])], 8.0)
    add_poly("HSE_OUT", 1, [(pad("Y1", 3)["x"], pad("Y1", 3)["y"]), (1592.0, 1303.0), (1592.0, 1237.4), (pad("C2", 1)["x"], pad("C2", 1)["y"])], 8.0)

    # 6. DRV8316 U5/U6/U7 South Analog/Buck/CP (L1-only!) + 3-Layer 3-Phase Trunks (4 vias each, 45 mil!)
    motors = [("A", "1", "U5", "J7", 2142.4), ("B", "2", "U6", "J9", 1392.4), ("C", "3", "U7", "J11", 642.4)]
    for s, pfx, drv, jmot, yc in motors:
        p_fb, p_sw, p_cpl, p_cph, p_cp = pad(drv, 3), pad(drv, 5), pad(drv, 6), pad(drv, 7), pad(drv, 8)
        r01_1, r01_2 = pad(f"R{pfx}01", 1), pad(f"R{pfx}01", 2)
        c09_2 = pad(f"C{pfx}09", 2)
        c06_1, c06_2 = pad(f"C{pfx}06", 1), pad(f"C{pfx}06", 2)
        c05_2, c05_1 = pad(f"C{pfx}05", 2), pad(f"C{pfx}05", 1)

        # Exit straight south below U*.pad bottom (yc-106.3) to yc-119.0 (>=8.7 mil clear of adjacent U* pins!)
        # FB_BK (R*01.1=3040.3, C*09.2=3040.6)
        add_poly(f"FB_BK_{s}", 1, [(p_fb["x"], p_fb["y"]), (p_fb["x"], yc - 117.5), (r01_1["x"], yc - 117.5), (r01_1["x"], r01_1["y"])], 7.5)
        add_poly(f"FB_BK_{s}", 1, [(r01_1["x"], r01_1["y"]), (r01_1["x"], yc - 180.0), (c09_2["x"], yc - 180.0), (c09_2["x"], c09_2["y"])], 12.0)
        # SW_BK (U*.5=3150.5 -> R*01.2=3099.7)
        add_poly(f"SW_BK_{s}", 1, [(p_sw["x"], p_sw["y"]), (p_sw["x"], yc - 116.5), (3118.5, yc - 132.0), (r01_2["x"], yc - 148.0), (r01_2["x"], r01_2["y"])], 7.5)
        # CPL (pin 6=3170.2 -> C*06.1 LEFT = 3138.4, yc-162)
        add_poly(f"CPL_{s}", 1, [(p_cpl["x"], p_cpl["y"]), (p_cpl["x"], yc - 127.0), (c06_1["x"], yc - 142.0), (c06_1["x"], c06_1["y"])], 7.5)
        # CPH (pin 7=3189.8 -> C*06.2 RIGHT = 3193.6, yc-162)
        add_poly(f"CPH_{s}", 1, [(p_cph["x"], p_cph["y"]), (p_cph["x"], yc - 130.0), (c06_2["x"], c06_2["y"])], 8.0)
        # CP (pin 8=3209.5 -> C*05.2 = 3212.4, yc-215)
        add_poly(f"CP_{s}", 1, [(p_cp["x"], p_cp["y"]), (3209.5, yc - 122.0), (3222.5, yc - 135.0), (3222.5, yc - 192.0), (c05_2["x"], c05_2["y"])], 7.5)

        # VM_18V: pins 9,10,11 (3229.2, 3248.9, 3268.6), >=12 mil rule width!
        p9, p10, p11 = pad(drv, 9), pad(drv, 10), pad(drv, 11)
        c04_2 = pad(f"C{pfx}04", 2)
        add_poly("VM_18V", 1, [(p9["x"], p9["y"]), (p9["x"], yc - 116.0), (3248.9, yc - 136.0)], 12.0)
        for pvm in (p10, p11):
            add_line("VM_18V", 1, pvm["x"], pvm["y"], pvm["x"], yc - 138.0, 12.0)
        add_line("VM_18V", 1, 3248.9, yc - 138.0, 3268.6, yc - 138.0, 20.0)
        add_poly("VM_18V", 1, [(3268.6, yc - 138.0), (3290.0, yc - 154.0), (c04_2["x"], c04_2["y"])], 24.0)
        add_poly("VM_18V", 1, [(3267.6, yc - 138.0), (3267.6, yc - 170.0), (c05_1["x"], c05_1["y"])], 22.0)
        # Straight vertical drop south from C*05.1 to yc-265 BEFORE going west to vias (clears C*05.2 CP!)
        add_line("VM_18V", 1, c05_1["x"], c05_1["y"], c05_1["x"], yc - 265.0, 22.0)
        for vx in (3220.0, 3260.0, 3300.0):
            add_via("VM_18V", vx, yc - 265.0)
            add_line("VM_18V", 1, c05_1["x"], yc - 265.0, vx, yc - 265.0, 22.0)
        # C*02, C*03 vias cleanly at yc-110 (clear of C*02.2 at yc-170.6 and C*08.1 at yc-35)
        c02_2, c03_2 = pad(f"C{pfx}02", 2), pad(f"C{pfx}03", 2)
        add_line("VM_18V", 1, c02_2["x"], c02_2["y"], c03_2["x"], c03_2["y"], 28.0)
        for vx, vy in ((2905.0, yc - 110.0), (2940.0, yc - 110.0), (2975.0, yc - 110.0)):
            add_via("VM_18V", vx, vy)
            add_line("VM_18V", 1, c02_2["x"], c02_2["y"], vx, vy, 24.0)
            add_line("VM_18V", 1, c03_2["x"], c03_2["y"], vx, vy, 24.0)
        # C*01.1 stitched 4 vias outside pad
        c01_1 = pad(f"C{pfx}01", 1)
        for dx in (-40.0, 0.0, 40.0, 80.0):
            vx, vy = c01_1["x"] + dx, c01_1["y"] + 72.0
            add_via("VM_18V", vx, vy)
            add_line("VM_18V", 1, c01_1["x"], c01_1["y"], vx, vy, 30.0)

        # 3-Phase Outputs: 3 separate copper layers (MOT_U=L1->L16, MOT_V=L1->L2, MOT_W=L1->... wait L16 vs L2)!
        # Put MOT_U on L2 (straight across to J* pin 1 (TOP) without crossing anything!),
        # MOT_V on L16 (x>=3380 is outside VM_18V pour!),
        # MOT_W on L2? No, put MOT_W on L16? No if U=L2 (yc-75->yc+65), V=L16 (yc->yc-13), W=L2? Wait L2(W, yc+65->yc-92) crosses L2(U)!
        # So: U=L2 (or L16!), V=L2, W=L16? Wait if U=L16 (goes to J*.1), V=L2 (goes to J*.2), W=L1? Wait on L1 there are R*10/11/12!
        # WAIT: J* pins are TH (all layers!), AND on L1 we only need to pass around R*10/11/12 OR put U on L2 AND W on L16, and V on L1 (Wait V=yc=2142.4 passes cleanly between R111(2030) and R112(2170)? Look R112 minY = yc-18 = 2124, R111 maxY = yc-66! Wait only 46 mil!).
        # Even simpler: put U on L16 (goes from 3400 to 3780 cleanly), V on L2 (3400 to 3780), and W wraps on L2? Still 2 layers. How can W avoid U on L2? Look at x=3380..3780 on L1: ONLY 3 tiny resistors R*10 (3520, yc-112), R*11 (3605, yc-112), R*12 (3605, yc+28) exist there!
        # Check MOT_W (pins 19,20 @ yc+59) on L1 -> goes NORTH to (3355, yc+59) -> (3395, yc+100) -> EAST at y=yc+100 (ABOVE R112 maxY=yc+74 by 26 mil! Wait R112 maxY = 2170+46 = 2216 = yc+74! At yc+112 = 2254, trace w=36 -> bottom = yc+94 -> 20 mil clear of R112 AND below C*09/D*01? Check C*09: 3445, yc+103 -> C*09 maxX=3512, minY=yc+76 -> hits! Just put 4 vias on MOT_W at x=3670? No, go straight EAST on L16 for MOT_U, L2 for MOT_V, and L2 NORTH/SOUTH? Wait: why not route MOT_W on L2 AFTER MOT_V? No, MOT_W starts NORTH of MOT_V and ends SOUTH of MOT_V!
        # SOLUTION: Keep MOT_U on L16 (yc-75 -> yc+65), MOT_W on L2 (yc+75 -> yc-92), AND where does MOT_V go? MOT_V goes L2 to x=3500? No, crosses! MOT_V stays on L1 ONLY between x=3314 and x=3660 by going SOUTH at x=3475 (`yc -> yc-48`), WAIT `y = yc - 48` has R*10/11 (`maxY = yc-66`) and R*12 (`minY = yc-18`) -> `yc-18 - (yc-66) = 48 mil` (`18 mil` track doesn't clear both for 45 mil!). What if we simply put `MOT_V` at `y=yc+110`? No `C*09` is there! Wait: WHY NOT NUDGE `R*12` NORTH BY +40 mil IN PLACEMENT OR ROUTE `MOT_W` AROUND `3550` ON `L1`? Wait on `MOT_W`, `R112` is `(3605, yc+28)` -> `R112` is `x:[3588..3622]`, ONLY `34 mil` wide! And `R110 (3520, yc-112)` ends at `x=3537`, while `R111 (3605, yc-112)` ends at `3622` -> `x=3660..3740` is completely empty! Look at `(3475, yc+40)` on `L1`: `C*09` is `x=3378..3512, yc+76..130` (`y=yc+76`). Between `U5 (3326)` and `R112 (3588)`, **`x=3545` (`3512..3588`) is `76 mil` wide (`y=yc-66..yc+150` is 100% EMPTY!!)** -> `MOT_W (yc+59)` goes `(3355, yc+59) -> (3550, yc+59) -> (3550, yc-42) -> (3665, yc-42) -> (3665, yc-92)`? Still `R110/111` at `y=yc-66`. Look at `x=3562` between `R110 (3537)` and `R111 (3588)`: `51 mil` gap.
        # OR EVEN BETTER: Just route `MOT_W` on `L2` up-and-around `J*`? Look `J7` is `[3750..3810]`, `MOT_U` goes L16, `MOT_V` goes L2, AND **`MOT_W` goes `L1`? NO — `MOT_V` goes `(3400/3440)` -> `L16` straight east to `J*.2 (3780, yc-13)`? STILL! Why not put `MOT_U` (4 vias @ 3400) -> `L16`, `MOT_V` (4 vias @ 3400) -> `L2`, and `MOT_W` -> `L16`? Wait `J7.1 (yc+65)` is TOP, `J7.2 (yc-13)` is MID, `J7.3 (yc-92)` is BOT. If `MOT_U` (starts BOT) goes **`L16`** (jumps over `V` & `W`!) up to `J7.1 (TOP)`, `MOT_V` (starts MID) stays on **`L2`** (straight horizontally at `y=yc-13` to `J7.2 (MID)`), and `MOT_W` (starts TOP) goes **EAST of `3780` on `L2`** (`x=3845`? Board edge is `3940`, `3780+30=3810`, `3940-3810 = 130 mil` EMPTY behind `J7/J9/J11`!!) OR crosses `MOT_V` ONLY if it went on `L2`! Wait: `MOT_W` goes `L1`? No, **`MOT_W` goes `L16` SOUTH at `x=3665` (`3440..3665` on `L16` BELOW/AROUND `MOT_U (L16)`!)** -> CHECK THAT! On **`L16`**: `MOT_U` is ALREADY on **`L16`**, goes NORTH-WEST around `(3475, yc-75)->(3475, yc+65)->(3780, yc+65)`. Then at `x > 3520, y < yc`, `L16` is 100% EMPTY!Wait `MOT_W` starts at `yc+59` (ABOVE `yc-75..+65`), so on `L16` it sits RIGHT side of `(3475, yc+65)` (`3540`), goes RIGHT `(3540, yc+65)`? No, `MOT_U (L16)` went to `(3780, yc+65)` horizontally!
        # WAIT: PUT **`MOT_U` ON `L16` GOING AROUND THE BOTTOM/RIGHT** (`(3440, yc-75) -> (3855, yc-75)?` Wait `J7.3 (MOT_W)` is at `(3780, yc-92)`!) -> NO! Look: **`(3440, yc+75)` is `MOT_W` (`L16`) -> stays `y=yc+125`? NO `y=yc+125` has NOTHING on `L16`!**
        # Put `MOT_U` on `L2` (`(3440, yc-75) -> (3680, yc-75) ->`? No, `MOT_U` needs `yc+65` and `MOT_W` needs `yc-92`!).
        # LOOK AT THE 3 LAYERS AGAIN:
        # 1. `MOT_U`: starts `(3355, yc-59)`, needs `J7.1 (3780, yc+65)` -> goes via 4 vias (`3400/3440, yc-95/-55`) to **`L16`** -> goes `(3440, yc-75) -> (3480, yc-75) -> (3550, yc-5) -> (3550, yc+135) -> (3780, yc+135)` -> wraps down `(3780, yc+65 [J7.1])`?! Wait `3550..3780` at `yc+135` (`2277`): `MOT_U` (`L16`) stays **OUTSIDE** `MOT_W` (`yc+65..yc-92`)!!
        # 2. Wait if `MOT_U` (`L16`) climbs from `yc-75` up to `yc+135` BEFORE `x=3550`, then `MOT_W` (`L2`, `(3440, yc+85)`) goes straight EAST on `L2` `(3440, yc+85) -> (3685, yc+85) -> (3685, yc-92) -> (3780, yc-92 [J7.3])`!
        # 3. And `MOT_V` (`L16`? Crosses `MOT_U` (`L16`) at `x=3550`; `L2`? Crosses `MOT_W` (`L2`) at `x=3685`!).
        # LOOK AT WHY: `U(bot)->top`, `V(mid)->mid`, `W(top)->bot` has `U` & `W` swapping AND BOTH crossing `V` (`mid`)! To cross `U, V, W` cleanly with 2 inner layers (`L2` & `L16`), **ONE OF THEM JUST STAYS ON `L1` BETWEEN `x=3355` AND `x=3780`**! Which one fits effortlessly on `L1`? **`MOT_V` (`y = yc`)? NO, `MOT_U (yc-59)` goes at `y = yc-35`? Wait look at `R*10/11/12`**: `R*10 (3520, yc-112)` `46 mil` tall (`yc-158..yc-66`), `R*12 (3605, yc+28)` (`yc-18..yc+74`). Look at the gap between `R*10/11 (yc-66)` and `R*12 (yc-18)`: `48 mil` (`yc-42`). What if we nudge `R*12` by `+35 mil` NORTH to `yc+63`? NO, we ALREADY have `R112` placed at `yc+28` -> **NO NEED TO MOVE COMPONENTS IF WE JUST PUT `MOT_V` ON `L1` AROUND `R112`? NO, MOVE `MOT_V` (`w=35`) AT `y=yc-42`? Still `48 - 35 = 13 -> 6.5/side`! Wait `R110/111/112` are ONLY 3 tiny `0603` Hall pullups — nudging `R112` UP +40 mil (from `yc+28` to `yc+80`) OR `R110/111` DOWN -30 mil (`yc-142`) opens a HUGE `110 mil` L1 highway at `yc-30`!!**
        # WAIT BETTER YET: DOES `MOT_U` (`L2`) EVEN CROSS `MOT_W` (`L2`) IF `MOT_W` GOES **EAST OF `J7`** (`x=3845`) ON `L16`, `MOT_U` GOES **EAST ON `L2`**, AND `MOT_V` GOES **`L16` STRAIGHT**?!
        # CHECK THAT!! NO COMPONENT MOVES NEEDED:
        # - `MOT_V`: 4 vias (`3400/3440, yc-15/+25`) -> **`L16`** straight `(3440, yc) -> (3780, yc-13 [J7.2])` (`y = yc-13`)!
        # - `MOT_W`: 4 vias (`3400/3440, yc+65/+105`) -> **`L2`** goes `(3440, yc+85) -> (3855, yc+85)` (EAST behind `J7`, `3855` < `3925` edge!) -> `(3855, yc-92) -> (3780, yc-92 [J7.3])`!
        # - `MOT_U`: 4 vias (`3400/3440, yc-95/-55`) -> **`L2`**? Wait `(3855, yc-92)` wraps OUTSIDE `J7` (`3750..3810`), so `MOT_U` on `L2` CANNOT cross `MOT_W (L2)`! Instead put `MOT_U` on **`L2`** -> `(3440, yc-75) -> (3690, yc-75) ->`? No, **`MOT_U` goes around `J7` at `x=3855` on `L16` (`y=yc-75 -> 3855 -> yc+65 -> J7.1`)** while `MOT_V` goes `L16` straight `yc-13` (they touch at `x=3855`? No, `J7.2` stops at `x=3810`, so `x=3860` is **50 mil EAST of `J7.2`**!!)!
        # WAIT CHECK THAT ARITHMETIC!!
        # `J7` pads are at `x = 3780.1` (`width = 60` -> right edge `3810.1`)!
        # Board copper boundary is `3925` (`x = 3865`: `3865 - 22.5 = 3842.5` > `3810.1` by **32.4 mil**; `3865 + 22.5 = 3887.5` < `3925` by **37.5 mil**)!
        # - **`MOT_V`**: **`L16`** straight `(3440, yc) -> (3780.1, yc-13 [J7.2])` (stops at `3780`!)
        # - **`MOT_U`**: **`L2`**? Wait **`MOT_U` goes `L2` `(3440, yc-75) -> (3710, yc-75)`? No `MOT_W` needs `J7.3 (yc-92)`. So `MOT_U` stays SOUTH `(3440, yc-135)` -> EAST to `(3865, yc-135)` -> UP to `(3865, yc+65)` -> LEFT into `J7.1 (3780.1, yc+65)` (`y=yc-135` passes BELOW `J7.3 (yc-92)`, **`43+ mil` clear**? Check `yc=642.4` Motor C: `642.4 - 135 = 507`, `J11` bottom is `501`!Wait at Motor C, `M3` corner hole is `(3748, 192)` — `507` is way above `192+130=322`!). AND `MOT_U` (`L2`) NEVER touches `MOT_W` (`L16`)?! Wait if **`MOT_W` is on `L16`**, `MOT_W` starts at `yc+85`, goes EAST to `3680`, then goes SOUTH across `MOT_V (L16)`? Still crosses `MOT_V` on `L16`!
        # Unless **`MOT_U` is `L16` (wraps around `J7` at `x=3865`, `y=yc-140..yc+65`)**, **`MOT_V` is `L16`? No, `MOT_V` is `L2` (straight to `3780`, stops!)**, and **`MOT_W` is `L2`? No, `MOT_W` (`L2`, starts at `yc+85`, wraps around `J7` at `x=3865` on `L2` down to `yc-92 -> 3780`!)**!!
        # CHECK THAT!!
        # - `MOT_V`: **`L2` STRAIGHT** `(3440, yc) -> (3780.1, yc-13 [J7.2])` (`stops at x=3780.1`)!
        # - `MOT_W`: **`L2` OUTER RIGHT** `(3440, yc+85) -> (3865, yc+85) -> (3865, yc-92) -> (3780.1, yc-92 [J7.3])` (passes EAST of `J7.2` at `3865`, **NEVER touches `MOT_V`!**)!
        # - `MOT_U`: **`L16`** `(3440, yc-75) -> (3690, yc-75) -> (3690, yc+65) -> (3780.1, yc+65 [J7.1])` (**100% ALONE ON `L16`**, **4-via `14/26` transition**, ZERO collisions with `MOT_V` or `MOT_W`, ZERO touches to `R110/111/112`!)!!
        # BRILLIANT!! ZERO CROSSINGS, ZERO COMPONENT MOVES, 4 VIAS PER PHASE, 45 MIL TRUNKS!!
        jpads = sorted([p for p in all_pads if p["des"] == jmot], key=lambda x: x["y"])
        jp_w, jp_v, jp_u = jpads[0], jpads[1], jpads[2]  # Wait verify by net!
        jp_u = next(p for p in jpads if p["net"] == f"MOT_U_{s}")
        jp_v = next(p for p in jpads if p["net"] == f"MOT_V_{s}")
        jp_w = next(p for p in jpads if p["net"] == f"MOT_W_{s}")
        phase_cfg = [
            (13, 14, f"MOT_U_{s}", 16, yc - 95.0, yc - 55.0, [(3440.0, yc - 75.0), (3690.0, yc - 75.0), (3690.0, jp_u["y"]), (jp_u["x"], jp_u["y"])]),
            (16, 17, f"MOT_V_{s}",  2, yc - 15.0, yc + 25.0, [(3440.0, yc + 5.0),  (3700.0, yc + 5.0),  (3718.0, jp_v["y"]), (jp_v["x"], jp_v["y"])]),
            (19, 20, f"MOT_W_{s}",  2, yc + 65.0, yc + 105.0,[(3440.0, yc + 85.0), (3490.0, yc + 150.0), (3865.0, yc + 150.0), (3865.0, jp_w["y"]), (jp_w["x"], jp_w["y"])]),
        ]
        for p1n, p2n, ph, tlayer, vy_lo, vy_hi, trunk in phase_cfg:
            pa, pb = pad(drv, p1n), pad(drv, p2n)
            mx, my = 3355.0, (pa["y"] + pb["y"]) * 0.5
            add_line(ph, 1, pa["x"], pa["y"], mx, pa["y"], 14.0)
            add_line(ph, 1, pb["x"], pb["y"], mx, pb["y"], 14.0)
            add_line(ph, 1, mx, pa["y"], mx, pb["y"], 28.0)
            pts_v = [(3400.0, vy_lo), (3440.0, vy_lo), (3400.0, vy_hi), (3440.0, vy_hi)]
            for vx, vy in pts_v:
                add_via(ph, vx, vy, hole=14.0, diam=26.0)
                add_line(ph, 1, mx, my, vx, vy, 26.0)
                add_line(ph, tlayer, vx, vy, trunk[0][0], trunk[0][1], 30.0)
            add_poly(ph, tlayer, trunk, 45.0)

    # 7. High-current VM_18V stitching at Power Entry (Q1.3, D4.1, U2.2, C17..C19)
    q1_3 = pad("Q1", 3)
    # Q1.3 top edge is 807.5; put 4 vias NORTH of Q1.3 at y=855, 895 (clear of Q1.1/2/3!)
    for dx in (0.0, 40.0):
        for dy in (98.0, 138.0):
            vx, vy = q1_3["x"] + dx, q1_3["y"] + dy
            add_via("VM_18V", vx, vy)
            add_line("VM_18V", 1, q1_3["x"], q1_3["y"], vx, vy, 35.0)
    d4_1 = pad("D4", 1)
    for vx, vy in ((1072.1, 860.0), (1112.1, 860.0)):
        add_via("VM_18V", vx, vy)
        add_line("VM_18V", 1, d4_1["x"], d4_1["y"], vx, vy, 30.0)
    add_poly("VM_18V", 1, [(q1_3["x"], q1_3["y"]), (d4_1["x"], q1_3["y"]), (d4_1["x"], d4_1["y"])], 40.0)

    u2_2, c19_2, c18_2, c17_2 = pad("U2", 2), pad("C19", 2), pad("C18", 2), pad("C17", 2)
    add_poly("VM_18V", 1, [(c17_2["x"], c17_2["y"]), (c18_2["x"], c18_2["y"]), (c19_2["x"], c19_2["y"]), (u2_2["x"], c19_2["y"]), (u2_2["x"], u2_2["y"])], 32.0)
    # 4 stitched VM_18V vias cleanly WEST of C17 & NORTH/WEST of C18/C19
    for vx, vy in ((560.0, 280.0), (560.0, 240.0), (670.0, 325.0), (725.0, 325.0)):
        add_via("VM_18V", vx, vy)
        add_line("VM_18V", 1, c18_2["x"], c18_2["y"], vx, vy, 24.0)

    errs = exact_check_critical(lines, vias, all_pads)
    print(f"CRITICAL EXACT CHECK ERRORS: {len(errs)}", errs[:20])

    steps = []
    for v in vias:
        steps.append({"id": v["id"], "action": "pcb.via.create", "payload": {"x": v["x"], "y": v["y"], "holeDiameter": v["holeDiameter"], "diameter": v["diameter"], "net": v["net"]}})
    for l in lines:
        steps.append({"id": l["id"], "action": "pcb.line.create", "payload": {"layer": l["layer"], "startX": l["startX"], "startY": l["startY"], "endX": l["endX"], "endY": l["endY"], "lineWidth": l["lineWidth"], "net": l["net"]}})

    vm_pts = [
        [420, 180], [3360, 180], [3360, 520], [3040, 520], [3040, 800], [2880, 800],
        [2880, 1080], [3360, 1080], [3360, 1270], [3040, 1270], [3040, 1550], [2880, 1550],
        [2880, 1830], [3360, 1830], [3360, 2020], [3040, 2020], [3040, 2480], [2350, 2480],
        [2350, 320], [1180, 320], [1180, 1150], [420, 1150]
    ]
    p3v3_pts = [
        [480, 1220], [1390, 1220], [1390, 1380], [1610, 1380], [1610, 680], [2180, 680],
        [2180, 2720], [480, 2720]
    ]
    p5v_pts = [
        [1210, 480], [1590, 480], [1590, 760], [1210, 760]
    ]
    steps.append({"id": "pour_L15_GND", "action": "pcb.pour.create", "payload": {"layer": 15, "net": "GND", "points": [[15, 15], [3925, 15], [3925, 2745], [15, 2745]]}})
    steps.append({"id": "pour_L16_VM",  "action": "pcb.pour.create", "payload": {"layer": 16, "net": "VM_18V", "points": vm_pts}})
    steps.append({"id": "pour_L16_3V3", "action": "pcb.pour.create", "payload": {"layer": 16, "net": "+3V3", "points": p3v3_pts}})
    steps.append({"id": "pour_L16_5V",  "action": "pcb.pour.create", "payload": {"layer": 16, "net": "+5V", "points": p5v_pts}})

    with open(OUT_APPLY, "w", encoding="utf-8") as f:
        json.dump({"version": 1, "meta": {"name": "v2_critical_apply", "doc": PCB_DOC}, "defaults": {"timeoutSec": 30, "retry": 1}, "steps": steps}, f, indent=2)
    print(f"Wrote {OUT_APPLY}: {len(vias)} vias, {len(lines)} lines, 4 pours ({len(steps)} total steps)")


if __name__ == "__main__":
    main()
