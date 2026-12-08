import json
import math

d = json.load(open(r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\pcb_sync_clean.json", encoding="utf-8"))
by_ref = {c["designator"]: c for c in d["components"]}


def get_rel_bbox(ref, rot):
    c = by_ref[ref]
    r0 = round(c["rotation"]) % 360
    bb = c["bbox"]
    x, y = c["x"], c["y"]
    dx1, dx2 = bb["minX"] - x, bb["maxX"] - x
    dy1, dy2 = bb["minY"] - y, bb["maxY"] - y

    def rot_box(a1, a2, b1, b2, deg):
        deg = deg % 360
        if deg == 0:
            return (a1, a2, b1, b2)
        if deg == 90:
            return (-b2, -b1, a1, a2)
        if deg == 180:
            return (-a2, -a1, -b2, -b1)
        if deg == 270:
            return (b1, b2, -a2, -a1)
        raise ValueError(deg)

    inv = (360 - r0) % 360
    bx1, bx2, by1, by2 = rot_box(dx1, dx2, dy1, dy2, inv)
    return rot_box(bx1, bx2, by1, by2, rot)


placed = {}


def add(ref, x, y, rot):
    dx1, dx2, dy1, dy2 = get_rel_bbox(ref, rot)
    placed[ref] = (x, y, rot, x + dx1, x + dx2, y + dy1, y + dy2)


# 1. Core Board 4x29P headers (exact pcbdoc pitch) -> Core envelope X 19..1735, Y 936..3852
add("H_A2", 75.0, 2395.0, 270)
add("H_A1", 175.0, 2395.0, 270)
add("H_B2", 1553.38, 2391.27, 270)
add("H_B1", 1653.38, 2391.27, 270)

# 2. 4x SimpleFOC mini V2 (27x27mm = 1063x1063 mil, rot=270 -> module envelope [x-160..x+903, y-532..y+532])
add("J_DRV_A", 3020, 2800, 270)
add("J_DRV_B", 3020, 1690, 270)
add("J_DRV_C", 3020,  580, 270)
add("J_DRV_D", 1925,  580, 270)

# 3. Top Power & Buck Strip (Y 3400..3905, X 1745..3905)
add("J_PWR_IN", 3640, 3640, 180)
add("F1", 3215, 3750, 0)
add("D_TVS", 3215, 3495, 0)
add("C_BUCK_IN1", 2955, 3810, 0)
add("C_BUCK_IN2", 2955, 3680, 0)
add("C_BUCK_IN3", 2955, 3545, 0)
add("U_BUCK", 2710, 3640, 0)
add("R_EN", 2775, 3440, 0)
add("R_RT", 2595, 3440, 0)
add("C_BOOT", 2524, 3600, 90)
add("R_FB1", 2070, 3860, 0)
add("R_FB2", 2230, 3860, 0)
add("R_COMP", 2390, 3860, 0)
add("C_COMP", 2560, 3860, 0)
add("C_HF", 2735, 3860, 0)
add("L_BUCK", 2280, 3625, 0)
add("C_BUCK_OUT1", 1935, 3705, 90)
add("C_BUCK_OUT2", 1935, 3480, 90)
add("C_BUCK_OUT3", 2035, 3480, 90)
add("D_OR", 1815, 3780, 90)
add("C_5V_MCU", 1815, 3545, 90)

# 4. Encoder D block in Center Top (Y 2880..3380, X 1745..2885)
add("U_ENC", 1890, 3145, 90)
add("J_ENC_D", 2475, 3190, 0)
add("R_ENC_A", 2140, 2925, 0)
add("R_ENC_B", 2310, 2925, 0)
add("R_ENC_I", 2480, 2925, 0)
add("C_ENC", 2660, 2925, 0)

# 5. Center Channels A, B, C, D Power (438 mil pitch -> 15mil+ gap between J_PWR & C_DRV, 250-mil alley X=1708..1973!)
for ch, yy in [("A", 2644), ("B", 2206), ("C", 1768), ("D", 1330)]:
    add(f"J_PWR_{ch}", 2120, yy, 270)
    add(f"C_DRV_{ch}", 2550, yy, 0)

#    CS1..3 R+C right next to J_DRV_x pins (under 8.5mm elevated SimpleFOC mini PCB)
for ch, y0 in [("A", 2800), ("B", 1690), ("C", 580)]:
    for idx, dy in enumerate([185, 0, -185], start=1):
        add(f"R_CS{idx}_{ch}", 3210, y0 + dy, 90)
        add(f"C_CS{idx}_{ch}", 3305, y0 + dy, 90)
for idx, dy in enumerate([185, 0, -185], start=1):
    add(f"R_CS{idx}_D", 2115, 580 + dy, 90)
    add(f"C_CS{idx}_D", 2210, 580 + dy, 90)

# 6. Bottom-Left Sensors & Comms (X 25..1735, Y 15..910)
add("J_HALL_A", 275, 270, 180)
add("J_HALL_B", 855, 270, 180)
add("J_HALL_C", 1435, 270, 180)
for ch, bx in [("A", 275), ("B", 855), ("C", 1435)]:
    add(f"R_PU1_{ch}", bx - 150, 415, 90)
    add(f"R_PU2_{ch}", bx,       415, 90)
    add(f"R_PU3_{ch}", bx + 150, 415, 90)

add("U_CAN", 180, 745, 0)
add("C_CAN", 180, 540, 0)
add("J_UART", 545, 780, 0)
add("R_CAN_TERM", 865, 780, 0)
add("JP_CAN", 865, 625, 0)
add("J_CAN", 1185, 780, 0)
add("R_VS1", 1590, 840, 0)
add("R_VS2", 1590, 735, 0)
add("C_VS", 1590, 630, 0)

print(f"Placed count: {len(placed)} / {len(by_ref)}")
missing = sorted(set(by_ref) - set(placed))
print("Missing:", missing)
refs = list(placed.keys())
overlaps = 0
outs = 0
for i in range(len(refs)):
    r1 = refs[i]
    _, _, _, x1a, x2a, y1a, y2a = placed[r1]
    if x1a < 10 or x2a > 3920 or y1a < 10 or y2a > 3920:
        print(f"OUT: {r1} [{x1a:.1f}..{x2a:.1f}, {y1a:.1f}..{y2a:.1f}]")
        outs += 1
    for j in range(i + 1, len(refs)):
        r2 = refs[j]
        if {r1, r2} in ({"H_A1", "H_A2"}, {"H_B1", "H_B2"}):
            continue
        _, _, _, x1b, x2b, y1b, y2b = placed[r2]
        if not (x2a + 14 <= x1b or x2b + 14 <= x1a or y2a + 14 <= y1b or y2b + 14 <= y1a):
            print(f"OVLP: {r1} [{x1a:.0f}..{x2a:.0f},{y1a:.0f}..{y2a:.0f}] <-> {r2} [{x1b:.0f}..{x2b:.0f},{y1b:.0f}..{y2b:.0f}]")
            overlaps += 1

plug_w = {
    "J_PWR_IN": 14.0 * 39.37,
    "J_HALL_A": 14.25 * 39.37,
    "J_HALL_B": 14.25 * 39.37,
    "J_HALL_C": 14.25 * 39.37,
    "J_ENC_D": 22.55 * 39.37,
    "J_UART": 11.5 * 39.37,
    "J_CAN": 11.5 * 39.37,
    "J_PWR_A": 10.0 * 39.37,
    "J_PWR_B": 10.0 * 39.37,
    "J_PWR_C": 10.0 * 39.37,
    "J_PWR_D": 10.0 * 39.37,
}
plug_list = list(plug_w.keys())
plug_bad = 0
for i in range(len(plug_list)):
    for j in range(i + 1, len(plug_list)):
        a, b = plug_list[i], plug_list[j]
        ax, ay = placed[a][0], placed[a][1]
        bx, by = placed[b][0], placed[b][1]
        dist = math.hypot(ax - bx, ay - by)
        req = (plug_w[a] + plug_w[b]) / 2.0
        if dist < req + 5:
            print(f"PLUG: {a} <-> {b} dist={dist:.1f} vs req={req:.1f}")
            plug_bad += 1

print(f"Overlaps: {overlaps}, OutOfBoard: {outs}, Plug issues: {plug_bad}")
if overlaps == 0 and outs == 0 and plug_bad == 0:
    out = {r: {"x": v[0], "y": v[1], "rotation": v[2]} for r, v in placed.items()}
    with open(r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\layout_plan_coords.json", "w", encoding="utf-8") as f:
        json.dump(out, f, indent=2)
    print("Saved layout_plan_coords.json!")
