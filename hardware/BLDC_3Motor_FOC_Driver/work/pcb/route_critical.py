import subprocess, json, os, sys

BIN = r"C:\Users\zy\.local\bin\easyeda.exe"
PROJ = "3980c5a72a2b5187a1c0acb4c773435abf436a7aa77b3a4e2ed78a1ff8d174fb"
PCB = "bd72e44179f90a0c"
WORK_PCB = r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb"

def run(args):
    r = subprocess.run([BIN] + args, capture_output=True, text=True, encoding="utf-8", errors="replace")
    return r.returncode, r.stdout, r.stderr

def add_track(x1, y1, x2, y2, net, width=8, layer=1):
    rc, o, e = run([
        "pcb", "track",
        "--x1", str(round(x1, 2)), "--y1", str(round(y1, 2)),
        "--x2", str(round(x2, 2)), "--y2", str(round(y2, 2)),
        "--net", net, "--width", str(width), "--layer", str(layer),
        "--project", PROJ, "--doc", PCB
    ])
    if rc != 0:
        print(f"TRACK ERR {net} L{layer} ({x1},{y1})->({x2},{y2}): {(o or e)[:200]}")
    return rc

def add_poly(pts, net, width=8, layer=1):
    for i in range(len(pts) - 1):
        add_track(pts[i][0], pts[i][1], pts[i+1][0], pts[i+1][1], net, width, layer)

def add_via(x, y, net, hole=12, dia=24):
    rc, o, e = run([
        "pcb", "via",
        "--x", str(round(x, 2)), "--y", str(round(y, 2)),
        "--hole", str(hole), "--diameter", str(dia), "--net", net,
        "--project", PROJ, "--doc", PCB
    ])
    if rc != 0:
        print(f"VIA ERR {net} ({x},{y}): {(o or e)[:200]}")
    return rc

# 1. Thermal via-stitching under U2, U5, U6, U7 exposed pads
print("=== 1. EP Thermal Vias ===")
stitches = [
    ("U2", "795,445,885,515", 45, 10),
    ("U5", "3100,2090,3260,2195", 55, 15),
    ("U6", "3100,1340,3260,1445", 55, 15),
    ("U7", "3100,590,3260,695", 55, 15),
]
for name, rect, pitch, margin in stitches:
    rc, o, e = run([
        "pcb", "via-stitch", "--net", "GND", "--rect", rect,
        "--pitch", str(pitch), "--margin", str(margin),
        "--hole", "12", "--diameter", "24",
        "--project", PROJ, "--doc", PCB
    ])
    print(f"  {name} via-stitch rc={rc}:", (o or e).strip()[:180])

# 2. 3-phase high-current motor traces (Motor A/B/C)
print("=== 2. Three-Phase Motor Outputs ===")
for ch, y0 in [("A", 2130), ("B", 1380), ("C", 630)]:
    j_x = 3780.1
    # MOT_U (pad 13/14 @ y0-56.5 / y0-36.8 -> J.1 @ y0+97.5)
    net_u = f"MOT_U_{ch}"
    add_poly([(3313.9, y0 - 56.5), (3342, y0 - 56.5), (3342, y0 - 36.8), (3313.9, y0 - 36.8)], net_u, 12, 1)
    add_track(3342, y0 - 46.6, 3370, y0 - 46.6, net_u, 24, 1)
    add_track(3370, y0 - 46.6, 3370, y0 - 74.0, net_u, 24, 1)
    add_via(3370, y0 - 46.6, net_u, 14, 26)
    add_via(3370, y0 - 74.0, net_u, 14, 26)
    add_poly([(3370, y0 - 46.6), (3445, y0 - 46.6), (3445, y0 + 97.5), (j_x, y0 + 97.5)], net_u, 40, 16)

    # MOT_V (pad 16/17 @ y0+2.6 / y0+22.3 -> J.2 @ y0-0.9)
    net_v = f"MOT_V_{ch}"
    add_poly([(3313.9, y0 + 2.6), (3342, y0 + 2.6), (3342, y0 + 22.3), (3313.9, y0 + 22.3)], net_v, 12, 1)
    add_track(3342, y0 + 12.5, 3530, y0 + 12.5, net_v, 30, 1)
    add_via(3505, y0 + 12.5, net_v, 14, 26)
    add_via(3532, y0 + 12.5, net_v, 14, 26)
    add_poly([(3505, y0 + 12.5), (3630, y0 + 12.5), (3645, y0 - 0.9), (j_x, y0 - 0.9)], net_v, 40, 16)

    # MOT_W (pad 19/20 @ y0+61.6 / y0+81.3 -> J.3 @ y0-99.4)
    net_w = f"MOT_W_{ch}"
    add_poly([(3313.9, y0 + 61.6), (3342, y0 + 61.6), (3342, y0 + 81.3), (3313.9, y0 + 81.3)], net_w, 12, 1)
    add_poly([(3342, y0 + 71.5), (3358, y0 + 56.0), (3395, y0 + 56.0)], net_w, 24, 1)
    add_via(3370, y0 + 56.0, net_w, 14, 26)
    add_via(3397, y0 + 56.0, net_w, 14, 26)
    add_poly([(3370, y0 + 56.0), (3505, y0 + 56.0), (3505, y0 - 99.4), (j_x, y0 - 99.4)], net_w, 40, 2)

# 3. 18V Power Input + Buck Switch Loop
print("=== 3. 18V Input & Buck Switch Node ===")
add_poly([(544.7, 1381.6), (448.3, 1285.2), (448.3, 1060.0)], "VIN_RAW", 50, 1)
add_poly([(631.7, 1060.0), (875.0, 1060.0), (875.0, 1052.5)], "VIN_FUSED", 50, 1)

# BUCK_SW (U2.8 -> L1.1 -> D7.1 & C20.2)
add_poly([(765.1, 598.1), (765.1, 665.0), (1037.5, 665.0), (1037.5, 560.0)], "BUCK_SW", 28, 1)
add_poly([(1037.5, 560.0), (1037.5, 410.0), (1054.0, 393.5), (1054.0, 330.0)], "BUCK_SW", 28, 1)
add_poly([(765.1, 598.1), (710.0, 598.1), (710.0, 420.0), (677.6, 420.0)], "BUCK_SW", 16, 1)

# BUCK_BOOT
add_poly([(765.1, 361.9), (622.4, 361.9), (622.4, 420.0)], "BUCK_BOOT", 12, 1)

# 4. 8MHz Crystal (HSE_IN / HSE_OUT)
print("=== 4. 8MHz Crystal ===")
add_poly([(1488.6, 1498.7), (1488.6, 1368.0), (1388.0, 1368.0), (1388.0, 1237.4), (1345.0, 1237.4)], "HSE_IN", 8, 1)
add_track(1345.0, 1237.4, 1456.2, 1236.0, "HSE_IN", 8, 1)

add_poly([(1508.3, 1498.7), (1508.3, 1368.0), (1542.8, 1368.0), (1542.8, 1303.0)], "HSE_OUT", 8, 1)
add_poly([(1542.8, 1303.0), (1595.0, 1303.0), (1595.0, 1237.4), (1635.0, 1237.4)], "HSE_OUT", 8, 1)

# 5. CAN Differential Pair & Termination
print("=== 5. CANH / CANL / CAN_TERM ===")
add_poly([(625.0, 2426.3), (625.0, 2525.0), (698.6, 2525.0), (698.6, 2622.6)], "CANL", 10, 1)
add_poly([(698.6, 2480.0), (825.0, 2480.0), (825.0, 2360.0)], "CANL", 10, 1)

add_track(575.0, 2426.3, 575.0, 2495.0, "CANH", 10, 1)
add_via(575.0, 2495.0, "CANH", 12, 24)
add_poly([(575.0, 2495.0), (777.4, 2495.0), (777.4, 2622.6)], "CANH", 10, 2)
add_track(777.4, 2495.0, 785.0, 2495.0, "CANH", 10, 2)
add_track(785.0, 2495.0, 785.0, 2185.0, "CANH", 10, 2)
add_via(785.0, 2185.0, "CANH", 12, 24)
add_track(785.0, 2185.0, 785.0, 2154.7, "CANH", 10, 1)

add_poly([(785.0, 2095.3), (848.0, 2095.3), (848.0, 2260.0), (825.0, 2260.0)], "CAN_TERM", 10, 1)

# 6. Lock critical routed nets (do NOT lock GND since GND will stitch/pour)
lock_nets = [
    "MOT_U_A", "MOT_V_A", "MOT_W_A",
    "MOT_U_B", "MOT_V_B", "MOT_W_B",
    "MOT_U_C", "MOT_V_C", "MOT_W_C",
    "VIN_RAW", "VIN_FUSED", "BUCK_SW", "BUCK_BOOT",
    "HSE_IN", "HSE_OUT", "CANH", "CANL", "CAN_TERM"
]
rc_lk, olk, elk = run(["pcb", "track-lock", "--net", ",".join(lock_nets), "--project", PROJ, "--doc", PCB])
print(f"\ntrack-lock rc={rc_lk}:", (olk or elk).strip()[:300])

run(["pcb", "save", "--project", PROJ, "--doc", PCB])
rc_drc, odrc, edrc = run(["pcb", "drc", "--project", PROJ, "--doc", PCB, "--json"])
ddrc = json.loads(odrc) if odrc.strip().startswith("{") else {}
viols = ddrc.get("violations", ddrc.get("result", {}).get("violations", []))
print(f"DRC after critical routing: rc={rc_drc} passed={ddrc.get('passed')} total_viols={len(viols)}")
non_conn = [v for v in viols if "Connection" not in str(v.get("rule","")) and "Connection" not in str(v.get("ruleName",""))]
print(f"Non-connection DRC violations ({len(non_conn)}):")
for v in non_conn[:20]:
    print(" ", v.get("rule"), v.get("net"), v.get("message", "")[:140])
