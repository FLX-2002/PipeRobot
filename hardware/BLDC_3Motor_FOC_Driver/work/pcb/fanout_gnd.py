import json, math, os, subprocess

BIN = r"C:\Users\zy\.local\bin\easyeda.exe"
PROJ = "3980c5a72a2b5187a1c0acb4c773435abf436a7aa77b3a4e2ed78a1ff8d174fb"
PCB = "bd72e44179f90a0c"
WORK_PCB = r"d:\Robot Cortorl\hardware\BLDC_3Motor_FOC_Driver\work\pcb"

def run(args):
    r = subprocess.run([BIN] + args, capture_output=True, text=True, encoding="utf-8", errors="replace")
    return r.returncode, r.stdout, r.stderr

dump_path = os.path.join(WORK_PCB, "board_pre_gnd.json")
run(["pcb", "dump", "--include-copper", "--project", PROJ, "--doc", PCB, "--out", dump_path])
with open(dump_path, "r", encoding="utf-8") as f:
    bd = json.load(f)

# Collect all pads, existing vias, and copper lines for collision avoidance
all_pads = []   # (x, y, rx, ry, net, layer, des, padNum)
smd_gnd_pads = []
th_gnd_pts = []

for c in bd["components"]:
    des = c["designator"]
    for p in c["pads"]:
        w = float(p.get("width") or 20)
        h = float(p.get("height") or 20)
        net = p.get("net") or ""
        layer = p.get("layer")
        pnum = str(p.get("padNumber"))
        all_pads.append((p["x"], p["y"], w/2, h/2, net, layer, des, pnum))
        if net == "GND":
            if layer == 12:
                th_gnd_pts.append((p["x"], p["y"]))
            elif layer == 1:
                # Skip EP thermal pads that already have thermal vias
                if (des == "U2" and pnum == "9") or (des in ("U5", "U6", "U7") and pnum == "41"):
                    continue
                smd_gnd_pads.append((des, pnum, p["x"], p["y"], w, h))

existing_vias = [(v["x"], v["y"], (v.get("diameter") or 24)/2, v.get("net") or "") for v in bd.get("copper", {}).get("vias", [])]
existing_lines = [(l["startX"], l["startY"], l["endX"], l["endY"], (l.get("lineWidth") or 8)/2, l.get("net") or "", l.get("layer")) for l in bd.get("copper", {}).get("lines", [])]

HOLES = [(192, 2568), (3748, 2568), (192, 192), (3748, 192)]

def dist_point_to_seg(px, py, x1, y1, x2, y2):
    vx, vy = x2 - x1, y2 - y1
    l2 = vx*vx + vy*vy
    if l2 == 0:
        return math.hypot(px - x1, py - y1)
    t = max(0.0, min(1.0, ((px - x1)*vx + (py - y1)*vy) / l2))
    return math.hypot(px - (x1 + t*vx), py - (y1 + t*vy))

def seg_intersects_rect(x1, y1, x2, y2, rx0, ry0, rx1, ry1):
    # Sample points along segment for fast conservative check
    steps = max(2, int(math.hypot(x2-x1, y2-y1) / 4))
    for k in range(steps + 1):
        t = k / steps
        x = x1 + t * (x2 - x1)
        y = y1 + t * (y2 - y1)
        if rx0 <= x <= rx1 and ry0 <= y <= ry1:
            return True
    return False

def via_safe(vx, vy, net="GND", vr=12.0, clr=8.5):
    # Board edge margin (outline [0..3940, 0..2760])
    if vx < 30 or vx > 3910 or vy < 30 or vy > 2730:
        return False
    for hx, hy in HOLES:
        if math.hypot(vx - hx, vy - hy) < 75 + vr:
            return False
    for px, py, rx, ry, pnet, player, _, _ in all_pads:
        # Must stay outside pad + clearance (even same-net pad so via-in-pad is avoided!)
        if abs(vx - px) < rx + vr + clr and abs(vy - py) < ry + vr + clr:
            return False
    for ex, ey, er, enet in existing_vias:
        req = (vr + er + 8) if enet != net else (vr + er + 6)
        if math.hypot(vx - ex, vy - ey) < req:
            return False
    for x1, y1, x2, y2, hw, lnet, layer in existing_lines:
        if lnet != net and dist_point_to_seg(vx, vy, x1, y1, x2, y2) < vr + hw + clr:
            return False
    return True

def track_safe(x1, y1, x2, y2, net="GND", hw=5.0, clr=7.5):
    for px, py, rx, ry, pnet, player, _, _ in all_pads:
        if player not in (1, 12) or pnet == net:
            continue
        if seg_intersects_rect(x1, y1, x2, y2, px - rx - hw - clr, py - ry - hw - clr, px + rx + hw + clr, py + ry + hw + clr):
            return False
    for ex, ey, er, enet in existing_vias:
        if enet != net and dist_point_to_seg(ex, ey, x1, y1, x2, y2) < hw + er + clr:
            return False
    for lx1, ly1, lx2, ly2, lhw, lnet, layer in existing_lines:
        if layer == 1 and lnet != net:
            # sample segment
            steps = max(2, int(math.hypot(x2-x1, y2-y1)/5))
            for k in range(steps + 1):
                t = k / steps
                sx, sy = x1 + t*(x2-x1), y1 + t*(y2-y1)
                if dist_point_to_seg(sx, sy, lx1, ly1, lx2, ly2) < hw + lhw + clr:
                    return False
    return True

print(f"Found {len(smd_gnd_pads)} SMD GND pads to fan out (plus {len(th_gnd_pts)} TH GND pads).")

# Connect adjacent GND pads to nearby already-placed GND via (within 65 mil) if reachable cleanly, else place a new GND via
placed_vias = 0
reused_vias = 0
failed_pads = []

# Search candidate offsets around pad outward
for des, pnum, px, py, pw, ph in smd_gnd_pads:
    # Check if already near a GND via (within 45 mil) and cleanly connect
    connected = False
    for ex, ey, er, enet in existing_vias:
        if enet == "GND" and math.hypot(ex - px, ey - py) <= 50:
            if track_safe(px, py, ex, ey, "GND", hw=5.0):
                run(["pcb", "track", "--x1", f"{px:.2f}", "--y1", f"{py:.2f}", "--x2", f"{ex:.2f}", "--y2", f"{ey:.2f}", "--net", "GND", "--width", "10", "--layer", "1", "--project", PROJ, "--doc", PCB])
                existing_lines.append((px, py, ex, ey, 5.0, "GND", 1))
                reused_vias += 1
                connected = True
                break
    if connected:
        continue

    # Try placing new GND via around pad
    # Compute step distances starting just outside pad boundary
    cands = []
    for d in (32, 42, 54, 68, 84):
        for dx, dy in [(0, d), (0, -d), (d, 0), (-d, 0), (d*0.7, d*0.7), (-d*0.7, d*0.7), (d*0.7, -d*0.7), (-d*0.7, -d*0.7)]:
            cands.append((round(px + dx, 1), round(py + dy, 1)))
    for vx, vy in cands:
        if via_safe(vx, vy, "GND") and track_safe(px, py, vx, vy, "GND", hw=5.0):
            rc_v, _, _ = run(["pcb", "via", "--x", str(vx), "--y", str(vy), "--hole", "12", "--diameter", "24", "--net", "GND", "--project", PROJ, "--doc", PCB])
            rc_t, _, _ = run(["pcb", "track", "--x1", f"{px:.2f}", "--y1", f"{py:.2f}", "--x2", str(vx), "--y2", str(vy), "--net", "GND", "--width", "10", "--layer", "1", "--project", PROJ, "--doc", PCB])
            if rc_v == 0 and rc_t == 0:
                existing_vias.append((vx, vy, 12.0, "GND"))
                existing_lines.append((px, py, vx, vy, 5.0, "GND", 1))
                placed_vias += 1
                connected = True
                break
    if not connected:
        failed_pads.append((des, pnum, px, py))

print(f"SMD GND fanout: {placed_vias} new vias, {reused_vias} shared vias, {len(failed_pads)} skipped: {failed_pads}")

# Add perimeter GND stitching vias every ~450 mil safely inset 75 mil from edges
stitch_pts = []
for x in range(420, 3600, 420):
    stitch_pts.append((x, 2700))
    stitch_pts.append((x, 60))
for y in range(420, 2400, 420):
    stitch_pts.append((60, y))
    stitch_pts.append((3880, y))
perim_count = 0
for vx, vy in stitch_pts:
    if via_safe(vx, vy, "GND", vr=12.0, clr=12.0):
        rc_v, _, _ = run(["pcb", "via", "--x", str(vx), "--y", str(vy), "--hole", "12", "--diameter", "24", "--net", "GND", "--project", PROJ, "--doc", PCB])
        if rc_v == 0:
            existing_vias.append((vx, vy, 12.0, "GND"))
            perim_count += 1
print(f"Perimeter GND stitching vias placed: {perim_count}")

# Lock GND vias/tracks so autorouter won't touch them? Wait: don't lock GND tracks/vias if pour needs to bond, OR lock them and leave GND in --ignore-net! Locking tracks/vias does NOT lock pours!
run(["pcb", "save", "--project", PROJ, "--doc", PCB])
rc_drc, odrc, _ = run(["pcb", "drc", "--project", PROJ, "--doc", PCB, "--json"])
ddrc = json.loads(odrc)
viols = ddrc.get("violations", ddrc.get("result", {}).get("violations", []))
non_conn = [v for v in viols if "Connection" not in str(v.get("rule","")) and "Connection" not in str(v.get("ruleName",""))]
print(f"DRC non-connection violations after GND fanout: {len(non_conn)}")
for v in non_conn[:15]:
    print(" ", v.get("rule"), v.get("net"), v.get("message", "")[:140])
