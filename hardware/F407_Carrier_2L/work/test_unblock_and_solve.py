import json
import sys
import time
import importlib.util

spec = importlib.util.spec_from_file_location("mr", r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\maze_route_21.py")
mr = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mr)

d = json.load(open(r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\pcb_after_short.json", encoding="utf-8"))
by_ref = {c["designator"]: c for c in d["components"]}

def get_pad(ref, num):
    for p in by_ref[ref]["pads"]:
        if str(p["padNumber"]) == str(num):
            return p
    raise KeyError((ref, num))

# Check which unlocked lines belong to the 6 wall nets and check their endpoints
WALL_NETS = {"HALL3_B", "HALL1_B", "CAN1_TX", "HALL2_A", "HALL1_A"}
# Also unlock the +5V branch (unlocked lines of +5V)
extra_targets = [
    ("HALL3_B", ("H_B2", "4"),  ("J_HALL_B", "5")),
    ("HALL3_B", ("J_HALL_B", "5"), ("R_PU3_B", "2")),
    ("HALL1_B", ("H_A2", "9"),  ("J_HALL_B", "3")),
    ("HALL1_B", ("J_HALL_B", "3"), ("R_PU1_B", "2")),
    ("HALL2_A", ("H_A2", "16"), ("J_HALL_A", "4")),
    ("HALL2_A", ("J_HALL_A", "4"), ("R_PU2_A", "2")),
    ("HALL1_A", ("H_A1", "16"), ("J_HALL_A", "3")),
    ("HALL1_A", ("J_HALL_A", "3"), ("R_PU1_A", "2")),
    ("CAN1_TX", ("H_B2", "11"), ("U_CAN", "1")),
]

# Remove unlocked lines/vias of WALL_NETS + unlocked +5V lines from d in memory
orig_lines = d["copper"]["lines"]
orig_vias = d["copper"]["vias"]
removed_lines = [ln for ln in orig_lines if (ln["net"] in WALL_NETS) or (ln["net"] == "+5V" and not ln.get("locked"))]
removed_vias = [v for v in orig_vias if (v["net"] in WALL_NETS) or (v["net"] == "+5V" and not v.get("locked"))]
d["copper"]["lines"] = [ln for ln in orig_lines if ln not in removed_lines]
d["copper"]["vias"] = [v for v in orig_vias if v not in removed_vias]
print(f"Temporarily lifted {len(removed_lines)} tracks & {len(removed_vias)} vias from wall nets")

# Note +5V locked already has L_BUCK:2 -> C_BUCK_OUT1/2/3 -> R_FB1:1 -> D_OR:2; remaining +5V pads are J_ENC_D:2, J_HALL_A:1, J_HALL_B:1, J_HALL_C:1
plus5_targets = [
    ("+5V", ("C_BUCK_OUT3", "1"), ("J_ENC_D", "2")),
    ("+5V", ("J_HALL_A", "1"), ("J_HALL_B", "1")),
    ("+5V", ("J_HALL_B", "1"), ("J_HALL_C", "1")),
    ("+5V", ("J_HALL_C", "1"), ("J_ENC_D", "2")),
]

# Route CAN1_TX first (0.1s), then previously-hardest PWM_W_D & CS3_B, then remaining CS nets, then PWM/EN/HALL/+5V!
hardest_2 = [
    ("PWM_W_D", ("H_A1", "22"), ("J_DRV_D", "5")),
    ("CS3_B",   ("H_A1", "24"), ("R_CS3_B", "2")),
]
cs_first = [t for t in mr.TARGETS if t[0].startswith("CS") and t[0] != "CS3_B"]
priority_4 = [
    ("PWM_V_A", ("H_A2", "13"), ("J_DRV_A", "7")),
    ("PWM_W_B", ("H_B2", "7"),  ("J_DRV_B", "5")),
]
p4_nets = {"CAN1_TX", "PWM_W_D", "CS3_B"} | {t[0] for t in priority_4}
rest_motor = [t for t in mr.TARGETS if not t[0].startswith("CS") and t[0] not in p4_nets]
rest_extra = [t for t in extra_targets if t[0] not in p4_nets]
ALL_SOLVES = [("CAN1_TX", ("H_B2", "11"), ("U_CAN", "1"))] + hardest_2 + cs_first + priority_4 + rest_motor + rest_extra + plus5_targets
skip_nets = {t[0] for t in ALL_SOLVES}
t_grid, v_grid = mr.build_base_grids(d, skip_nets)

# Build target obstacles (all pads on skip_nets, plus remaining copper on skip_nets like locked +5V and R_CS<->C_CS)
all_target_pads = []
for comp in d["components"]:
    for p in comp["pads"]:
        if p.get("net", "") in skip_nets:
            all_target_pads.append((p["net"], p))
target_lines = [ln for ln in d["copper"]["lines"] if ln.get("net", "") in skip_nets]
target_vias = [v for v in d["copper"]["vias"] if v.get("net", "") in skip_nets]

# Route wall+plus5 LAST so the 21 motor nets escape cleanly first!
routed = []
fails = []
for net, a, b in ALL_SOLVES:
    p1, p2 = get_pad(*a), get_pad(*b)
    tg = [bytearray(t_grid[0]), bytearray(t_grid[1])]
    vg = [bytearray(v_grid[0]), bytearray(v_grid[1])]
    for onet, op in all_target_pads:
        if onet == net:
            continue
        ly = op.get("layer", 12)
        for l in ((0, 1) if ly == 12 else ([0] if ly == 1 else [1])):
            mr.paint_pad(tg[l], op, mr.T_EXPAND + 6.0)
            mr.paint_pad(vg[l], op, mr.V_EXPAND + 4.0)
    for ln in target_lines:
        if ln.get("net") == net:
            continue
        l = 0 if ln["layer"] == 1 else 1
        mr.paint_seg(tg[l], ln["startX"], ln["startY"], ln["endX"], ln["endY"], ln["lineWidth"] / 2.0 + mr.T_EXPAND)
        mr.paint_seg(vg[l], ln["startX"], ln["startY"], ln["endX"], ln["endY"], ln["lineWidth"] / 2.0 + mr.V_EXPAND)
    for v in target_vias:
        if v.get("net") == net:
            continue
        for l in (0, 1):
            mr.paint_circle(tg[l], v["x"], v["y"], v["diameter"] / 2.0 + mr.T_EXPAND)
            mr.paint_circle(vg[l], v["x"], v["y"], v["diameter"] / 2.0 + mr.V_EXPAND)

    res, msg = mr.astar_route(tg, vg, p1, p2)
    if res is None:
        res, msg = mr.astar_route(tg, vg, p2, p1)
    if res is None:
        print(f"  FAIL {net} ({a}->{b}): {msg}", flush=True)
        fails.append((net, a, b, msg))
    else:
        segs, vias = res
        print(f"  OK   {net:10s} ({a[0]}.{a[1]}->{b[0]}.{b[1]}): {msg}", flush=True)
        routed.append((net, segs, vias))
        mr.add_net_obstacles(t_grid, v_grid, [], segs, vias)

print(f"Total solved: {len(routed)}/{len(ALL_SOLVES)}, fails={len(fails)}")
with open(r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\unblock_plan.json", "w", encoding="utf-8") as f:
    json.dump({
        "delete_line_ids": [ln["primitiveId"] for ln in removed_lines],
        "delete_via_ids": [v["primitiveId"] for v in removed_vias],
        "routed": [{"net": n, "segs": s, "vias": v} for n, s, v in routed],
        "failed_nets": [x[0] for x in fails],
    }, f, indent=2)
print("Saved unblock_plan.json!", flush=True)

if "--apply" in sys.argv:
    import subprocess
    EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
    WIN = sys.argv[sys.argv.index("--apply") + 1]
    PCB = "86cbf146df172191"
    def rcli(args, check=True):
        r = subprocess.run([EXE] + args + ["--window", WIN, "--doc", PCB], capture_output=True, text=True, encoding="utf-8", errors="replace")
        if check and r.returncode != 0:
            raise RuntimeError(f"{' '.join(args)}\n{r.stdout}\n{r.stderr}")
        return r.stdout
    del_l = [ln["primitiveId"] for ln in removed_lines]
    del_v = [v["primitiveId"] for v in removed_vias]
    if del_l:
        print(f"Deleting {len(del_l)} blocking tracks...", flush=True)
        rcli(["pcb", "track-delete", "--ids", ",".join(del_l)], check=False)
    if del_v:
        print(f"Deleting {len(del_v)} blocking vias...", flush=True)
        rcli(["pcb", "via-delete", "--ids", ",".join(del_v)], check=False)
    tot_s = sum(len(s) for _, s, _ in routed)
    tot_v = sum(len(v) for _, _, v in routed)
    print(f"Writing {tot_s} tracks and {tot_v} vias...", flush=True)
    for n, segs, vias in routed:
        for vx, vy in vias:
            rcli(["pcb", "via", "--net", n, "--x", str(round(vx, 2)), "--y", str(round(vy, 2)), "--hole", str(mr.VIA_HOLE), "--diameter", str(mr.VIA_DIA)])
        for l, x1, y1, x2, y2 in segs:
            rcli(["pcb", "track", "--net", n, "--layer", str(1 if l == 0 else 2), "--width", str(mr.TRACE_W),
                  "--x1", str(round(x1, 2)), "--y1", str(round(y1, 2)), "--x2", str(round(x2, 2)), "--y2", str(round(y2, 2))])
    rcli(["pcb", "save"])
    rcli(["doc", "reload"])
    print("Applied and reloaded PCB1!", flush=True)
