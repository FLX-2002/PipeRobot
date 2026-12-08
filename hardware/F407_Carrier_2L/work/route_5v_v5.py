import json
import math
import subprocess
import sys

sys.path.insert(0, r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work")
import solve_all_v4 as s4

mr = s4.mr
WORK = r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work"
EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
PROJ = "55b4d46b5afa4e7f81e35e14e34f89f7"
DOC = "86cbf146df172191"


def cli(args, check=True):
    r = subprocess.run([EXE] + args + ["--project", PROJ, "--doc", DOC], capture_output=True, text=True, encoding="utf-8")
    if check and r.returncode != 0:
        raise RuntimeError(f"CLI FAIL {args}: {r.stdout}\n{r.stderr}")
    return r.stdout


def peel_dead_vm24v_leaves(d):
    # Iteratively peel degree-1 copper vertices of VM_24V that are not pads
    pad_pts = []
    for c in d["components"]:
        for p in c["pads"]:
            if p.get("net") == "VM_24V":
                pad_pts.append((p["x"], p["y"], p.get("layer", 12)))

    lines = [ln for ln in d["copper"]["lines"] if ln.get("net") == "VM_24V"]
    vias = [v for v in d["copper"]["vias"] if v.get("net") == "VM_24V"]
    del_t = set()
    del_v = set()

    def is_pad(x, y, ly):
        for px, py, ply in pad_pts:
            if (ply == 12 or ply == ly) and math.hypot(px - x, py - y) < 8.0:
                return True
        return False

    while True:
        changed = False
        active_lines = [ln for ln in lines if ln["primitiveId"] not in del_t]
        active_vias = [v for v in vias if v["primitiveId"] not in del_v]
        # Build vertex incidence map (x_r, y_r, layer)
        deg = {}
        for ln in active_lines:
            for x, y in ((ln["startX"], ln["startY"]), (ln["endX"], ln["endY"])):
                k = (round(x, 1), round(y, 1), ln["layer"])
                deg.setdefault(k, []).append(("t", ln["primitiveId"]))
        for v in active_vias:
            for ly in (1, 2):
                k = (round(v["x"], 1), round(v["y"], 1), ly)
                deg.setdefault(k, []).append(("v", v["primitiveId"]))

        for ln in active_lines:
            for x, y in ((ln["startX"], ln["startY"]), (ln["endX"], ln["endY"])):
                if is_pad(x, y, ln["layer"]):
                    continue
                # Count nearby touching items (<2 mil) on same layer
                touch = 0
                for oln in active_lines:
                    if oln["primitiveId"] == ln["primitiveId"] or oln["layer"] != ln["layer"]:
                        continue
                    if math.hypot(oln["startX"] - x, oln["startY"] - y) < 2.0 or math.hypot(oln["endX"] - x, oln["endY"] - y) < 2.0:
                        touch += 1
                for ov in active_vias:
                    if ov["primitiveId"] not in del_v and math.hypot(ov["x"] - x, ov["y"] - y) < 2.0:
                        touch += 1
                if touch == 0:
                    del_t.add(ln["primitiveId"])
                    changed = True
                    break
        for ov in active_vias:
            if ov["primitiveId"] in del_v:
                continue
            if is_pad(ov["x"], ov["y"], 12):
                continue
            touch_layers = set()
            for oln in active_lines:
                if oln["primitiveId"] not in del_t:
                    if math.hypot(oln["startX"] - ov["x"], oln["startY"] - ov["y"]) < 2.0 or math.hypot(oln["endX"] - ov["x"], oln["endY"] - ov["y"]) < 2.0:
                        touch_layers.add(oln["layer"])
            if len(touch_layers) == 0:
                del_v.add(ov["primitiveId"])
                changed = True
        if not changed:
            break
    return sorted(del_t), sorted(del_v)


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else "--dry-run"
    cli(["pcb", "dump", "--include-copper", "--out", rf"{WORK}\pcb_v5_mid2.json"])
    d = json.load(open(rf"{WORK}\pcb_v5_mid2.json", encoding="utf-8"))
    print(f"Loaded pcb_v5_mid2.json: {len(d['components'])} components", flush=True)

    # 1. Check 2D bbox collision around J_5V_IN
    j5 = [c for c in d["components"] if c["designator"] == "J_5V_IN"][0]
    jb = j5["bbox"]
    for c in d["components"]:
        if c["designator"] == "J_5V_IN":
            continue
        cb = c.get("bbox") or {}
        if not (jb["maxX"] <= cb.get("minX", 1e9) or cb.get("maxX", -1e9) <= jb["minX"] or jb["maxY"] <= cb.get("minY", 1e9) or cb.get("maxY", -1e9) <= jb["minY"]):
            print("WARN 2D OVERLAP WITH J_5V_IN:", c["designator"], cb)
    print("J_5V_IN bbox:", jb)

    # 2. Peel dead VM_24V leaf spurs left from deleting Buck
    del_vm_t, del_vm_v = peel_dead_vm24v_leaves(d)
    print(f"VM_24V dead leaves to peel: {len(del_vm_t)} tracks, {len(del_vm_v)} vias", flush=True)

    d_sim = json.loads(json.dumps(d))
    d_sim["copper"]["lines"] = [ln for ln in d_sim["copper"]["lines"] if ln["primitiveId"] not in set(del_vm_t)]
    d_sim["copper"]["vias"] = [v for v in d_sim["copper"]["vias"] if v["primitiveId"] not in set(del_vm_v)]

    # 3. Route +5V power connections:
    #    - J_5V_IN.1 (998.4, 3710, L12) -> C_5V_MCU.1 (1375, 3470.6, L1) at w=35 mil
    #    - C_5V_MCU.1 (1375, 3470.6, L1) -> H_B2.1 (1553.4, 3791.3, L12) at w=30 mil
    #    - H_B2.1 (1553.4, 3791.3) -> H_B1.1 (1653.4, 3791.3) at w=30 mil (straight L1)
    #    - H_B2.1 (1553.4, 3791.3) -> (1445, 3820, L1) at w=14 mil (joining south +5V trunk)
    #    Wait: check if 1355,3730 -> 1445,3820 currently exists and if 1330,3730 -> 1355,3730 should be removed!
    cut_5v_stub = []
    for ln in d_sim["copper"]["lines"]:
        if ln.get("net") == "+5V" and max(ln["startX"], ln["endX"]) <= 1355.5 and min(ln["startY"], ln["endY"]) >= 3600:
            cut_5v_stub.append(ln["primitiveId"])
    if cut_5v_stub:
        print(f"Trimming residual +5V stub(s) left of (1355,3730): {cut_5v_stub}")
        d_sim["copper"]["lines"] = [ln for ln in d_sim["copper"]["lines"] if ln["primitiveId"] not in set(cut_5v_stub)]

    all_pads = []
    for c in d_sim["components"]:
        for p in c["pads"]:
            w = float(p.get("width") or 30.0)
            h = float(p.get("height") or 30.0)
            all_pads.append((p["x"], p["y"], w, h))

    routes = [
        ("J_5V_IN.1->C_5V_MCU.1", 35.0, {"x": 998.4, "y": 3710.0, "layer": 12}, {"x": 1375.0, "y": 3470.6, "layer": 1}, True),
        ("C_5V_MCU.1->H_B2.1", 30.0, {"x": 1375.0, "y": 3470.6, "layer": 1}, {"x": 1553.4, "y": 3791.3, "layer": 12}, True),
        ("H_B2.1->H_B1.1", 30.0, {"x": 1553.4, "y": 3791.3, "layer": 12}, {"x": 1653.4, "y": 3791.3, "layer": 12}, True),
        ("C_5V_MCU/H_B2->trunk(1445,3820)", 14.0, {"x": 1375.0, "y": 3470.6, "layer": 1}, {"x": 1445.0, "y": 3820.0, "layer": 1}, False),
    ]
    planned_tracks = []
    planned_vias = []

    for label, tw, p1, p2, lock_flag in routes:
        texp = tw / 2.0 + s4.CLR
        tg, vg = s4.build_base_for_expand(d_sim, skip_nets={"+5V"}, texp=texp)
        for px, py, pw, ph in all_pads:
            mr.paint_pad(vg[0], {"x": px, "y": py, "width": pw, "height": ph, "rotation": 0}, 18.5)
            mr.paint_pad(vg[1], {"x": px, "y": py, "width": pw, "height": ph, "rotation": 0}, 18.5)
        for ev in d_sim["copper"]["vias"]:
            if ev.get("net") == "+5V":
                mr.paint_circle(vg[0], ev["x"], ev["y"], ev["diameter"] / 2.0 + 18.5)
                mr.paint_circle(vg[1], ev["x"], ev["y"], ev["diameter"] / 2.0 + 18.5)
        res, msg = s4.fast_astar(tg, vg, p1, p2, max_iters=250000)
        if res is None:
            res, msg = s4.fast_astar(tg, vg, p2, p1, max_iters=250000)
        if res is None:
            raise RuntimeError(f"FAIL routing +5V {label}: {msg}")
        segs, vias = res
        print(f"  OK {label} (w={tw}): {msg}", flush=True)
        for vx, vy in vias:
            planned_vias.append((vx, vy))
            d_sim["copper"]["vias"].append({"net": "+5V", "x": round(vx, 2), "y": round(vy, 2), "holeDiameter": 12.0, "diameter": 24.0})
        for l, x1, y1, x2, y2 in segs:
            planned_tracks.append((1 if l == 0 else 2, tw, x1, y1, x2, y2, lock_flag))
            d_sim["copper"]["lines"].append({"net": "+5V", "layer": 1 if l == 0 else 2, "lineWidth": tw, "startX": round(x1, 2), "startY": round(y1, 2), "endX": round(x2, 2), "endY": round(y2, 2)})

    if mode != "--apply":
        print("DRY-RUN VERIFIED! Run with --apply to commit.")
        return

    # Apply deletions & new +5V routing
    all_del_t = sorted(set(del_vm_t) | set(cut_5v_stub))
    if all_del_t:
        for i in range(0, len(all_del_t), 100):
            chunk = ",".join(all_del_t[i:i + 100])
            cli(["pcb", "track-lock", "--ids", chunk, "--unlock"], check=False)
            cli(["pcb", "track-delete", "--ids", chunk], check=False)
    if del_vm_v:
        cli(["pcb", "via-delete", "--ids", ",".join(del_vm_v)], check=False)

    for vx, vy in planned_vias:
        cli(["pcb", "via", "--net", "+5V", "--x", str(round(vx, 2)), "--y", str(round(vy, 2)), "--hole", "12", "--diameter", "24"])
    lock_ids = []
    for ly, tw, x1, y1, x2, y2, lflag in planned_tracks:
        out = json.loads(cli(["pcb", "track", "--net", "+5V", "--layer", str(ly), "--width", str(tw), "--x1", str(round(x1, 2)), "--y1", str(round(y1, 2)), "--x2", str(round(x2, 2)), "--y2", str(round(y2, 2))]))
        pid = out.get("result", {}).get("primitiveId")
        if pid and lflag:
            lock_ids.append(pid)
    if lock_ids:
        cli(["pcb", "track-lock", "--ids", ",".join(lock_ids)])

    # Iterative dangling cleanup (GND / VM_24V / +5V stubs)
    for step in range(8):
        chk = json.loads(cli(["pcb", "check", "--json"]))
        r = chk.get("result", chk)
        dangs = [f for f in r.get("findings", []) if f.get("type") == "dangling-end"]
        if not dangs:
            break
        ids = []
        for f in dangs:
            ids.extend(f.get("primitives") or [])
        if not ids:
            break
        print(f"Dangling cleanup step {step}: deleting {len(ids)} stub(s) {ids}")
        cli(["pcb", "track-lock", "--ids", ",".join(ids), "--unlock"], check=False)
        cli(["pcb", "track-delete", "--ids", ",".join(ids)], check=False)

    cli(["pcb", "pour-rebuild"])
    sv = json.loads(cli(["pcb", "save"]))["result"]
    print("Save:", sv)
    drc = json.loads(cli(["pcb", "drc"], check=False))["result"]
    print("DRC after routing:", drc["passed"], [(g["name"], g.get("count")) for g in drc["violations"]])


if __name__ == "__main__":
    main()
