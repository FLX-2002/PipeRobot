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


def pad_box_world(p):
    w = float(p.get("width") or 30.0)
    h = float(p.get("height") or 30.0)
    return (p["x"] - w / 2.0, p["y"] - h / 2.0, p["x"] + w / 2.0, p["y"] + h / 2.0)


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else "--dry-run"
    d = json.load(open(rf"{WORK}\pcb_v4_routed.json", encoding="utf-8"))
    chk = json.load(open(rf"{WORK}\pcb_check_p2in.json", encoding="utf-16"))
    r = chk.get("result", chk)
    vmap = {v["primitiveId"]: v for v in d["copper"]["vias"]}

    # Collect all non-EPAD via-in-pads (IC first, then signals, then GND)
    targets = []
    seen_vid = set()
    for f in r.get("findings", []):
        if f.get("type") != "via-in-pad":
            continue
        msg = f.get("message", "")
        if "U_BUCK.9" in msg:
            continue
        pad_ref = msg.split("pad ")[1].split(" ")[0]
        for pid in f.get("primitives", []):
            if pid in vmap and pid not in seen_vid and not vmap[pid].get("locked"):
                seen_vid.add(pid)
                is_ic = pad_ref.startswith("U_")
                is_gnd = vmap[pid].get("net") == "GND"
                targets.append((0 if is_ic else (1 if not is_gnd else 2), pid, pad_ref))
    targets.sort()

    all_pads = []
    for c in d["components"]:
        for p in c["pads"]:
            all_pads.append((c["designator"], p, pad_box_world(p)))

    d_sim = json.loads(json.dumps(d))
    del_via_ids = set()
    del_track_ids = set()
    added_vias = []
    added_segs = []
    fixed_list = []
    skipped_list = []

    # Cache base per net-width? Actually 45 vias is fast enough if we cache or run per-via incrementally.
    for _, vid, pad_ref in targets:
        v = vmap[vid]
        net = v.get("net")
        vx0, vy0 = v["x"], v["y"]

        # Find touching tracks of same net currently in d_sim
        touching_ids = []
        anchors = []
        for ln in d_sim["copper"]["lines"]:
            if ln.get("net") != net or ln.get("locked"):
                continue
            sx, sy, ex, ey = ln["startX"], ln["startY"], ln["endX"], ln["endY"]
            d1 = math.hypot(sx - vx0, sy - vy0)
            d2 = math.hypot(ex - vx0, ey - vy0)
            if d1 < 1.0 or d2 < 1.0:
                # Never delete a track whose OTHER end sits at another target via not yet processed?
                # Wait: if we process sequentially and update d_sim, other endpoints stay valid!
                pid_l = ln.get("primitiveId")
                if pid_l:
                    touching_ids.append(pid_l)
                ox, oy = (ex, ey) if d1 < 1.0 else (sx, sy)
                anchors.append((ox, oy, ln["layer"], ln["lineWidth"]))

        # If any touching track is locked, skip modifying this via safely
        has_locked_touch = False
        for ln in d_sim["copper"]["lines"]:
            if ln.get("net") == net and ln.get("locked"):
                if math.hypot(ln["startX"] - vx0, ln["startY"] - vy0) < 1.0 or math.hypot(ln["endX"] - vx0, ln["endY"] - vy0) < 1.0:
                    has_locked_touch = True
                    break
        if has_locked_touch or not anchors:
            skipped_list.append((pad_ref, vid, "locked_touch or no anchors"))
            continue

        # Ensure host pad is anchored on its layer
        href, hnum = pad_ref.split(".")
        host_pad = None
        for cref, p, _ in all_pads:
            if cref == href and str(p.get("padNumber")) == hnum:
                host_pad = p
                break
        tw = max([a[3] for a in anchors] + [s4.net_width(net)])
        if net == "GND":
            tw = max(tw, 10.0)
        if host_pad is not None:
            hly = host_pad.get("layer", 1)
            if hly in (1, 2):
                if not any(math.hypot(ox - host_pad["x"], oy - host_pad["y"]) < 25.0 and ly == hly for ox, oy, ly, _ in anchors):
                    anchors.insert(0, (host_pad["x"], host_pad["y"], hly, tw))

        # Test removing this via + its touching tracks in a scratch copy
        d_try = json.loads(json.dumps(d_sim))
        tset = set(touching_ids)
        d_try["copper"]["lines"] = [ln for ln in d_try["copper"]["lines"] if ln.get("primitiveId") not in tset]
        d_try["copper"]["vias"] = [vv for vv in d_try["copper"]["vias"] if vv.get("primitiveId") != vid]

        texp = tw / 2.0 + s4.CLR
        tg, vg = s4.build_base_for_expand(d_try, skip_nets={net}, texp=texp)
        for _, _, (x0, y0, x1, y1) in all_pads:
            mr.paint_pad(vg[0], {"x": (x0 + x1) / 2.0, "y": (y0 + y1) / 2.0, "width": x1 - x0, "height": y1 - y0, "rotation": 0}, 18.5)
            mr.paint_pad(vg[1], {"x": (x0 + x1) / 2.0, "y": (y0 + y1) / 2.0, "width": x1 - x0, "height": y1 - y0, "rotation": 0}, 18.5)
        for ev in d_try["copper"]["vias"]:
            if ev.get("net") == net:
                mr.paint_circle(vg[0], ev["x"], ev["y"], ev["diameter"] / 2.0 + 18.5)
                mr.paint_circle(vg[1], ev["x"], ev["y"], ev["diameter"] / 2.0 + 18.5)

        cands = []
        for dx in range(-120, 125, 5):
            for dy in range(-120, 125, 5):
                nx = round((vx0 + dx) / 5.0) * 5.0
                ny = round((vy0 + dy) / 5.0) * 5.0
                cx, cy = int(nx / 5.0), int(ny / 5.0)
                if 5 <= cx < mr.NX - 5 and 5 <= cy < mr.NY - 5:
                    idx = cx * mr.NY + cy
                    if not vg[0][idx] and not vg[1][idx] and not tg[0][idx] and not tg[1][idx]:
                        cands.append((math.hypot(nx - vx0, ny - vy0), nx, ny))
        cands.sort()

        chosen = None
        for _, nx, ny in cands[:18]:
            all_ok = True
            sol_segs = []
            extra_vias = [(nx, ny)]
            via_p = {"x": nx, "y": ny, "layer": 12}
            for ox, oy, ly, _ in anchors:
                if math.hypot(ox - nx, oy - ny) < 1.0:
                    continue
                res, _ = s4.fast_astar(tg, vg, {"x": nx, "y": ny, "layer": ly}, {"x": ox, "y": oy, "layer": ly}, max_iters=80000)
                if res is None:
                    res, _ = s4.fast_astar(tg, vg, via_p, {"x": ox, "y": oy, "layer": ly}, max_iters=80000)
                if res is None:
                    all_ok = False
                    break
                sol_segs.extend(res[0])
                extra_vias.extend(res[1])
            if all_ok:
                chosen = (nx, ny, sol_segs, extra_vias)
                break

        if chosen is None:
            skipped_list.append((pad_ref, vid, f"no fanout ({len(cands)} cands)"))
            print(f"SKIP {pad_ref:12s} ({net:9s}) @ ({vx0},{vy0})", flush=True)
            continue

        nx, ny, sol_segs, extra_vias = chosen
        uniq_vias = []
        for vx, vy in extra_vias:
            if not any(math.hypot(vx - ux, vy - uy) < 2.0 for ux, uy in uniq_vias):
                uniq_vias.append((vx, vy))
        # Commit to d_sim!
        # Note: if an original track was already synthetic (no primitiveId), keep it removed by matching geometry?
        # Here we avoid deleting synthetic tracks by setting new tracks' primitiveId=None and only adding!
        # Wait: touching_ids only contains original tracks with primitiveId!
        # What if a later target touches a synthetic track we added earlier? Let's assign synthetic IDs "syn_..." so d_sim tracks them, and map syn IDs on apply!
        d_sim = d_try
        for tid in touching_ids:
            if tid.startswith("syn_"):
                added_segs[:] = [x for x in added_segs if x[0] != tid]
            else:
                del_track_ids.add(tid)
        if vid.startswith("syn_"):
            added_vias[:] = [x for x in added_vias if x[0] != vid]
        else:
            del_via_ids.add(vid)

        for vx, vy in uniq_vias:
            svid = f"syn_v_{len(added_vias)}"
            added_vias.append((svid, net, vx, vy))
            vv = {"primitiveId": svid, "net": net, "x": round(vx, 2), "y": round(vy, 2), "holeDiameter": 12.0, "diameter": 24.0}
            d_sim["copper"]["vias"].append(vv)
            vmap[svid] = vv
        for l, x1, y1, x2, y2 in sol_segs:
            stid = f"syn_t_{len(added_segs)}"
            added_segs.append((stid, net, 1 if l == 0 else 2, tw, x1, y1, x2, y2))
            d_sim["copper"]["lines"].append({
                "primitiveId": stid, "net": net, "layer": 1 if l == 0 else 2, "lineWidth": tw,
                "startX": round(x1, 2), "startY": round(y1, 2), "endX": round(x2, 2), "endY": round(y2, 2),
            })
        fixed_list.append((pad_ref, net, (vx0, vy0), (nx, ny)))
        print(f"OK   {pad_ref:12s} ({net:9s}): ({vx0},{vy0}) -> ({nx},{ny}) [segs={len(sol_segs)}, vias={len(uniq_vias)}]", flush=True)

    print(f"\nSUMMARY: fixed={len(fixed_list)}/{len(targets)}, skipped={len(skipped_list)}")
    for s in skipped_list:
        print("  SKIPPED:", s)

    if mode != "--apply":
        return

    print(f"Deleting {len(del_via_ids)} vias & {len(del_track_ids)} tracks...", flush=True)
    vlist = sorted(del_via_ids)
    for i in range(0, len(vlist), 100):
        cli(["pcb", "via-delete", "--ids", ",".join(vlist[i:i + 100])])
    tlist = sorted(del_track_ids)
    for i in range(0, len(tlist), 100):
        cli(["pcb", "track-delete", "--ids", ",".join(tlist[i:i + 100])])

    print(f"Creating {len(added_vias)} off-pad vias & {len(added_segs)} tracks...", flush=True)
    for _, net, vx, vy in added_vias:
        cli(["pcb", "via", "--net", net, "--x", str(round(vx, 2)), "--y", str(round(vy, 2)), "--hole", "12", "--diameter", "24"])
    for _, net, ly, tw, x1, y1, x2, y2 in added_segs:
        cli([
            "pcb", "track", "--net", net, "--layer", str(ly), "--width", str(tw),
            "--x1", str(round(x1, 2)), "--y1", str(round(y1, 2)), "--x2", str(round(x2, 2)), "--y2", str(round(y2, 2)),
        ])

    cli(["pcb", "pour-rebuild"])
    sv = json.loads(cli(["pcb", "save"]))["result"]
    print("Save:", sv)


if __name__ == "__main__":
    main()
