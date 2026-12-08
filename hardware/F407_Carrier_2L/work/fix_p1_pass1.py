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

IC_VIAS = [
    ("c53a7ede8ee36367", "U_BUCK.5"),
    ("177a5f0fdf5a2489", "U_CAN.3"),
    ("8b467272285cf5e8", "U_CAN.2"),
    ("06292d20521dfd26", "U_ENC.2"),
    ("4fe01823eee97373", "U_ENC.3"),
    ("c622a288a263baa3", "U_ENC.5"),
    ("2efaa4847e07b678", "U_ENC.12"),
    ("078a0a66bdaf4c35", "U_ENC.15"),
]
# U_ENC.14 (878b3bd01f41baa3) and U_ENC.16 (e1e110fc9ac4f8b1) only dropped to L2 for 65a250b85e9cae2b;
# deleting those 2 vias + L2 track leaves both pins routed on L1, then we re-bridge +3V3 outside U_ENC pads.
KEEP_L1_TRACKS = {"77ebbbe67c9c7052", "7c8a5332f31b6761", "e383d1af84e74cea", "cf9c31246c35c906"}
EXTRA_DEL_VIAS = {"e1e110fc9ac4f8b1", "878b3bd01f41baa3"}
EXTRA_DEL_TRACKS = {"65a250b85e9cae2b"}

WIDEN_TRACKS = [
    ("83e2335ae2631c26", "BUCK_SW", 1, 1065, 3474.5, 1065, 3515, 24.0),
    ("23d71be9246ce50f", "BUCK_SW", 1, 1065, 3515, 1000, 3515, 24.0),
    ("8604b3758ec19769", "VM_24V", 1, 1107.3, 3120, 1115, 3127.7, 22.0),
    ("e381d2819edc2dd9", "VM_24V", 1, 1115, 3127.7, 1115, 3245.5, 22.0),
]


def cli(args, check=True):
    r = subprocess.run([EXE] + args + ["--project", PROJ, "--doc", DOC], capture_output=True, text=True, encoding="utf-8")
    if check and r.returncode != 0:
        raise RuntimeError(f"CLI FAIL {args}: {r.stdout}\n{r.stderr}")
    return r.stdout


def pad_box_world(p):
    # Note: EasyEDA pcb dump width/height are already world-axis aligned
    w = float(p.get("width") or 30.0)
    h = float(p.get("height") or 30.0)
    return (p["x"] - w / 2.0, p["y"] - h / 2.0, p["x"] + w / 2.0, p["y"] + h / 2.0)


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else "--dry-run"
    d = json.load(open(rf"{WORK}\pcb_v4_routed.json", encoding="utf-8"))

    # Collect pads (world aligned) for off-pad via clearance check (drill outside pad + 18 mil)
    all_pads = []
    for c in d["components"]:
        for p in c["pads"]:
            all_pads.append((c["designator"], p, pad_box_world(p)))

    vmap = {v["primitiveId"]: v for v in d["copper"]["vias"]}
    target_vid_set = {vid for vid, _ in IC_VIAS} | EXTRA_DEL_VIAS

    # Build deletion set: the 10 vias + every track whose start or end sits at one of those 10 vias
    del_via_ids = set(target_vid_set)
    del_track_ids = set(EXTRA_DEL_TRACKS)
    via_endpoints = {}  # vid -> list of (other_x, other_y, layer, width)

    for ln in d["copper"]["lines"]:
        if ln["primitiveId"] in KEEP_L1_TRACKS:
            continue
        net = ln.get("net") or ""
        sx, sy = ln["startX"], ln["startY"]
        ex, ey = ln["endX"], ln["endY"]
        for vid, _ in IC_VIAS:
            v = vmap[vid]
            if net != v.get("net"):
                continue
            d1 = math.hypot(sx - v["x"], sy - v["y"])
            d2 = math.hypot(ex - v["x"], ey - v["y"])
            if d1 < 1.0 or d2 < 1.0:
                del_track_ids.add(ln["primitiveId"])
                ox, oy = (ex, ey) if d1 < 1.0 else (sx, sy)
                # Ignore tiny sub-1mil stub that only stays inside same via, unless it is the pad anchor!
                via_endpoints.setdefault(vid, []).append((ox, oy, ln["layer"], ln["lineWidth"]))

    # Special handling: U_ENC.14 (590, 2695) and U_ENC.16 (590, 2595) share L2 segment (590,2695)->(590,2595)
    # Remove self-to-self between those two vias from their endpoint targets, and reconnect them as part of +3V3!
    for vid, _ in IC_VIAS:
        v = vmap[vid]
        cleaned = []
        for ox, oy, ly, lw in via_endpoints.get(vid, []):
            hits_other = False
            for ovid in target_vid_set:
                if ovid != vid:
                    ov = vmap[ovid]
                    if ov.get("net") == v.get("net") and math.hypot(ox - ov["x"], oy - ov["y"]) < 1.0:
                        hits_other = True
                        break
            if not hits_other:
                cleaned.append((ox, oy, ly, lw))
        via_endpoints[vid] = cleaned

    # Offline simulation board excluding deleted tracks/vias
    d_sim = json.loads(json.dumps(d))
    d_sim["copper"]["lines"] = [ln for ln in d_sim["copper"]["lines"] if ln["primitiveId"] not in del_track_ids]
    d_sim["copper"]["vias"] = [v for v in d_sim["copper"]["vias"] if v["primitiveId"] not in del_via_ids]

    # Also update widened widths in d_sim
    widen_ids = {t[0] for t in WIDEN_TRACKS}
    for ln in d_sim["copper"]["lines"]:
        for tid, _, _, _, _, _, _, nw in WIDEN_TRACKS:
            if ln["primitiveId"] == tid:
                ln["lineWidth"] = nw

    added_vias = []
    added_segs = []

    # Process each IC via, keeping newly placed vias/tracks in d_sim so later ones stay clear
    for vid, label in IC_VIAS:
        v = vmap[vid]
        net = v.get("net")
        vx0, vy0 = v["x"], v["y"]
        pts = via_endpoints[vid]
        # Width to use: max of touching widths or net_width
        tw = max([p[3] for p in pts] + [s4.net_width(net)])
        if net == "GND":
            tw = max(tw, 10.0)
        texp = tw / 2.0 + s4.CLR

        # Build grid blocking all OTHER nets (plus GND copper if net != GND, wait: skip_nets={net} allows touching same-net tracks/pads!)
        tg, vg = s4.build_base_for_expand(d_sim, skip_nets={net}, texp=texp)
        # Ensure vg blocks ALL pads (even same-net!) by at least 18 mil outside pad copper -> ZERO via-in-pad!
        for _, p, (x0, y0, x1, y1) in all_pads:
            mr.paint_pad(vg[0], {"x": (x0 + x1) / 2.0, "y": (y0 + y1) / 2.0, "width": x1 - x0, "height": y1 - y0, "rotation": 0}, 18.0)
            mr.paint_pad(vg[1], {"x": (x0 + x1) / 2.0, "y": (y0 + y1) / 2.0, "width": x1 - x0, "height": y1 - y0, "rotation": 0}, 18.0)
        # Also keep new vias >= 28 mil away from existing same-net vias (avoid overlapping vias!)
        for ev in d_sim["copper"]["vias"]:
            if ev.get("net") == net:
                mr.paint_circle(vg[0], ev["x"], ev["y"], ev["diameter"] / 2.0 + 18.0)
                mr.paint_circle(vg[1], ev["x"], ev["y"], ev["diameter"] / 2.0 + 18.0)

        # Find candidate off-pad via spots (sorted by distance to vx0, vy0)
        cands = []
        for dx in range(-150, 155, 5):
            for dy in range(-150, 155, 5):
                nx = round((vx0 + dx) / 5.0) * 5.0
                ny = round((vy0 + dy) / 5.0) * 5.0
                cx, cy = int(nx / 5.0), int(ny / 5.0)
                if 5 <= cx < mr.NX - 5 and 5 <= cy < mr.NY - 5:
                    idx = cx * mr.NY + cy
                    if not vg[0][idx] and not vg[1][idx] and not tg[0][idx] and not tg[1][idx]:
                        cands.append((math.hypot(nx - vx0, ny - vy0), nx, ny))
        cands.sort()

        # Check which pad this via was sitting on (or near) so we definitely anchor back to the pad!
        host_ref, host_num = label.split(".")
        host_pad = None
        for cref, p, _ in all_pads:
            if cref == host_ref and str(p.get("padNumber")) == host_num:
                host_pad = p
                break

        anchors_to_connect = list(pts)
        if host_pad is not None:
            # Make sure host_pad center on Layer 1 is connected if none of pts is already inside host_pad
            if not any(math.hypot(ox - host_pad["x"], oy - host_pad["y"]) < 25.0 and ly == 1 for ox, oy, ly, _ in anchors_to_connect):
                anchors_to_connect.insert(0, (host_pad["x"], host_pad["y"], 1, tw))

        # Test top 20 candidate via locations until all anchors connect cleanly from the new via!
        chosen = None
        for _, nx, ny in cands[:25]:
            all_ok = True
            sol_segs = []
            extra_vias = [(nx, ny)]
            # Route from new via (nx, ny) to each anchor (ox, oy, ly)
            # We temporarily allow staying on layer ly (or using a via if needed, though staying on ly is ideal!)
            via_p = {"x": nx, "y": ny, "layer": 12}
            tg_loc = [bytearray(tg[0]), bytearray(tg[1])]
            vg_loc = [bytearray(vg[0]), bytearray(vg[1])]
            # Add L1+L2 connection check: each anchor (ox, oy, ly) routed from {"x": nx, "y": ny, "layer": ly} -> {"x": ox, "y": oy, "layer": ly}
            for ox, oy, ly, _ in anchors_to_connect:
                if math.hypot(ox - nx, oy - ny) < 1.0:
                    continue
                res, _ = s4.fast_astar(tg_loc, vg_loc, {"x": nx, "y": ny, "layer": ly}, {"x": ox, "y": oy, "layer": ly}, max_iters=120000)
                if res is None:
                    # Fallback allowing layer hop
                    res, _ = s4.fast_astar(tg_loc, vg_loc, via_p, {"x": ox, "y": oy, "layer": ly}, max_iters=120000)
                if res is None:
                    all_ok = False
                    break
                segs_i, vias_i = res
                sol_segs.extend(segs_i)
                extra_vias.extend(vias_i)
            if all_ok:
                # Special: if U_ENC.14 and U_ENC.16 share +3V3, connect new U_ENC.14 via to new U_ENC.16 via on L2!
                chosen = (nx, ny, sol_segs, extra_vias)
                break

        if chosen is None:
            print(f"FAIL {label} ({vid}, {net}) @ ({vx0},{vy0}): could not dog-bone any of {len(cands)} spots!")
            sys.exit(2)

        nx, ny, sol_segs, extra_vias = chosen
        # Deduplicate extra_vias
        uniq_vias = []
        for vx, vy in extra_vias:
            if not any(math.hypot(vx - ux, vy - uy) < 2.0 for ux, uy in uniq_vias):
                uniq_vias.append((vx, vy))

        print(f"OK {label:10s} {net:8s}: via ({vx0},{vy0}) -> ({nx},{ny}), segs={len(sol_segs)}, vias={len(uniq_vias)}")
        for vx, vy in uniq_vias:
            added_vias.append((net, vx, vy))
            d_sim["copper"]["vias"].append({"net": net, "x": round(vx, 2), "y": round(vy, 2), "holeDiameter": 12.0, "diameter": 24.0})
        for l, x1, y1, x2, y2 in sol_segs:
            added_segs.append((net, 1 if l == 0 else 2, tw, x1, y1, x2, y2))
            d_sim["copper"]["lines"].append({
                "net": net, "layer": 1 if l == 0 else 2, "lineWidth": tw,
                "startX": round(x1, 2), "startY": round(y1, 2), "endX": round(x2, 2), "endY": round(y2, 2),
            })

    # Reconnect +3V3 subnet A <-> subnet B without placing any via on pads
    compA_keys = {("H_B1", "2"), ("H_B2", "2"), ("C_ENC", "1"), ("U_ENC", "14"), ("U_ENC", "4")}
    compB_keys = {
        ("U_CAN", "3"), ("C_CAN", "1"), ("U_ENC", "16"),
        ("R_PU1_A", "1"), ("R_PU1_B", "1"), ("R_PU1_C", "1"),
        ("R_PU2_A", "1"), ("R_PU2_B", "1"), ("R_PU2_C", "1"),
        ("R_PU3_A", "1"), ("R_PU3_B", "1"), ("R_PU3_C", "1"),
    }
    compA_pts = [("mid14", 730.0, 2695.0, 1), ("mid14_L", 570.0, 2715.0, 1)]
    compB_pts = [("knee16", 345.0, 2350.0, 1)]
    for c in d_sim["components"]:
        ref = c["designator"]
        for p in c["pads"]:
            key = (ref, str(p.get("padNumber")))
            if key in compA_keys:
                compA_pts.append((f"{ref}.{key[1]}", float(p["x"]), float(p["y"]), p.get("layer", 12)))
            elif key in compB_keys:
                compB_pts.append((f"{ref}.{key[1]}", float(p["x"]), float(p["y"]), p.get("layer", 12)))

    pairs = []
    for na, ax, ay, al in compA_pts:
        for nb, bx, by, bl in compB_pts:
            pairs.append((math.hypot(ax - bx, ay - by), na, ax, ay, al, nb, bx, by, bl))
    pairs.sort()

    res = None
    bw_used = 14.0
    msg = "no pair tried"
    for bw in (14.0, 12.0):
        tg, vg = s4.build_base_for_expand(d_sim, skip_nets={"+3V3"}, texp=bw / 2.0 + s4.CLR)
        for _, _, (x0, y0, x1, y1) in all_pads:
            mr.paint_pad(vg[0], {"x": (x0 + x1) / 2.0, "y": (y0 + y1) / 2.0, "width": x1 - x0, "height": y1 - y0, "rotation": 0}, 18.0)
            mr.paint_pad(vg[1], {"x": (x0 + x1) / 2.0, "y": (y0 + y1) / 2.0, "width": x1 - x0, "height": y1 - y0, "rotation": 0}, 18.0)
        for ev in d_sim["copper"]["vias"]:
            if ev.get("net") == "+3V3":
                mr.paint_circle(vg[0], ev["x"], ev["y"], ev["diameter"] / 2.0 + 18.0)
                mr.paint_circle(vg[1], ev["x"], ev["y"], ev["diameter"] / 2.0 + 18.0)
        for _, na, ax, ay, al, nb, bx, by, bl in pairs[:5]:
            res, msg = s4.fast_astar(tg, vg, {"x": ax, "y": ay, "layer": al}, {"x": bx, "y": by, "layer": bl}, max_iters=120000)
            if res is None:
                res, msg = s4.fast_astar(tg, vg, {"x": bx, "y": by, "layer": bl}, {"x": ax, "y": ay, "layer": al}, max_iters=120000)
            if res is not None:
                bw_used = bw
                print(f"OK +3V3 bridge (w={bw}) {na} ({ax},{ay}) <-> {nb} ({bx},{by}): {msg}")
                break
        if res is not None:
            break

    extra_del_vias = set()
    extra_del_tracks = set()
    if res is None:
        print("No zero-rip +3V3 bridge found; running soft-A* to rip minimum blocking signal net(s)...", flush=True)
        rip_cand = {}
        texp_b = 14.0 / 2.0 + s4.CLR
        so = [s4.array("h", [-1]) * (mr.NX * mr.NY), s4.array("h", [-1]) * (mr.NX * mr.NY)]
        d_hard = json.loads(json.dumps(d_sim))
        keep_lines = []
        protected = {"+3V3", "GND", "VM_24V", "VM_RAW", "+5V", "+5V_MCU", "BUCK_SW", "BUCK_BOOT"}
        for ln in d_sim["copper"]["lines"]:
            net = ln.get("net") or ""
            if net and net not in protected and not ln.get("locked"):
                tag = rip_cand.setdefault(net, len(rip_cand))
                l = 0 if ln["layer"] == 1 else 1
                s4.paint_seg_tag(so[l], tag, ln["startX"], ln["startY"], ln["endX"], ln["endY"], ln["lineWidth"] / 2.0 + texp_b)
            else:
                keep_lines.append(ln)
        d_hard["copper"]["lines"] = keep_lines
        tg_h, vg_h = s4.build_base_for_expand(d_hard, skip_nets={"+3V3"}, texp=texp_b)
        for _, _, (x0, y0, x1, y1) in all_pads:
            mr.paint_pad(vg_h[0], {"x": (x0 + x1) / 2.0, "y": (y0 + y1) / 2.0, "width": x1 - x0, "height": y1 - y0, "rotation": 0}, 18.0)
            mr.paint_pad(vg_h[1], {"x": (x0 + x1) / 2.0, "y": (y0 + y1) / 2.0, "width": x1 - x0, "height": y1 - y0, "rotation": 0}, 18.0)
        for ev in d_sim["copper"]["vias"]:
            if ev.get("net") == "+3V3":
                mr.paint_circle(vg_h[0], ev["x"], ev["y"], ev["diameter"] / 2.0 + 18.0)
                mr.paint_circle(vg_h[1], ev["x"], ev["y"], ev["diameter"] / 2.0 + 18.0)
        rev = {v: k for k, v in rip_cand.items()}
        best_soft = None
        for _, na, ax, ay, al, nb, bx, by, bl in pairs[:10]:
            sres, smsg = s4.fast_astar(tg_h, vg_h, {"x": ax, "y": ay, "layer": al}, {"x": bx, "y": by, "layer": bl}, max_iters=300000, soft_owner=so)
            if sres is not None:
                cand = (len(sres[1]), na, ax, ay, al, nb, bx, by, bl, [rev[t] for t in sres[1]], smsg)
                if best_soft is None or cand[0] < best_soft[0]:
                    best_soft = cand
                    if cand[0] <= 2:
                        break
        if best_soft is None:
            print("FAIL: soft-A* found no +3V3 bridge!")
            sys.exit(2)
        _, na, ax, ay, al, nb, bx, by, bl, rip_nets_list, smsg = best_soft
        rip_nets = set(rip_nets_list)
        print(f"Soft +3V3 bridge {na}<->{nb}: {smsg}, ripping {sorted(rip_nets)}", flush=True)
        for ln in list(d_sim["copper"]["lines"]):
            pid = ln.get("primitiveId")
            if pid and ln.get("net") in rip_nets and not ln.get("locked"):
                extra_del_tracks.add(pid)
        for v in list(d_sim["copper"]["vias"]):
            pid = v.get("primitiveId")
            if pid and v.get("net") in rip_nets and not v.get("locked"):
                extra_del_vias.add(pid)
        d_sim["copper"]["lines"] = [ln for ln in d_sim["copper"]["lines"] if ln.get("primitiveId") not in extra_del_tracks]
        d_sim["copper"]["vias"] = [v for v in d_sim["copper"]["vias"] if v.get("primitiveId") not in extra_del_vias]

        # Route +3V3 bridge hard now
        tg_b, vg_b = s4.build_base_for_expand(d_sim, skip_nets={"+3V3"}, texp=texp_b)
        for _, _, (x0, y0, x1, y1) in all_pads:
            mr.paint_pad(vg_b[0], {"x": (x0 + x1) / 2.0, "y": (y0 + y1) / 2.0, "width": x1 - x0, "height": y1 - y0, "rotation": 0}, 18.0)
            mr.paint_pad(vg_b[1], {"x": (x0 + x1) / 2.0, "y": (y0 + y1) / 2.0, "width": x1 - x0, "height": y1 - y0, "rotation": 0}, 18.0)
        for ev in d_sim["copper"]["vias"]:
            if ev.get("net") == "+3V3":
                mr.paint_circle(vg_b[0], ev["x"], ev["y"], ev["diameter"] / 2.0 + 18.0)
                mr.paint_circle(vg_b[1], ev["x"], ev["y"], ev["diameter"] / 2.0 + 18.0)
        res, msg = s4.fast_astar(tg_b, vg_b, {"x": ax, "y": ay, "layer": al}, {"x": bx, "y": by, "layer": bl}, max_iters=350000)
        if res is None:
            print(f"FAIL hard +3V3 bridge after rip: {msg}")
            sys.exit(2)
        print(f"OK +3V3 bridge (w=14.0) {na}<->{nb}: {msg}", flush=True)
        for vx, vy in res[1]:
            added_vias.append(("+3V3", vx, vy))
            d_sim["copper"]["vias"].append({"net": "+3V3", "x": round(vx, 2), "y": round(vy, 2), "holeDiameter": 12.0, "diameter": 24.0})
        for l, x1, y1, x2, y2 in res[0]:
            added_segs.append(("+3V3", 1 if l == 0 else 2, 14.0, x1, y1, x2, y2))
            d_sim["copper"]["lines"].append({"net": "+3V3", "layer": 1 if l == 0 else 2, "lineWidth": 14.0, "startX": round(x1, 2), "startY": round(y1, 2), "endX": round(x2, 2), "endY": round(y2, 2)})

        # Re-route all edges of ripped nets
        r_edges = [e for e in s4.compute_edges(d_sim) if e[0] in rip_nets]
        r_edges.sort(key=s4.priority)
        print(f"Re-routing {len(r_edges)} edge(s) for {sorted(rip_nets)}...", flush=True)
        for net, (r1, _, p1), (r2, _, p2), _ in r_edges:
            tw_r = s4.net_width(net)
            tg_r, vg_r = s4.build_base_for_expand(d_sim, skip_nets={net}, texp=tw_r / 2.0 + s4.CLR)
            for _, _, (x0, y0, x1, y1) in all_pads:
                mr.paint_pad(vg_r[0], {"x": (x0 + x1) / 2.0, "y": (y0 + y1) / 2.0, "width": x1 - x0, "height": y1 - y0, "rotation": 0}, 18.0)
                mr.paint_pad(vg_r[1], {"x": (x0 + x1) / 2.0, "y": (y0 + y1) / 2.0, "width": x1 - x0, "height": y1 - y0, "rotation": 0}, 18.0)
            r_res, r_msg = s4.fast_astar(tg_r, vg_r, p1, p2, max_iters=450000)
            if r_res is None:
                r_res, r_msg = s4.fast_astar(tg_r, vg_r, p2, p1, max_iters=450000)
            if r_res is None:
                print(f"FAIL reroute {net} ({r1}->{r2}): {r_msg}")
                sys.exit(2)
            print(f"  REROUTED {net} ({r1}->{r2}): {r_msg}", flush=True)
            for vx, vy in r_res[1]:
                added_vias.append((net, vx, vy))
                d_sim["copper"]["vias"].append({"net": net, "x": round(vx, 2), "y": round(vy, 2), "holeDiameter": 12.0, "diameter": 24.0})
            for l, x1, y1, x2, y2 in r_res[0]:
                added_segs.append((net, 1 if l == 0 else 2, tw_r, x1, y1, x2, y2))
                d_sim["copper"]["lines"].append({"net": net, "layer": 1 if l == 0 else 2, "lineWidth": tw_r, "startX": round(x1, 2), "startY": round(y1, 2), "endX": round(x2, 2), "endY": round(y2, 2)})
    else:
        for vx, vy in res[1]:
            added_vias.append(("+3V3", vx, vy))
        for l, x1, y1, x2, y2 in res[0]:
            added_segs.append(("+3V3", 1 if l == 0 else 2, bw_used, x1, y1, x2, y2))

    del_via_ids |= extra_del_vias
    del_track_ids |= extra_del_tracks

    if mode != "--apply":
        print("DRY-RUN VERIFIED! Run with --apply to commit.")
        return

    # 1. Widen 4 locked power neck tracks (unlock -> delete -> recreate -> lock)
    w_ids = ",".join(t[0] for t in WIDEN_TRACKS)
    print("Unlocking & widening 4 U_BUCK power neck tracks...", flush=True)
    cli(["pcb", "track-lock", "--ids", w_ids, "--unlock"], check=False)
    cli(["pcb", "track-delete", "--ids", w_ids])
    new_lock_ids = []
    for _, net, ly, x1, y1, x2, y2, nw in WIDEN_TRACKS:
        out = json.loads(cli([
            "pcb", "track", "--net", net, "--layer", str(ly), "--width", str(nw),
            "--x1", str(x1), "--y1", str(y1), "--x2", str(x2), "--y2", str(y2),
        ]))
        pid = out.get("result", {}).get("primitiveId")
        if pid:
            new_lock_ids.append(pid)
    if new_lock_ids:
        cli(["pcb", "track-lock", "--ids", ",".join(new_lock_ids)])

    # 2. Delete 10 IC via-in-pads + touching tracks
    print(f"Deleting {len(del_via_ids)} IC vias and {len(del_track_ids)} touching tracks...", flush=True)
    cli(["pcb", "via-delete", "--ids", ",".join(sorted(del_via_ids))])
    tlist = sorted(del_track_ids)
    for i in range(0, len(tlist), 100):
        cli(["pcb", "track-delete", "--ids", ",".join(tlist[i:i + 100])])

    # 3. Add dog-bone vias & tracks
    print(f"Creating {len(added_vias)} off-pad vias & {len(added_segs)} tracks...", flush=True)
    for net, vx, vy in added_vias:
        cli(["pcb", "via", "--net", net, "--x", str(round(vx, 2)), "--y", str(round(vy, 2)), "--hole", "12", "--diameter", "24"])
    for net, ly, tw, x1, y1, x2, y2 in added_segs:
        cli([
            "pcb", "track", "--net", net, "--layer", str(ly), "--width", str(tw),
            "--x1", str(round(x1, 2)), "--y1", str(round(y1, 2)), "--x2", str(round(x2, 2)), "--y2", str(round(y2, 2)),
        ])

    # 4. Pour rebuild, save, dump, DRC, check
    cli(["pcb", "pour-rebuild"])
    sv = json.loads(cli(["pcb", "save"]))["result"]
    print("Save:", sv)
    if not sv.get("saved"):
        raise RuntimeError(f"Save failed: {sv}")
    cli(["pcb", "dump", "--include-copper", "--out", rf"{WORK}\pcb_v4_routed.json"])
    drc = json.loads(cli(["pcb", "drc"]))["result"]
    print("DRC:", drc["passed"], [(g["name"], g.get("count")) for g in drc["violations"]])
    chk = json.loads(cli(["pcb", "check", "--json"]))
    r = chk.get("result", chk)
    s = r.get("summary", {})
    print("CHECK:", {k: s.get(k) for k in ("danglingEnds", "viaInPad", "silkOverPad", "silkOffBoard", "silkscreenFlipped", "netlessPours", "floatingIslands")})
    for f in r.get("findings", []):
        if f.get("type") == "via-in-pad" and any(ic in str(f.get("message")) for ic in ("U_BUCK.", "U_CAN.", "U_ENC.")):
            if "U_BUCK.9" not in str(f.get("message")):
                print(" REMAIN IC via-in-pad:", f.get("message"), f.get("at"), f.get("primitives"))


if __name__ == "__main__":
    main()
