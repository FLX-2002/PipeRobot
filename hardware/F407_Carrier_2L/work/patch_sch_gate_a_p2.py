import json
import subprocess
import sys

EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
WIN = sys.argv[1] if len(sys.argv) > 1 else "8e911f55-d399-4a49-8d0c-c86eb54acbfa"
P2 = "702a2bba3ea21740"
LIB = "0819f05c4eef4c71ace90d822a990e87"
WORK = r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work"
PARTS = json.load(open(rf"{WORK}\parts_verified.json", encoding="utf-8"))["parts"]


def rcli(args, doc=P2, check=True):
    cmd = [EXE] + args + ["--window", WIN, "--doc", doc]
    res = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace")
    if check and res.returncode != 0:
        raise RuntimeError(f"CLI failed (rc={res.returncode}): {' '.join(cmd)}\nSTDOUT:{res.stdout}\nSTDERR:{res.stderr}")
    return res.returncode, res.stdout, res.stderr


def read_p2():
    _, out, _ = rcli(["sch", "read"])
    return json.loads(out[out.index("{"):out.rindex("}") + 1]).get("result", {})


def delete_zero_length_wires():
    _, out, _ = rcli(["sch", "check", "--json"], check=False)
    # Try plain parse or JSON parse
    try:
        data = json.loads(out[out.index("{"):out.rindex("}") + 1])
        findings = data.get("result", {}).get("findings", [])
    except Exception:
        findings = []
    zids = [f.get("wirePrimitiveId") for f in findings if f.get("type") == "zero-length-wire" and f.get("wirePrimitiveId")]
    if zids:
        print("Deleting zero-length wires:", zids, flush=True)
        rcli(["sch", "prim-delete", "--ids", ",".join(zids)], check=False)


def replace_comp(comp, part_key, override_pos=None, explicit_nets=None):
    ref = comp["designator"]
    x, y, rot = override_pos if override_pos else (comp["x"], comp["y"], int(round(comp.get("rotation", 0))))
    conns = []
    for p in comp.get("pins", []):
        num = str(p["number"])
        net = explicit_nets[num] if explicit_nets and num in explicit_nets else p.get("net")
        if net:
            conns.append({
                "pin": f"{ref}:{num}",
                "kind": "ground" if net == "GND" else "net_label",
                "net": net,
            })
        rcli(["sch", "disconnect", "--pin", f"{ref}:{num}"], check=False)
    rcli(["sch", "prim-delete", "--ids", comp["primitiveId"]])
    part = PARTS[part_key]
    # Place; if geometryGuard stops on a leftover zero-length wire, clean it and continue
    rc, out, _ = rcli(["sch", "place", "--lib", LIB, "--uuid", part["deviceUuid"], "--x", str(x), "--y", str(y), "--rotation", str(rot), "--designator", ref], check=False)
    if rc != 0:
        try:
            res = json.loads(out[out.index("{"):out.rindex("}") + 1]).get("result", {})
            zids = [f.get("wirePrimitiveId") for f in res.get("geometryGuard", {}).get("findings", []) if f.get("type") == "zero-length-wire" and f.get("wirePrimitiveId")]
            if zids and res.get("geometryGuard", {}).get("mutationApplied"):
                print(f"  Cleaning {len(zids)} zero-length wire(s) after placing {ref}...", flush=True)
                rcli(["sch", "prim-delete", "--ids", ",".join(zids)])
                return conns
        except Exception:
            pass
        raise RuntimeError(f"Failed placing {ref}:\n{out}")
    return conns


def main():
    # Clean known zero-length wire d57ee16a2f4c746e first if still present
    rcli(["sch", "prim-delete", "--ids", "d57ee16a2f4c746e"], check=False)

    d = read_p2()
    by_des = {c.get("designator"): c for c in d.get("components", []) if c.get("designator")}
    conns = []

    # 1. R_ENC_A/B/I -> 120R 1206 Basic (C17909) rotated 90 deg @ x=800, 855, 910, y=325 so pins never touch
    enc_specs = {
        "R_ENC_A": ((800, 325, 90), {"1": "ENC_A_P", "2": "ENC_A_N"}),
        "R_ENC_B": ((855, 325, 90), {"1": "ENC_B_P", "2": "ENC_B_N"}),
        "R_ENC_I": ((910, 325, 90), {"1": "ENC_I_P", "2": "ENC_I_N"}),
    }
    for ref, (pos, nets) in enc_specs.items():
        c = by_des[ref]
        cur_nets = {str(p["number"]): p.get("net") for p in c.get("pins", [])}
        if c.get("supplierId") != "C17909" or c.get("x") != pos[0] or int(round(c.get("rotation", 0))) != 90 or cur_nets != nets:
            print(f"Replacing/repositioning {ref} -> C17909 @ {pos}...", flush=True)
            conns.extend(replace_comp(c, "res.120r_1206", override_pos=pos, explicit_nets=nets))

    # 2. J_PWR_A..D -> real KEFA KF301-5.0-2P (C474881)
    for ch in ("A", "B", "C", "D"):
        ref = f"J_PWR_{ch}"
        if by_des[ref].get("supplierId") != "C474881":
            print(f"Replacing {ref} -> C474881 (KF301-5.0-2P)...", flush=True)
            conns.extend(replace_comp(by_des[ref], "conn.kf301_2p_real"))

    # 3. J_DRV_A..D -> real PM254-2-05-3.0-C (C5159922)
    for ch in ("A", "B", "C", "D"):
        ref = f"J_DRV_{ch}"
        if by_des[ref].get("supplierId") != "C5159922":
            print(f"Replacing {ref} -> C5159922 (PM254-2-05-3.0-C)...", flush=True)
            conns.extend(replace_comp(by_des[ref], "conn.hdr_2x5f_real"))

    # 4. Add 4x 10k pull-downs R_EN_A..D (C17414) in blank top band y=175
    r10k = PARTS["res.10k_0805"]
    en_coords = {"A": 160, "B": 410, "C": 660, "D": 910}
    for ch, x in en_coords.items():
        ref = f"R_EN_{ch}"
        if ref not in by_des:
            print(f"Placing {ref} (10k 0805 Basic, C17414) @ ({x}, 175)...", flush=True)
            rcli(["sch", "place", "--lib", LIB, "--uuid", r10k["deviceUuid"], "--x", str(x), "--y", "175", "--rotation", "0", "--designator", ref])
            conns.append({"pin": f"{ref}:1", "kind": "net_label", "net": f"EN_{ch}"})
            conns.append({"pin": f"{ref}:2", "kind": "ground", "net": "GND"})

    if conns:
        spec_path = rf"{WORK}\patch_gate_a_p2_connect.json"
        with open(spec_path, "w", encoding="utf-8") as f:
            json.dump({"connections": conns}, f, indent=2)
        print(f"Connecting {len(conns)} pins via sch autoconnect...", flush=True)
        rcli(["sch", "autoconnect", "--spec", spec_path])

    rcli(["sch", "destagger", "--apply"], check=False)
    rcli(["sch", "save"])
    _, drc_out, _ = rcli(["sch", "drc"])
    print("P2 DRC:", drc_out.strip()[:350])


if __name__ == "__main__":
    main()
