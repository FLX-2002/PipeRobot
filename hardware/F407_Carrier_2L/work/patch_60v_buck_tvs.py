import json
import subprocess
import sys

EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
WIN = sys.argv[1] if len(sys.argv) > 1 else "d3af2c5e-07c4-4012-93d7-65889e190a16"
P1 = "3fbf7a910a2428c3"
P2 = "702a2bba3ea21740"
LIB = "0819f05c4eef4c71ace90d822a990e87"
WORK = r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work"
PARTS = json.load(open(rf"{WORK}\parts_verified.json", encoding="utf-8"))["parts"]


def rcli(args, doc=P1, check=True):
    cmd = [EXE] + args + ["--window", WIN, "--doc", doc]
    res = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace")
    if check and res.returncode != 0:
        raise RuntimeError(f"CLI failed (rc={res.returncode}): {' '.join(cmd)}\nSTDOUT:{res.stdout}\nSTDERR:{res.stderr}")
    return res.returncode, res.stdout, res.stderr


def read_sch(doc=P1):
    _, out, _ = rcli(["sch", "read"], doc=doc)
    return json.loads(out[out.index("{"):out.rindex("}") + 1]).get("result", {})


def clean_zero_wires():
    _, chk_out, _ = rcli(["sch", "check"], check=False)
    for line in chk_out.splitlines():
        if "zero-length-wire" in line:
            for tok in line.split():
                if len(tok) == 16 and tok.isalnum():
                    rcli(["sch", "prim-delete", "--ids", tok], check=False)


def main():
    d = read_sch(P1)
    by_des = {c.get("designator"): c for c in d.get("components", []) if c.get("designator")}

    ubuck = by_des["U_BUCK"]
    dtvs = by_des["D_TVS"]
    ux, uy, urot = ubuck["x"], ubuck["y"], int(round(ubuck.get("rotation", 0)))
    dx, dy, drot = dtvs["x"], dtvs["y"], int(round(dtvs.get("rotation", 0)))
    print(f"Old U_BUCK ({ubuck.get('supplierId')}) @ ({ux},{uy}) rot={urot}")
    print(f"Old D_TVS  ({dtvs.get('supplierId')}) @ ({dx},{dy}) rot={drot}")

    # Disconnect and remove old U_BUCK if not yet upgraded
    if ubuck.get("supplierId") != "C2693818":
        for p in ubuck.get("pins", []):
            rcli(["sch", "disconnect", "--pin", f"U_BUCK:{p['number']}"], check=False)
        rcli(["sch", "prim-delete", "--ids", ubuck["primitiveId"]])
        clean_zero_wires()
        ic = PARTS["ic.sct2630a"]
        rc, out, _ = rcli(["sch", "place", "--lib", LIB, "--uuid", ic["deviceUuid"], "--x", str(ux), "--y", str(uy), "--rotation", str(urot), "--designator", "U_BUCK"], check=False)
        if rc != 0:
            clean_zero_wires()
            # check if it actually placed
            d_chk = read_sch(P1)
            if not any(c.get("designator") == "U_BUCK" for c in d_chk.get("components", [])):
                raise RuntimeError(f"Failed placing U_BUCK: {out}")

    # Disconnect and remove old D_TVS if not yet upgraded
    if dtvs.get("supplierId") != "C294876":
        for p in dtvs.get("pins", []):
            rcli(["sch", "disconnect", "--pin", f"D_TVS:{p['number']}"], check=False)
        rcli(["sch", "prim-delete", "--ids", dtvs["primitiveId"]])
        clean_zero_wires()
        tvs = PARTS["tvs.smbj26a"]
        rc, out, _ = rcli(["sch", "place", "--lib", LIB, "--uuid", tvs["deviceUuid"], "--x", str(dx), "--y", str(dy), "--rotation", str(drot), "--designator", "D_TVS"], check=False)
        if rc != 0:
            clean_zero_wires()
            d_chk = read_sch(P1)
            if not any(c.get("designator") == "D_TVS" for c in d_chk.get("components", [])):
                raise RuntimeError(f"Failed placing D_TVS: {out}")

    d2 = read_sch(P1)
    by2 = {c.get("designator"): c for c in d2.get("components", []) if c.get("designator")}
    ub2 = by2["U_BUCK"]
    tv2 = by2["D_TVS"]
    print("New U_BUCK pins:", json.dumps(ub2.get("pins", []), ensure_ascii=False))
    print("New D_TVS  pins:", json.dumps(tv2.get("pins", []), ensure_ascii=False))

    pin_name_map = {
        "BOOT": ("net_label", "BUCK_BOOT"),
        "VIN": ("power", "VM_24V"),
        "EN": ("net_label", "BUCK_EN"),
        "RT/CLK": ("net_label", "BUCK_RT"),
        "RT": ("net_label", "BUCK_RT"),
        "FB": ("net_label", "BUCK_FB"),
        "COMP": ("net_label", "BUCK_COMP"),
        "GND": ("ground", "GND"),
        "SW": ("net_label", "BUCK_SW"),
        "EP": ("ground", "GND"),
        "PAD": ("ground", "GND"),
        "EPAD": ("ground", "GND"),
    }

    conns = []
    for p in ub2.get("pins", []):
        pname = str(p.get("name", "")).strip().upper()
        pnum = str(p.get("number"))
        if pname not in pin_name_map:
            raise RuntimeError(f"PINOUT_MISMATCH: Unknown SCT2630ASTER pin name {pname!r} (num={pnum}), all pins={ub2.get('pins')}")
        kind, net = pin_name_map[pname]
        if p.get("net") != net:
            conns.append({"pin": f"U_BUCK:{pnum}", "kind": kind, "net": net})

    # D_TVS check: confirm pin 1/2 or K/A
    tv_pins = tv2.get("pins", [])
    if len(tv_pins) != 2:
        raise RuntimeError(f"Unexpected D_TVS pin count: {tv_pins}")
    for p in tv_pins:
        pnum = str(p.get("number"))
        pname = str(p.get("name", "")).strip().upper()
        if pname in ("K", "C", "1"):
            kind, net = "power", "VM_24V"
        elif pname in ("A", "2"):
            kind, net = "ground", "GND"
        else:
            raise RuntimeError(f"PINOUT_MISMATCH: Unknown D_TVS pin name {pname!r} (num={pnum}), all pins={tv_pins}")
        if p.get("net") != net:
            conns.append({"pin": f"D_TVS:{pnum}", "kind": kind, "net": net})

    if conns:
        spec_path = rf"{WORK}\patch_60v_connect.json"
        json.dump({"connections": conns}, open(spec_path, "w", encoding="utf-8"), indent=2)
        print(f"Connecting {len(conns)} pins...", flush=True)
        rcli(["sch", "autoconnect", "--spec", spec_path])

    rcli(["sch", "destagger", "--apply"], check=False)
    rcli(["sch", "save"], P1)

    for lbl, doc in [("P1", P1), ("P2", P2)]:
        _, drc_out, _ = rcli(["sch", "drc"], doc=doc, check=False)
        print(f"=== {lbl} DRC ===\n{drc_out.strip()}")
        _, nets_out, _ = rcli(["sch", "nets"], doc=doc, check=False)
        print(f"=== {lbl} NETS ===\n{nets_out.strip()}")
        _, br_out, _ = rcli(["sch", "bridge-check"], doc=doc, check=False)
        print(f"=== {lbl} BRIDGE ===\n{br_out.strip()}")


if __name__ == "__main__":
    main()
