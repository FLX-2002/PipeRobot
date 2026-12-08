import json
import subprocess
import sys

EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
WIN = sys.argv[1] if len(sys.argv) > 1 else "8e911f55-d399-4a49-8d0c-c86eb54acbfa"
P1 = "3fbf7a910a2428c3"
LIB = "0819f05c4eef4c71ace90d822a990e87"
WORK = r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work"
PARTS = json.load(open(rf"{WORK}\parts_verified.json", encoding="utf-8"))["parts"]


def rcli(args, doc=P1, check=True):
    cmd = [EXE] + args + ["--window", WIN, "--doc", doc]
    res = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace")
    if check and res.returncode != 0:
        raise RuntimeError(f"CLI failed (rc={res.returncode}): {' '.join(cmd)}\nSTDOUT:{res.stdout}\nSTDERR:{res.stderr}")
    return res.returncode, res.stdout, res.stderr


def read_p1():
    _, out, _ = rcli(["sch", "read"])
    return json.loads(out[out.index("{"):out.rindex("}") + 1]).get("result", {})


def replace_2pin(comp, part_key, expected_nets=None):
    ref = comp["designator"]
    x, y = comp["x"], comp["y"]
    rot = int(round(comp.get("rotation", 0)))
    pins = comp.get("pins", [])
    conns = []
    for p in pins:
        num = str(p["number"])
        net = expected_nets[num] if expected_nets and num in expected_nets else p.get("net")
        if net:
            conns.append({
                "pin": f"{ref}:{num}",
                "kind": "ground" if net == "GND" else "net_label",
                "net": net,
            })
        rcli(["sch", "disconnect", "--pin", f"{ref}:{num}"], check=False)
    rcli(["sch", "prim-delete", "--ids", comp["primitiveId"]])
    part = PARTS[part_key]
    rcli(["sch", "place", "--lib", LIB, "--uuid", part["deviceUuid"], "--x", str(x), "--y", str(y), "--rotation", str(rot), "--designator", ref])
    return conns


def main():
    d = read_p1()
    by_des = {c.get("designator"): c for c in d.get("components", []) if c.get("designator")}

    conns = []
    # 1. R_FB1 -> 27k 0805 Basic (C17593), R_FB2 -> 5.1k 0805 Basic (C27834)
    if by_des["R_FB1"].get("supplierId") != "C17593":
        print("Replacing R_FB1 -> C17593 (27k 0805 Basic)...", flush=True)
        conns.extend(replace_2pin(by_des["R_FB1"], "res.27k_0805"))
    if by_des["R_FB2"].get("supplierId") != "C27834":
        print("Replacing R_FB2 -> C27834 (5.1k 0805 Basic)...", flush=True)
        conns.extend(replace_2pin(by_des["R_FB2"], "res.5k1_0805"))

    # 2. R_CAN_TERM -> 120R 1206 Basic (C17909)
    if by_des["R_CAN_TERM"].get("supplierId") != "C17909":
        print("Replacing R_CAN_TERM -> C17909 (120R 1206 Basic)...", flush=True)
        conns.extend(replace_2pin(by_des["R_CAN_TERM"], "res.120r_1206"))

    # 3. F1 -> real Littelfuse 178.6164.0002 (C207059)
    f1 = by_des["F1"]
    if f1.get("supplierId") != "C207059":
        print("Replacing F1 -> C207059 (Littelfuse 178.6164.0002)...", flush=True)
        fx, fy = f1["x"], f1["y"]
        frot = int(round(f1.get("rotation", 0)))
        for p in f1.get("pins", []):
            rcli(["sch", "disconnect", "--pin", f"F1:{p['number']}"], check=False)
        rcli(["sch", "prim-delete", "--ids", f1["primitiveId"]])
        fuse = PARTS["fuse.auto_blade_real"]
        rcli(["sch", "place", "--lib", LIB, "--uuid", fuse["deviceUuid"], "--x", str(fx), "--y", str(fy), "--rotation", str(frot), "--designator", "F1"])
        d2 = read_p1()
        f1_new = [c for c in d2.get("components", []) if c.get("designator") == "F1"][0]
        print("New F1 pins:", f1_new.get("pins"), flush=True)
        fpins = f1_new.get("pins", [])
        if len(fpins) == 2:
            conns.append({"pin": f"F1:{fpins[0]['number']}", "kind": "net_label", "net": "VM_RAW"})
            conns.append({"pin": f"F1:{fpins[1]['number']}", "kind": "net_label", "net": "VM_24V"})
        else:
            print("STOP F1 CHECK PINS:", fpins)
            if conns:
                spec_path = rf"{WORK}\patch_gate_a_p1_connect.json"
                with open(spec_path, "w", encoding="utf-8") as f:
                    json.dump({"connections": conns}, f, indent=2)
                rcli(["sch", "autoconnect", "--spec", spec_path])
            rcli(["sch", "save"])
            return

    if conns:
        spec_path = rf"{WORK}\patch_gate_a_p1_connect.json"
        with open(spec_path, "w", encoding="utf-8") as f:
            json.dump({"connections": conns}, f, indent=2)
        rcli(["sch", "autoconnect", "--spec", spec_path])

    rcli(["sch", "destagger", "--apply"], check=False)
    rcli(["sch", "save"])
    _, drc_out, _ = rcli(["sch", "drc"])
    print("P1 DRC:", drc_out.strip()[:350])


if __name__ == "__main__":
    main()
