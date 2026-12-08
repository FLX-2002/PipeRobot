import json
import subprocess
import sys

EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
WIN = sys.argv[1]
P2 = "702a2bba3ea21740"
LIB = "0819f05c4eef4c71ace90d822a990e87"

PARTS = json.load(open(r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\parts_verified.json", encoding="utf-8"))["parts"]


def run_cli(args, check=True):
    cmd = [EXE] + args + ["--window", WIN, "--doc", P2]
    res = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace")
    if check and res.returncode != 0:
        raise RuntimeError(f"CLI failed (rc={res.returncode}): {' '.join(cmd)}\nSTDOUT:{res.stdout}\nSTDERR:{res.stderr}")
    return res.returncode, res.stdout, res.stderr


def main():
    _, out, _ = run_cli(["sch", "read"])
    p2_data = json.loads(out).get("result", {})
    by_ref = {c.get("designator"): c for c in p2_data.get("components", []) if c.get("designator")}

    conns = []

    # 1. C_DRV_A (already placed with C48970409) + replace C_DRV_B/C/D
    conns.append({"pin": "C_DRV_A:1", "kind": "power", "net": "VM_24V"})
    conns.append({"pin": "C_DRV_A:2", "kind": "ground", "net": "GND"})

    c50v_uuid = PARTS["cap.470uf_50v_th"]["deviceUuid"]
    for ch in ("B", "C", "D"):
        ref = f"C_DRV_{ch}"
        c = by_ref[ref]
        x, y, rot = c["x"], c["y"], c.get("rotation") or 0
        print(f"Replacing {ref} ({c['primitiveId']}) @ ({x},{y}) rot={rot}...", flush=True)
        run_cli(["sch", "disconnect", "--pin", f"{ref}:1"], check=False)
        run_cli(["sch", "disconnect", "--pin", f"{ref}:2"], check=False)
        run_cli(["sch", "prim-delete", "--ids", c["primitiveId"]])
        args = ["sch", "place", "--lib", LIB, "--uuid", c50v_uuid, "--x", str(x), "--y", str(y), "--designator", ref]
        if rot:
            args += ["--rotation", str(rot)]
        run_cli(args)
        conns.append({"pin": f"{ref}:1", "kind": "power", "net": "VM_24V"})
        conns.append({"pin": f"{ref}:2", "kind": "ground", "net": "GND"})

    run_cli(["sch", "save"])

    # 2. Replace all 12 C_CS1..3_A..D with 1nF 50V 0805 (C51210)
    c1n_uuid = PARTS["cap.1nf_50v_0805"]["deviceUuid"]
    for ch in ("A", "B", "C", "D"):
        for i in (1, 2, 3):
            ref = f"C_CS{i}_{ch}"
            c = by_ref[ref]
            x, y, rot = c["x"], c["y"], c.get("rotation") or 0
            print(f"Replacing {ref} ({c['primitiveId']}) @ ({x},{y}) rot={rot}...", flush=True)
            run_cli(["sch", "disconnect", "--pin", f"{ref}:1"], check=False)
            run_cli(["sch", "disconnect", "--pin", f"{ref}:2"], check=False)
            run_cli(["sch", "prim-delete", "--ids", c["primitiveId"]])
            args = ["sch", "place", "--lib", LIB, "--uuid", c1n_uuid, "--x", str(x), "--y", str(y), "--designator", ref]
            if rot:
                args += ["--rotation", str(rot)]
            run_cli(args)
            conns.append({"pin": f"{ref}:1", "kind": "net_port_bi", "net": f"CS{i}_{ch}"})
            conns.append({"pin": f"{ref}:2", "kind": "ground", "net": "GND"})

    run_cli(["sch", "save"])

    # 3. Reconnect J_HALL_A/B/C:1 from +3V3 to +5V
    for ch in ("A", "B", "C"):
        pin = f"J_HALL_{ch}:1"
        print(f"Disconnecting {pin} (+3V3 -> +5V)...", flush=True)
        run_cli(["sch", "disconnect", "--pin", pin], check=False)
        conns.append({"pin": pin, "kind": "power", "net": "+5V"})

    # 4. Batch autoconnect
    plan_path = r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\patch_p2_connect.json"
    with open(plan_path, "w", encoding="utf-8") as f:
        json.dump({"connections": conns}, f, indent=2)
    print(f"Applying batch autoconnect ({len(conns)} connections)...", flush=True)
    _, ac_out, _ = run_cli(["sch", "autoconnect", "--spec", plan_path])
    print(ac_out.strip(), flush=True)

    run_cli(["sch", "destagger", "--apply"], check=False)
    run_cli(["sch", "save"])
    print("P2 patch complete and saved!", flush=True)


if __name__ == "__main__":
    main()
