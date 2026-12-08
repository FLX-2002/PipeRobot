import json
import subprocess
import sys

EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
WIN = sys.argv[1]
P1 = "3fbf7a910a2428c3"
LIB = "0819f05c4eef4c71ace90d822a990e87"

PARTS = json.load(open(r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\parts_verified.json", encoding="utf-8"))["parts"]


def run_cli(args, check=True):
    cmd = [EXE] + args + ["--window", WIN, "--doc", P1]
    res = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace")
    if check and res.returncode != 0:
        raise RuntimeError(f"CLI failed (rc={res.returncode}): {' '.join(cmd)}\nSTDOUT:{res.stdout}\nSTDERR:{res.stderr}")
    return res.returncode, res.stdout, res.stderr


def main():
    _, out, _ = run_cli(["sch", "read"])
    p1_data = json.loads(out).get("result", {})

    # 1. Verify D_TVS already connected
    tvs = [c for c in p1_data.get("components", []) if c.get("designator") == "D_TVS"][0]
    print("1. D_TVS current pins:", tvs.get("pins"), flush=True)

    # 2. Replace C_COMP safely: disconnect old pins -> prim-delete -> place C1729 rot=90 -> autoconnect
    ccomp = [c for c in p1_data.get("components", []) if c.get("designator") == "C_COMP"][0]
    print(f"2. Removing old C_COMP ({ccomp['primitiveId']})...", flush=True)
    run_cli(["sch", "disconnect", "--pin", "C_COMP:1"], check=False)
    run_cli(["sch", "disconnect", "--pin", "C_COMP:2"], check=False)
    run_cli(["sch", "prim-delete", "--ids", ccomp["primitiveId"]])

    c22n = PARTS["cap.22nf_50v_0805"]
    print("   Placing new C_COMP (C1729, 22nF 50V 0805) @ (460,285) rot=90...", flush=True)
    run_cli(["sch", "place", "--lib", LIB, "--uuid", c22n["deviceUuid"], "--x", "460", "--y", "285", "--rotation", "90", "--designator", "C_COMP"])

    plan_ccomp = {
        "connections": [
            {"pin": "C_COMP:1", "kind": "net_label", "net": "BUCK_COMP_RC"},
            {"pin": "C_COMP:2", "kind": "ground", "net": "GND"},
        ]
    }
    plan_path = r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\patch_ccomp_connect.json"
    with open(plan_path, "w", encoding="utf-8") as f:
        json.dump(plan_ccomp, f, indent=2)
    run_cli(["sch", "autoconnect", "--spec", plan_path])

    # 3. Disconnect J_UART:1 and J_CAN:1 from +3V3 and mark NC
    print("3. Disconnecting J_UART:1 and J_CAN:1 and marking NC...", flush=True)
    run_cli(["sch", "disconnect", "--pin", "J_UART:1"], check=False)
    run_cli(["sch", "disconnect", "--pin", "J_CAN:1"], check=False)
    run_cli(["sch", "no-connect", "--designator", "J_UART", "--pin", "1"])
    run_cli(["sch", "no-connect", "--designator", "J_CAN", "--pin", "1"])

    # 4. Cosmetic destagger & save
    run_cli(["sch", "destagger", "--apply"], check=False)
    run_cli(["sch", "save"])
    print("P1 patch complete and saved!", flush=True)


if __name__ == "__main__":
    main()
