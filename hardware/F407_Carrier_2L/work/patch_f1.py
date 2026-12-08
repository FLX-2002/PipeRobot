import json
import subprocess
import sys

EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
WIN = sys.argv[1]
P1 = "3fbf7a910a2428c3"
PCB = "86cbf146df172191"
LIB = "0819f05c4eef4c71ace90d822a990e87"
PARTS = json.load(open(r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\parts_verified.json", encoding="utf-8"))["parts"]

def rcli(args, doc=P1, check=True):
    cmd = [EXE] + args + ["--window", WIN, "--doc", doc]
    res = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace")
    if check and res.returncode != 0:
        raise RuntimeError(f"CLI failed (rc={res.returncode}): {' '.join(cmd)}\nSTDOUT:{res.stdout}\nSTDERR:{res.stderr}")
    return res.returncode, res.stdout, res.stderr

_, out, _ = rcli(["sch", "read"])
p1_data = json.loads(out[out.index("{"):out.rindex("}")+1]).get("result", {})
f1_old = [c for c in p1_data.get("components", []) if c.get("designator") == "F1"]
if not f1_old:
    raise RuntimeError("F1 not found on P1!")
f1_old = f1_old[0]
print("Old F1:", f1_old["primitiveId"], f1_old.get("supplierId"), f1_old.get("x"), f1_old.get("y"))

if f1_old.get("supplierId") != "C9900014676":
    rcli(["sch", "disconnect", "--pin", "F1:1"], check=False)
    rcli(["sch", "disconnect", "--pin", "F1:2"], check=False)
    rcli(["sch", "prim-delete", "--ids", f1_old["primitiveId"]])

    fuse = PARTS["fuse.auto_blade"]
    rcli(["sch", "place", "--lib", LIB, "--uuid", fuse["deviceUuid"], "--x", "105", "--y", "355", "--rotation", "0", "--designator", "F1"])

    _, out2, _ = rcli(["sch", "read"])
    p1_data2 = json.loads(out2[out2.index("{"):out2.rindex("}")+1]).get("result", {})
    f1_new = [c for c in p1_data2.get("components", []) if c.get("designator") == "F1"][0]
    print("New F1 pins:", f1_new.get("pins"))
    pins = f1_new.get("pins", [])
    pnum1 = str(pins[0]["number"])
    pnum2 = str(pins[1]["number"])
    plan_f1 = {
        "connections": [
            {"pin": f"F1:{pnum1}", "kind": "net_label", "net": "VM_RAW"},
            {"pin": f"F1:{pnum2}", "kind": "net_label", "net": "VM_24V"},
        ]
    }
    plan_path = r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\patch_f1_connect.json"
    with open(plan_path, "w", encoding="utf-8") as f:
        json.dump(plan_f1, f, indent=2)
    rcli(["sch", "autoconnect", "--spec", plan_path])

rcli(["sch", "destagger", "--apply"], check=False)
rcli(["sch", "save"])
rcli(["doc", "reload"])
_, drc_out, _ = rcli(["sch", "drc"])
print("SCH DRC:", drc_out.strip()[:400])
_, nets_out, _ = rcli(["sch", "nets"])
print("SCH NETS:", nets_out.strip()[:400])
