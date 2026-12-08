import json
import subprocess
import sys

EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
WIN = sys.argv[1]
P1 = "3fbf7a910a2428c3"
P2 = "702a2bba3ea21740"
PCB = "86cbf146df172191"
LIB = "0819f05c4eef4c71ace90d822a990e87"
WORK = r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work"
PARTS = json.load(open(rf"{WORK}\parts_verified.json", encoding="utf-8"))["parts"]

OLD_TO_NEW = {
    "C51210":   PARTS["cap.1nf_50v_0805"],
    "C82028":   PARTS["cap.100pf_50v_0805"],
    "C136906":  PARTS["res.200k_0805"],
    "C269740":  PARTS["res.100k_0805"],
    "C178191":  PARTS["res.51k_0805"],
    "C269742":  PARTS["res.10k_0805"],
    "C269746":  PARTS["res.4k7_0805"],
    "C2105120": PARTS["res.330r_0805"],
    "C2993493": PARTS["res.120r_0805"],
}

def rcli(args, doc, check=True):
    cmd = [EXE] + args + ["--window", WIN, "--doc", doc]
    res = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace")
    if check and res.returncode != 0:
        raise RuntimeError(f"CLI failed (rc={res.returncode}): {' '.join(cmd)}\nSTDOUT:{res.stdout}\nSTDERR:{res.stderr}")
    return res.returncode, res.stdout, res.stderr

total_swapped = 0
for page_name, doc in [("P1", P1), ("P2", P2)]:
    _, out, _ = rcli(["sch", "read"], doc)
    data = json.loads(out[out.index("{"):out.rindex("}")+1]).get("result", {})
    targets = [c for c in data.get("components", []) if c.get("supplierId") in OLD_TO_NEW]
    print(f"{page_name}: {len(targets)} extended passives to swap -> Basic Part", flush=True)
    if not targets:
        continue

    conns = []
    for c in targets:
        ref = c["designator"]
        old_sup = c["supplierId"]
        new_part = OLD_TO_NEW[old_sup]
        rot = int(round(c.get("rotation", 0)))
        x, y = c["x"], c["y"]
        pins = c.get("pins", [])
        for p in pins:
            net = p.get("net")
            if net:
                conns.append({
                    "pin": f"{ref}:{p['number']}",
                    "kind": "ground" if net == "GND" else "net_label",
                    "net": net,
                })
        rcli(["sch", "disconnect", "--pin", f"{ref}:1"], doc, check=False)
        rcli(["sch", "disconnect", "--pin", f"{ref}:2"], doc, check=False)
        rcli(["sch", "prim-delete", "--ids", c["primitiveId"]], doc)
        rcli(["sch", "place", "--lib", LIB, "--uuid", new_part["deviceUuid"], "--x", str(x), "--y", str(y), "--rotation", str(rot), "--designator", ref], doc)
        total_swapped += 1

    spec_path = rf"{WORK}\swap_{page_name}_connect.json"
    with open(spec_path, "w", encoding="utf-8") as f:
        json.dump({"connections": conns}, f, indent=2)
    rcli(["sch", "autoconnect", "--spec", spec_path], doc)
    rcli(["sch", "destagger", "--apply"], doc, check=False)
    rcli(["sch", "save"], doc)
    print(f"  {page_name}: swapped {len(targets)} parts and saved!", flush=True)

print(f"Total swapped: {total_swapped}")
_, drc_out, _ = rcli(["sch", "drc"], P1)
print("SCH DRC:", drc_out.strip()[:300])
_, nets_out, _ = rcli(["sch", "nets"], P1)
print("SCH NETS:", nets_out.strip()[:300])
