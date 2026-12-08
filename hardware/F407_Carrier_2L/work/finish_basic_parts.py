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

# 1. Fix C_HF on P1: place in open spot (550, 230) so neither pin collides with C_COMP
_, out1, _ = rcli(["sch", "read"], P1)
d1 = json.loads(out1[out1.index("{"):out1.rindex("}")+1]).get("result", {})
chf = [c for c in d1["components"] if c.get("designator") == "C_HF"][0]
rcli(["sch", "disconnect", "--pin", "C_HF:1"], P1, check=False)
rcli(["sch", "disconnect", "--pin", "C_HF:2"], P1, check=False)
rcli(["sch", "prim-delete", "--ids", chf["primitiveId"]], P1)
rcli(["sch", "place", "--lib", LIB, "--uuid", PARTS["cap.100pf_50v_0805"]["deviceUuid"], "--x", "560", "--y", "225", "--rotation", "0", "--designator", "C_HF"], P1)
chf_spec = rf"{WORK}\fix_chf_connect.json"
json.dump({"connections": [
    {"pin": "C_HF:1", "kind": "net_label", "net": "BUCK_COMP"},
    {"pin": "C_HF:2", "kind": "ground", "net": "GND"},
]}, open(chf_spec, "w", encoding="utf-8"), indent=2)
rcli(["sch", "autoconnect", "--spec", chf_spec], P1)

# Also check if any other P1 component still uses OLD_TO_NEW
_, out1b, _ = rcli(["sch", "read"], P1)
d1b = json.loads(out1b[out1b.index("{"):out1b.rindex("}")+1]).get("result", {})
rem1 = [c["designator"] for c in d1b["components"] if c.get("supplierId") in OLD_TO_NEW]
print("P1 remaining old passives:", rem1)
rcli(["sch", "destagger", "--apply"], P1, check=False)
rcli(["sch", "save"], P1)

# 2. Swap all extended passives on P2
_, out2, _ = rcli(["sch", "read"], P2)
d2 = json.loads(out2[out2.index("{"):out2.rindex("}")+1]).get("result", {})
targets2 = [c for c in d2.get("components", []) if c.get("supplierId") in OLD_TO_NEW]
print(f"P2: {len(targets2)} extended passives to swap -> Basic Part", flush=True)
conns2 = []
for c in targets2:
    ref = c["designator"]
    new_part = OLD_TO_NEW[c["supplierId"]]
    rot = int(round(c.get("rotation", 0)))
    x, y = c["x"], c["y"]
    for p in c.get("pins", []):
        net = p.get("net")
        if net:
            conns2.append({"pin": f"{ref}:{p['number']}", "kind": "ground" if net == "GND" else "net_label", "net": net})
    rcli(["sch", "disconnect", "--pin", f"{ref}:1"], P2, check=False)
    rcli(["sch", "disconnect", "--pin", f"{ref}:2"], P2, check=False)
    rcli(["sch", "prim-delete", "--ids", c["primitiveId"]], P2)
    rcli(["sch", "place", "--lib", LIB, "--uuid", new_part["deviceUuid"], "--x", str(x), "--y", str(y), "--rotation", str(rot), "--designator", ref], P2)

if conns2:
    spec2 = rf"{WORK}\swap_P2_connect.json"
    json.dump({"connections": conns2}, open(spec2, "w", encoding="utf-8"), indent=2)
    rcli(["sch", "autoconnect", "--spec", spec2], P2)
rcli(["sch", "destagger", "--apply"], P2, check=False)
rcli(["sch", "save"], P2)

# 3. Verify sch drc & sch nets
_, drc_out, _ = rcli(["sch", "drc"], P1)
print("SCH DRC:", drc_out.strip()[:300])
_, nets_out, _ = rcli(["sch", "nets"], P1)
print("SCH NETS:", nets_out.strip()[:300])
