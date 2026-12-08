import json
import subprocess
import sys

EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
WIN = sys.argv[1]
P1 = "3fbf7a910a2428c3"
P2 = "702a2bba3ea21740"

for name, doc in [("P1", P1), ("P2", P2)]:
    res = subprocess.run([EXE, "sch", "read", "--window", WIN, "--doc", doc], capture_output=True, text=True, encoding="utf-8", errors="replace")
    data = json.loads(res.stdout).get("result", {})
    with open(rf"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\{name.lower()}_live.json", "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)
    comps = data.get("components", [])
    print(f"{name}: {len(comps)} comps")
    for c in comps:
        ref = c.get("designator")
        if ref in ("J_PWR_IN", "F1", "R_EN", "C_COMP", "J_UART", "J_CAN", "C_DRV_A", "C_DRV_B", "C_DRV_C", "C_DRV_D", "C_CS1_A"):
            print(f"  {ref}: id={c.get('primitiveId')} xy=({c.get('x')},{c.get('y')}) rot={c.get('rotation')} pins={[(p.get('number'), p.get('name'), p.get('x'), p.get('y')) for p in c.get('pins', [])]}")
