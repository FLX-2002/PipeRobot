import json
import subprocess
import sys

EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
WIN = sys.argv[1] if len(sys.argv) > 1 else "d3af2c5e-07c4-4012-93d7-65889e190a16"
PCB = "86cbf146df172191"
WORK = r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work"


def rcli(args, check=True):
    r = subprocess.run([EXE] + args + ["--window", WIN, "--doc", PCB], capture_output=True, text=True, encoding="utf-8", errors="replace")
    if check and r.returncode != 0:
        raise RuntimeError(f"{' '.join(args)}\nSTDOUT:{r.stdout}\nSTDERR:{r.stderr}")
    return r.stdout


print("1. Importing schematic changes into PCB1...", flush=True)
print(rcli(["pcb", "import-changes"]).strip(), flush=True)
rcli(["pcb", "save"])

print("2. Dumping raw post-import PCB1...", flush=True)
rcli(["pcb", "dump", "--include-copper", "--out", rf"{WORK}\pcb_v3_raw.json"])
cur = json.load(open(rf"{WORK}\pcb_v3_raw.json", encoding="utf-8"))

rcli(["pcb", "track-lock", "--all", "--unlock"], check=False)
rcli(["pcb", "lock", "--all", "--unlock"], check=False)
lids = [x["primitiveId"] for x in cur["copper"]["lines"]]
vids = [x["primitiveId"] for x in cur["copper"]["vias"]]
pids = [x["primitiveId"] for x in cur["copper"].get("pours", [])]
print(f"3. Clearing {len(lids)} tracks, {len(vids)} vias, {len(pids)} pours...", flush=True)
for i in range(0, len(lids), 250):
    rcli(["pcb", "track-delete", "--ids", ",".join(lids[i:i + 250])], check=False)
for i in range(0, len(vids), 250):
    rcli(["pcb", "via-delete", "--ids", ",".join(vids[i:i + 250])], check=False)
if pids:
    rcli(["pcb", "pour-delete", "--ids", ",".join(pids)], check=False)

rcli(["pcb", "save"])
print(f"Done! Imported components={len(cur['components'])}")
for ref in ("J_PWR_IN", "F1", "D_TVS", "U_BUCK", "J_PWR_D", "J_PWR_A", "J_DRV_D", "J_DRV_A", "R_ENC_A", "R_CAN_TERM", "R_EN_A", "R_EN_B", "R_EN_C", "R_EN_D"):
    c = next((x for x in cur["components"] if x["designator"] == ref), None)
    if c:
        pads = [(p.get("padNumber", p.get("number")), p.get("net"), round(p["x"], 1), round(p["y"], 1)) for p in c.get("pads", [])]
        bb = c.get("bbox", {})
        print(f"  {ref:10} xy=({c['x']},{c['y']}) rot={c['rotation']} bbox=({round(bb.get('minX',0),1)},{round(bb.get('minY',0),1)})..({round(bb.get('maxX',0),1)},{round(bb.get('maxY',0),1)}) pads={pads}")
    else:
        print(f"  {ref:10} MISSING")
