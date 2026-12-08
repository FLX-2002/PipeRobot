import json
import math
import subprocess
import sys

EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
WIN = sys.argv[1]
PCB = "86cbf146df172191"
WORK = r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work"

def rcli(args, check=True):
    r = subprocess.run([EXE] + args + ["--window", WIN, "--doc", PCB], capture_output=True, text=True, encoding="utf-8", errors="replace")
    if check and r.returncode != 0:
        raise RuntimeError(f"{' '.join(args)}\n{r.stdout}\n{r.stderr}")
    return r.stdout

# 1. Import schematic changes into PCB1
print("1. Importing schematic changes into PCB1...", flush=True)
rcli(["pcb", "import-changes"])
rcli(["pcb", "save"])
rcli(["doc", "reload"])

# 2. Load reference positions from pcb_placed2.json (which already has the updated right-edge/D-channel layout!)
ref_placed = json.load(open(rf"{WORK}\pcb_placed2.json", encoding="utf-8"))
ref_coords = {c["designator"]: (c["x"], c["y"], c["rotation"]) for c in ref_placed["components"]}

# Dump fresh post-import PCB1
rcli(["pcb", "dump", "--include-copper", "--out", rf"{WORK}\pcb_post_basic.json"])
cur = json.load(open(rf"{WORK}\pcb_post_basic.json", encoding="utf-8"))
by_ref = {c["designator"]: c for c in cur["components"]}

# 3. Unlock all and delete ALL tracks, vias, pours
rcli(["pcb", "lock", "--all", "--unlock"], check=False)
lids = [x["primitiveId"] for x in cur["copper"]["lines"]]
vids = [x["primitiveId"] for x in cur["copper"]["vias"]]
pids = [x["primitiveId"] for x in cur["copper"].get("pours", [])]
print(f"2. Clearing {len(lids)} tracks, {len(vids)} vias, {len(pids)} pours...", flush=True)
for i in range(0, len(lids), 250):
    rcli(["pcb", "track-delete", "--ids", ",".join(lids[i:i+250])], check=False)
for i in range(0, len(vids), 250):
    rcli(["pcb", "via-delete", "--ids", ",".join(vids[i:i+250])], check=False)
if pids:
    rcli(["pcb", "pour-delete", "--ids", ",".join(pids)], check=False)

# 4. Move/rotate any component whose (x, y, rotation) differs from ref_coords!
moved = 0
for ref, (tx, ty, trot) in ref_coords.items():
    c = by_ref[ref]
    if abs(c["x"] - tx) > 0.2 or abs(c["y"] - ty) > 0.2 or abs((c["rotation"] - trot) % 360) > 0.5:
        patch = json.dumps({"x": tx, "y": ty, "rotation": trot})
        rcli(["pcb", "modify", "--id", c["primitiveId"], "--patch", patch])
        moved += 1
print(f"3. Restored/placed {moved} component positions (matching 88/88 layout plan)", flush=True)

# 5. Lock mechanical connectors & save + reload + final clean dump
lock_refs = ["H_A1","H_A2","H_B1","H_B2","J_DRV_A","J_DRV_B","J_DRV_C","J_DRV_D","J_PWR_IN","J_PWR_A","J_PWR_B","J_PWR_C","J_PWR_D","J_HALL_A","J_HALL_B","J_HALL_C","J_ENC_D","F1"]
rcli(["pcb", "lock", "--ids", ",".join(by_ref[r]["primitiveId"] for r in lock_refs)], check=False)
rcli(["pcb", "save"])
rcli(["doc", "reload"])
rcli(["pcb", "dump", "--include-copper", "--out", rf"{WORK}\pcb_clean_ready.json"])

final = json.load(open(rf"{WORK}\pcb_clean_ready.json", encoding="utf-8"))
print(f"READY: components={len(final['components'])}, tracks={len(final['copper']['lines'])}, vias={len(final['copper']['vias'])}, pours={len(final['copper'].get('pours',[]))}")
