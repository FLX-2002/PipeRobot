import json
import subprocess
import sys

EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
WIN = sys.argv[1]
PCB = "86cbf146df172191"
WORK = r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work"


def run_cli(args, check=True):
    cmd = [EXE] + args + ["--window", WIN, "--doc", PCB]
    res = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace")
    if check and res.returncode != 0:
        raise RuntimeError(f"CLI failed (rc={res.returncode}): {' '.join(cmd)}\nSTDOUT:{res.stdout}\nSTDERR:{res.stderr}")
    return res.returncode, res.stdout, res.stderr


def main():
    coords = json.load(open(rf"{WORK}\layout_plan_coords.json", encoding="utf-8"))
    pcb = json.load(open(rf"{WORK}\pcb_sync_clean.json", encoding="utf-8"))
    by_ref = {c["designator"]: c for c in pcb["components"]}

    # Unlock all components first just in case
    run_cli(["pcb", "lock", "--all", "--unlock"], check=False)

    refs = list(coords.keys())
    for idx, ref in enumerate(refs, start=1):
        c = by_ref[ref]
        target = coords[ref]
        patch = json.dumps({"x": target["x"], "y": target["y"], "rotation": target["rotation"]})
        run_cli(["pcb", "modify", "--id", c["primitiveId"], "--patch", patch])
        if idx % 25 == 0:
            print(f"  placed {idx}/{len(refs)} (saving checkpoint)...", flush=True)
            run_cli(["pcb", "save"])

    run_cli(["pcb", "save"])
    # Lock fixed mechanical connectors & headers
    lock_refs = ["H_A1", "H_A2", "H_B1", "H_B2", "J_DRV_A", "J_DRV_B", "J_DRV_C", "J_DRV_D", "J_PWR_IN", "J_HALL_A", "J_HALL_B", "J_HALL_C"]
    lock_ids = ",".join(by_ref[r]["primitiveId"] for r in lock_refs)
    run_cli(["pcb", "lock", "--ids", lock_ids], check=False)

    run_cli(["pcb", "save"])
    run_cli(["doc", "reload"])
    print(f"All {len(refs)} components placed, locked, saved, and reloaded!", flush=True)

    _, out, err = run_cli(["pcb", "check"], check=False)
    print("=== PCB CHECK AFTER PLACEMENT ===")
    print(out.strip())
    if err.strip():
        print(err.strip())


if __name__ == "__main__":
    main()
