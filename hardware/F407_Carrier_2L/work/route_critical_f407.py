import json
import subprocess
import sys

EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
WIN = sys.argv[1]
PCB = "86cbf146df172191"


def run_cli(args, check=True):
    cmd = [EXE] + args + ["--window", WIN, "--doc", PCB]
    res = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace")
    if check and res.returncode != 0:
        raise RuntimeError(f"CLI failed (rc={res.returncode}): {' '.join(cmd)}\nSTDOUT:{res.stdout}\nSTDERR:{res.stderr}")
    return res.returncode, res.stdout, res.stderr


def clear_all_copper():
    run_cli(["pcb", "track-lock", "--all", "--unlock"], check=False)
    _, tout, _ = run_cli(["pcb", "track-list"])
    lines = json.loads(tout).get("result", {}).get("lines", [])
    if lines:
        ids = ",".join(t["primitiveId"] for t in lines)
        run_cli(["pcb", "track-lock", "--ids", ids, "--unlock"], check=False)
        run_cli(["pcb", "track-delete", "--ids", ids])
    _, vout, _ = run_cli(["pcb", "via-list"])
    vias = json.loads(vout).get("result", {}).get("vias", [])
    if vias:
        vids = ",".join(v["primitiveId"] for v in vias)
        run_cli(["pcb", "track-lock", "--ids", vids, "--unlock"], check=False)
        run_cli(["pcb", "via-delete", "--ids", vids])


def add_track(net, layer, width, pts):
    for (x1, y1), (x2, y2) in zip(pts[:-1], pts[1:]):
        run_cli([
            "pcb", "track",
            "--net", net,
            "--layer", str(layer),
            "--width", str(width),
            "--x1", str(x1), "--y1", str(y1),
            "--x2", str(x2), "--y2", str(y2),
        ])


def add_via(net, x, y, hole=12, dia=24):
    run_cli(["pcb", "via", "--net", net, "--x", str(x), "--y", str(y), "--hole", str(hole), "--diameter", str(dia)])


def main():
    print("0. Clearing previous test tracks/vias...", flush=True)
    clear_all_copper()

    print("1. Placing 6x GND thermal vias in U_BUCK EPAD (2710, 3640)...", flush=True)
    for vx in (2680, 2710, 2740):
        for vy in (3620, 3660):
            add_via("GND", vx, vy, hole=12, dia=22)

    print("2. Routing VM_RAW (80mil Top only, leaving Bottom open)...", flush=True)
    add_track("VM_RAW", 1, 80, [(3738.4, 3836.9), (3738.4, 3715), (3354.3, 3715), (3319.3, 3750)])

    print("3. Routing VM_24V (F1 -> D_TVS -> Buck -> Drivers A..D wide Top bus)...", flush=True)
    # F1:2 (3110.7, 3750) -> D_TVS:1 (3113, 3495) (70mil Top)
    add_track("VM_24V", 1, 70, [(3110.7, 3750), (3113, 3495)])
    # F1:2 -> C_BUCK_IN1/2/3:1 (35mil Top)
    add_track("VM_24V", 1, 35, [(3110.7, 3750), (2952.3, 3750), (2892.3, 3810)])
    add_track("VM_24V", 1, 35, [(2892.3, 3810), (2892.3, 3680), (2915.6, 3545)])
    # C_BUCK_IN3:1 -> below R_EN -> U_BUCK:2 & R_EN:1 (20mil Top)
    add_track("VM_24V", 1, 20, [(2915.6, 3545), (2880, 3510), (2880, 3380), (2685, 3380), (2685, 3525.5)])
    add_track("VM_24V", 1, 15, [(2735.6, 3380), (2735.6, 3440)])

    # Drop 3-via array right at D_TVS:1 (3060, 3445) -> 80mil Bottom ONLY down to C_DRV_A:1 (2451.6, 2644)
    add_track("VM_24V", 1, 50, [(3113, 3495), (3060, 3445)])
    for vx, vy in [(3060, 3445), (3060, 3410), (3090, 3445)]:
        add_via("VM_24V", vx, vy, hole=14, dia=28)
    add_track("VM_24V", 2, 80, [(3060, 3445), (3060, 3360), (2865, 3360), (2865, 2830), (2451.6, 2830), (2451.6, 2644)])

    # Spine along C_DRV_A..D:1 on TOP LAYER ONLY (80mil Top) + 60mil Top taps to J_PWR_A..D:1 (leaves Bottom completely open for crossings!)
    add_track("VM_24V", 1, 80, [(2451.6, 2644), (2451.6, 2206), (2451.6, 1768), (2451.6, 1330)])
    for yy in (2644, 2206, 1768, 1330):
        add_track("VM_24V", 1, 60, [(2451.6, yy), (2218.4, yy), (2120, yy + 98.4)])

    print("4. Routing Buck Hot Loop (BUCK_SW, BUCK_BOOT, +5V, +5V_MCU)...", flush=True)
    # BUCK_SW: U_BUCK:8 (2635, 3754.5) -> L_BUCK:1 (2409.9, 3625)
    add_track("BUCK_SW", 1, 35, [(2635, 3754.5), (2539.4, 3754.5), (2409.9, 3625)])
    add_track("BUCK_SW", 1, 15, [(2524, 3639.4), (2524, 3739.1)])
    # BUCK_BOOT: U_BUCK:1 (2635, 3525.5) -> C_BOOT:1 (2524, 3560.6)
    add_track("BUCK_BOOT", 1, 15, [(2635, 3525.5), (2559.1, 3525.5), (2524, 3560.6)])
    # +5V Buck output: L_BUCK:2 -> C_BUCK_OUT1/2/3:1 (avoiding C_BUCK_OUT2_2 GND pad!)
    add_track("+5V", 1, 35, [(2150.1, 3625), (2085, 3625), (2067.7, 3642.3), (1935, 3642.3)])
    add_track("+5V", 1, 35, [(2150.1, 3625), (2105, 3625), (2105, 3440.6), (2035, 3440.6), (2011.7, 3417.3), (1935, 3417.3)])
    add_track("+5V", 1, 15, [(2030.6, 3860), (2030.6, 3744.5), (2150.1, 3625)])
    add_track("+5V", 1, 30, [(2030.6, 3860), (1821.6, 3860), (1815, 3866.6)])
    # +5V_MCU: D_OR:1 (1815, 3693.4) -> C_5V_MCU:1 (1815, 3505.6) & H_B1:1 -> H_B2:1
    add_track("+5V_MCU", 1, 30, [(1815, 3693.4), (1755, 3693.4), (1755, 3505.6), (1815, 3505.6)])
    add_track("+5V_MCU", 1, 30, [(1755, 3693.4), (1653.4, 3791.3), (1553.4, 3791.3)])

    print("5. Locking all critical power copper...", flush=True)
    run_cli(["pcb", "track-lock", "--all"])
    run_cli(["pcb", "save"])
    run_cli(["doc", "reload"])

    _, drc_out, _ = run_cli(["pcb", "drc"], check=False)
    drc = json.loads(drc_out)["result"]
    print(f"DRC passed={drc['passed']}, violation groups={len(drc['violations'])}")
    for grp in drc["violations"]:
        for sub in grp.get("list", []):
            if sub.get("list"):
                print(" ", sub["list"][0].get("errorType"), "count=", sub.get("count"),
                      "sample=", sub["list"][0].get("explanation", {}).get("str"))


if __name__ == "__main__":
    main()
