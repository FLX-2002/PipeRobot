import json
import subprocess
import sys

EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
PCB = "86cbf146df172191"


def get_win():
    if len(sys.argv) > 1:
        return sys.argv[1]
    r = subprocess.run([EXE, "health"], capture_output=True, text=True, encoding="utf-8", errors="replace")
    return json.loads(r.stdout)["found"]["raw"]["windows"][0]["windowId"]


WIN = get_win()


def run_cli(args, check=True):
    cmd = [EXE] + args + ["--window", WIN, "--doc", PCB]
    res = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace")
    if check and res.returncode != 0:
        raise RuntimeError(f"CLI failed (rc={res.returncode}): {' '.join(cmd)}\nSTDOUT:{res.stdout}\nSTDERR:{res.stderr}")
    return res.returncode, res.stdout, res.stderr


def clear_all_copper():
    run_cli(["pcb", "track-lock", "--all", "--unlock"], check=False)
    for _ in range(3):
        _, tout, _ = run_cli(["pcb", "track-list"])
        lines = json.loads(tout).get("result", {}).get("lines", [])
        if not lines:
            break
        for i in range(0, len(lines), 200):
            ids = ",".join(t["primitiveId"] for t in lines[i:i + 200])
            run_cli(["pcb", "track-delete", "--ids", ids], check=False)
    _, vout, _ = run_cli(["pcb", "via-list"])
    vias = json.loads(vout).get("result", {}).get("vias", [])
    if vias:
        for i in range(0, len(vias), 200):
            vids = ",".join(v["primitiveId"] for v in vias[i:i + 200])
            run_cli(["pcb", "via-delete", "--ids", vids], check=False)
    _, pout, _ = run_cli(["pcb", "pour-list"])
    pours = json.loads(pout).get("result", {}).get("pours", [])
    if pours:
        pids = ",".join(p["primitiveId"] for p in pours)
        run_cli(["pcb", "pour-delete", "--ids", pids], check=False)


def add_track(net, layer, width, pts):
    for (x1, y1), (x2, y2) in zip(pts[:-1], pts[1:]):
        run_cli([
            "pcb", "track",
            "--net", net,
            "--layer", str(layer),
            "--width", str(width),
            "--x1", str(round(x1, 2)), "--y1", str(round(y1, 2)),
            "--x2", str(round(x2, 2)), "--y2", str(round(y2, 2)),
        ])


def add_via(net, x, y, hole=12, dia=24):
    run_cli(["pcb", "via", "--net", net, "--x", str(round(x, 2)), "--y", str(round(y, 2)), "--hole", str(hole), "--diameter", str(dia)])


def main():
    print("0. Ensuring clean copper state & locked parts...", flush=True)
    run_cli(["doc", "switch", PCB])
    run_cli(["pcb", "lock", "--all"])
    clear_all_copper()

    print("1. Placing 4x GND thermal vias (12/24 mil) inside U_BUCK EPAD (1140, 3360)...", flush=True)
    for vx in (1115.0, 1165.0):
        for vy in (3340.0, 3380.0):
            add_via("GND", vx, vy, hole=12, dia=24)

    print("2. Routing VM_RAW (80 mil Bottom, TH->TH, 45-deg corners)...", flush=True)
    add_track("VM_RAW", 2, 80, [
        (3468.2, 1638.4),
        (3249.8, 1420.0),
        (2803.9, 1420.0),
        (2803.9, 1310.0),
    ])

    print("3. Routing VM_24V power spine (80 mil trunk + 60 mil taps + 40 mil TVS)...", flush=True)
    # F1:2 (3166.1, 1310) -> D_TVS (2987.1, 1650) on Top (layer 1)
    add_track("VM_24V", 1, 40, [
        (3166.1, 1310.0),
        (3166.1, 1471.0),
        (2987.1, 1650.0),
    ])
    # F1:2 -> horizontal 80 mil trunk at Y=530 feeding C_DRV_A..D & J_PWR_A..D
    add_track("VM_24V", 1, 80, [
        (3166.1, 1310.0),
        (3208.4, 1267.7),
        (3208.4, 805.0),
        (3208.4, 530.0),
    ])
    add_track("VM_24V", 1, 80, [(1931.6, 530.0), (3748.4, 530.0)])
    # 60 mil taps UP to C_DRV_A/B/D (C already hits 3208.4)
    for cx in (2128.4, 2668.4, 3748.4):
        add_track("VM_24V", 1, 60, [(cx, 530.0), (cx, 805.0)])
    # 60 mil taps DOWN to J_PWR_A/B/C/D
    for jx in (1931.6, 2471.6, 3011.6, 3551.6):
        add_track("VM_24V", 1, 60, [(jx, 530.0), (jx, 220.0)])

    print("4. Routing Buck local input/output/hot-loop...", flush=True)
    # VM_24V Buck local cluster (Top, staying below Y=3055 to keep out of SMD cap/res bodies)
    add_track("VM_24V", 1, 25, [
        (1375.0, 3197.3),
        (1375.0, 3055.0),
        (1107.3, 3055.0),
        (910.6, 3055.0),
    ])
    add_track("VM_24V", 1, 15, [(910.6, 3055.0), (680.6, 3055.0), (680.6, 3120.0)])
    add_track("VM_24V", 1, 20, [(910.6, 3055.0), (910.6, 3120.0)])
    add_track("VM_24V", 1, 25, [(1107.3, 3055.0), (1107.3, 3120.0)])
    add_track("VM_24V", 1, 15, [(1107.3, 3120.0), (1115.0, 3127.7), (1115.0, 3245.5)])

    # BUCK_SW (Top 15 mil fanout -> 35 mil to L_BUCK starting at X=1000 clear of C_BOOT:BOOT, + 15 mil arc at Y=3642)
    add_track("BUCK_SW", 1, 15, [(1065.0, 3474.5), (1065.0, 3515.0), (1000.0, 3515.0)])
    add_track("BUCK_SW", 1, 35, [(1000.0, 3515.0), (984.9, 3515.0), (909.9, 3440.0)])
    add_track("BUCK_SW", 1, 15, [(1000.0, 3515.0), (1000.0, 3642.0), (1225.0, 3642.0), (1225.0, 3615.6), (1179.4, 3570.0)])

    # BUCK_BOOT via Bottom (12/24 mil vias cleanly outside U_BUCK & C_BOOT)
    add_via("BUCK_BOOT", 1065.0, 3185.0, hole=12, dia=24)
    add_via("BUCK_BOOT", 1100.6, 3612.0, hole=12, dia=24)
    add_track("BUCK_BOOT", 1, 12, [(1065.0, 3245.5), (1065.0, 3185.0)])
    add_track("BUCK_BOOT", 1, 12, [(1100.6, 3612.0), (1100.6, 3570.0)])
    add_track("BUCK_BOOT", 2, 15, [(1065.0, 3185.0), (1065.0, 3576.4), (1100.6, 3612.0)])

    # +5V (L_BUCK -> Y=3605 clear above L_BUCK_1 and below R_FB2 -> C_BUCK_OUT3/2/1 -> D_OR + 12 mil sense)
    add_track("+5V", 1, 35, [
        (650.1, 3440.0),
        (650.1, 3605.0),
        (935.0, 3605.0),
        (935.0, 3720.6),
        (958.3, 3697.3),
        (1055.0, 3697.3),
        (1185.0, 3697.3),
        (1300.0, 3697.3),
        (1300.0, 3771.6),
        (1375.0, 3846.6),
    ])
    add_track("+5V", 1, 12, [(730.6, 3810.0), (665.0, 3744.4), (665.0, 3605.0)])

    # +5V_MCU (D_OR -> outside C_5V_MCU at X=1465 -> C_5V_MCU & H_B2 -> H_B1 along Y=3791.3)
    add_track("+5V_MCU", 1, 30, [(1375.0, 3673.4), (1465.0, 3673.4), (1465.0, 3470.6), (1375.0, 3470.6)])
    add_track("+5V_MCU", 1, 30, [
        (1465.0, 3673.4),
        (1465.0, 3791.3),
        (1553.4, 3791.3),
        (1653.4, 3791.3),
    ])

    print("5. Locking critical power tracks, saving, and verifying...", flush=True)
    run_cli(["pcb", "track-lock", "--all"])
    run_cli(["pcb", "save"])
    crit_out = r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work\pcb_v4_crit.json"
    run_cli(["pcb", "dump", "--include-copper", "--out", crit_out])
    _, drc_out, _ = run_cli(["pcb", "drc"], check=False)
    drc = json.loads(drc_out)["result"]
    non_open = [g["name"] for g in drc.get("violations", []) if g.get("name") != "Connection Error"]
    print(f"Critical power DRC: passed={drc['passed']}, groups={[g['name'] for g in drc.get('violations', [])]}, non_open={non_open}")
    if non_open:
        print(json.dumps(drc["violations"], ensure_ascii=False)[:1500])
        sys.exit(2)


if __name__ == "__main__":
    main()
