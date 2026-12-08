import json
import os
import subprocess
import sys

EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
WIN = sys.argv[1] if len(sys.argv) > 1 else "2a16fe31-00e9-4894-8974-cd465f302c40"
P1 = "3fbf7a910a2428c3"
P2 = "702a2bba3ea21740"
WORK_DIR = r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work"
PARTS = json.load(open(os.path.join(WORK_DIR, "parts_verified.json"), encoding="utf-8"))
LIB = PARTS["libraryUuid"]
DEV = PARTS["parts"]


def run_cli(args):
    cmd = [EXE] + args
    res = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace")
    if res.returncode != 0:
        raise RuntimeError(f"CLI failed (rc={res.returncode}): {' '.join(cmd)}\nSTDOUT:{res.stdout}\nSTDERR:{res.stderr}")
    return res.stdout


def place(doc, ref, part_key, x, y, rot=0):
    p = DEV[part_key]
    args = [
        "sch",
        "place",
        "--window",
        WIN,
        "--doc",
        doc,
        "--lib",
        LIB,
        "--uuid",
        p["deviceUuid"],
        "--x",
        str(x),
        "--y",
        str(y),
        "--designator",
        ref,
    ]
    if rot:
        args += ["--rotation", str(rot)]
    run_cli(args)
    print(f"  placed {ref} ({part_key}) @ ({x},{y}) rot={rot}", flush=True)


def clear_page(doc):
    print(f"Clearing page {doc}...", flush=True)
    run_cli(["sch", "clear", "--window", WIN, "--doc", doc])


def dump_page(doc, out_name):
    out = run_cli(["sch", "read", "--window", WIN, "--doc", doc])
    path = os.path.join(WORK_DIR, out_name)
    with open(path, "w", encoding="utf-8") as f:
        f.write(out)
    data = json.loads(out)
    comps = data.get("result", {}).get("components", [])
    print(f"Dumped {out_name}: {len(comps)} components", flush=True)
    return comps


def main():
    p2_only = "--p2-only" in sys.argv
    p1_only = "--p1-only" in sys.argv
    if not p2_only:
        clear_page(P1)
        print("Placing Page 1 (P1_MCU_Power_Comms)...", flush=True)
        # Core board 4x29P headers at y=650 (occupies y~500..800)
        place(P1, "H_A1", "hdr.1x29p_f", 160, 650)
        place(P1, "H_A2", "hdr.1x29p_f", 430, 650)
        place(P1, "H_B1", "hdr.1x29p_f", 700, 650)
        place(P1, "H_B2", "hdr.1x29p_f", 970, 650)

        # Col 1 (x=105): Power Input & Buck Config/In Caps
        place(P1, "J_PWR_IN", "conn.xt30pw", 105, 435)
        place(P1, "F1", "fuse.5x20", 105, 355)
        place(P1, "R_EN", "res.100k_0805", 105, 280)
        place(P1, "R_RT", "res.200k_0805", 105, 210)
        place(P1, "C_BUCK_IN1", "cap.10uf_50v_1206", 65, 100, rot=90)
        place(P1, "C_BUCK_IN2", "cap.10uf_50v_1206", 130, 100, rot=90)
        place(P1, "C_BUCK_IN3", "cap.100nf_50v_0805", 195, 100, rot=90)

        # Col 2 (x=295): Voltage Sense & Buck IC
        place(P1, "R_VS1", "res.100k_0805", 295, 435)
        place(P1, "R_VS2", "res.10k_0805", 295, 365)
        place(P1, "C_VS", "cap.100nf_50v_0805", 205, 325, rot=90)
        place(P1, "U_BUCK", "ic.sct2430", 305, 145)

        # Col 3 (x=485, above y=198 titleBlock): Boot & Comp
        place(P1, "C_BOOT", "cap.100nf_50v_0805", 485, 440)
        place(P1, "R_COMP", "res.20k_0805", 485, 390)
        place(P1, "C_COMP", "cap.4n7_50v_0805", 460, 285, rot=90)
        place(P1, "C_HF", "cap.100pf_50v_0805", 515, 285, rot=90)

        # Col 4 (x=645, above titleBlock): Inductor, FB, Out Caps
        place(P1, "L_BUCK", "ind.10uh_8040", 645, 440)
        place(P1, "R_FB1", "res.52k3_0805", 645, 395)
        place(P1, "R_FB2", "res.10k_0805", 645, 345)
        place(P1, "C_BUCK_OUT1", "cap.22uf_25v_1206", 575, 275, rot=90)
        place(P1, "C_BUCK_OUT2", "cap.22uf_25v_1206", 625, 275, rot=90)
        place(P1, "C_BUCK_OUT3", "cap.100nf_50v_0805", 675, 285, rot=90)

        # Top row right (y=435): C_CAN, D_OR, C_5V_MCU, J_UART
        place(P1, "C_CAN", "cap.100nf_50v_0805", 755, 435, rot=90)
        place(P1, "D_OR", "diode.ss34", 825, 435)
        place(P1, "C_5V_MCU", "cap.100nf_50v_0805", 900, 435, rot=90)
        place(P1, "J_UART", "conn.ph_4p", 980, 425)

        # CAN1 block (x=805..990, y=250..350)
        place(P1, "U_CAN", "ic.sn65hvd230", 805, 305)
        place(P1, "R_CAN_TERM", "res.120r_0805", 900, 345)
        place(P1, "JP_CAN", "hdr.1x2p", 900, 255)
        place(P1, "J_CAN", "conn.ph_4p", 990, 295)

        run_cli(["sch", "save", "--window", WIN, "--doc", P1])
        dump_page(P1, "p1_placed.json")

        if p1_only:
            print("Done P1 only!", flush=True)
            return

    if "--skip-clear-p2" not in sys.argv:
        clear_page(P2)
    print("Placing Page 2 (P2_Motors_Sensors)...", flush=True)
    cols = {"A": 145, "B": 395, "C": 645, "D": 895}
    for ch, cx in cols.items():
        y_shift = 25 if ch == "D" else 0
        place(P2, f"J_PWR_{ch}", "term.kf301_2p", cx - 55, 730)
        place(P2, f"C_DRV_{ch}", "cap.470uf_35v_th", cx - 55, 650)
        place(P2, f"J_DRV_{ch}", "hdr.2x5p_f", cx + 40, 700)
        for i, y in enumerate((585 + y_shift, 525 + y_shift, 465 + y_shift), start=1):
            place(P2, f"R_CS{i}_{ch}", "res.330r_0805", cx - 45, y)
            place(P2, f"C_CS{i}_{ch}", "cap.22pf_0805", cx + 55, y - 30)

    hall_x = {"A": (155, 240), "B": (395, 480), "C": (625, 705)}
    for ch, (jx, rx) in hall_x.items():
        place(P2, f"J_HALL_{ch}", "conn.ph_5p_ra", jx, 305)
        place(P2, f"R_PU1_{ch}", "res.4k7_0805", rx, 360)
        place(P2, f"R_PU2_{ch}", "res.4k7_0805", rx, 305)
        place(P2, f"R_PU3_{ch}", "res.4k7_0805", rx, 250)

    # Channel D Encoder
    place(P2, "R_ENC_A", "res.120r_0805", 815, 325, rot=90)
    place(P2, "R_ENC_B", "res.120r_0805", 855, 325, rot=90)
    place(P2, "R_ENC_I", "res.120r_0805", 895, 325, rot=90)
    place(P2, "J_ENC_D", "hdr.box_2x5p", 1015, 390)
    place(P2, "C_ENC", "cap.100nf_50v_0805", 1105, 390, rot=90)
    place(P2, "U_ENC", "ic.am26lv32", 1020, 265)

    run_cli(["sch", "save", "--window", WIN, "--doc", P2])
    dump_page(P2, "p2_placed.json")
    print("Done placing both pages!", flush=True)


if __name__ == "__main__":
    main()
