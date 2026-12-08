import json
import os
import subprocess
import sys

EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
WIN = sys.argv[1] if len(sys.argv) > 1 else "53e75190-e191-4717-b859-82337323da29"
DOC = "86cbf146df172191"
WORK = r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work"


def run_cli(args):
    res = subprocess.run([EXE] + args + ["--window", WIN, "--doc", DOC], capture_output=True, text=True, encoding="utf-8", errors="replace")
    if res.returncode != 0:
        raise RuntimeError(res.stderr + res.stdout)
    return json.loads(res.stdout)["result"]


def main():
    tracks = run_cli(["pcb", "track-list"])["lines"]
    print("tracks:", len(tracks), tracks)

    plist = run_cli(["pcb", "list", "--include-bbox", "--include-pads"])
    with open(os.path.join(WORK, "pcb_list_raw.json"), "w", encoding="utf-8") as f:
        json.dump(plist, f, ensure_ascii=False, indent=2)

    comps = plist["components"]
    print("total comps:", len(comps))
    want = (
        "H_A1", "H_A2", "H_B1", "H_B2",
        "J_PWR_IN", "F1", "U_BUCK", "L_BUCK", "D_OR",
        "U_CAN", "JP_CAN", "J_CAN", "J_UART",
        "J_DRV_A", "J_PWR_A", "C_DRV_A",
        "J_HALL_A", "J_ENC_D", "U_ENC",
        "C_BUCK_IN1", "C_BUCK_OUT1", "R_VS1",
    )
    for c in comps:
        d = c["designator"]
        if d in want:
            bb = c["bbox"]
            w = round(bb["maxX"] - bb["minX"], 1)
            h = round(bb["maxY"] - bb["minY"], 1)
            p1 = c["pads"][0] if c.get("pads") else {}
            p2 = c["pads"][-1] if c.get("pads") else {}
            print(
                f"{d:12s} rot={str(c['rotation']):5s} anchor=({c['x']:.1f},{c['y']:.1f}) "
                f"sz={w}x{h} bb=({bb['minX']:.1f},{bb['minY']:.1f}..{bb['maxX']:.1f},{bb['maxY']:.1f}) "
                f"p1=({p1.get('padNumber')},{p1.get('x',0):.1f},{p1.get('y',0):.1f}) "
                f"pN=({p2.get('padNumber')},{p2.get('x',0):.1f},{p2.get('y',0):.1f})"
            )


if __name__ == "__main__":
    main()
