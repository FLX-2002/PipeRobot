import json
import math
import subprocess
import sys

EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
WIN = sys.argv[1] if len(sys.argv) > 1 else "53e75190-e191-4717-b859-82337323da29"
DOC = "86cbf146df172191"


def run_cli(args, check=True):
    cmd = [EXE] + args + ["--window", WIN, "--doc", DOC]
    res = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace")
    if check and res.returncode != 0:
        raise RuntimeError(f"CLI failed (rc={res.returncode}): {' '.join(cmd)}\nSTDOUT:{res.stdout}\nSTDERR:{res.stderr}")
    return res.returncode, res.stdout, res.stderr


def rounded_rect_points(w, h, r, segs=12):
    pts = []
    corners = [
        (r, r, math.pi, 1.5 * math.pi),
        (w - r, r, 1.5 * math.pi, 2.0 * math.pi),
        (w - r, h - r, 0.0, 0.5 * math.pi),
        (r, h - r, 0.5 * math.pi, math.pi),
    ]
    for cx, cy, a0, a1 in corners:
        for i in range(segs + 1):
            a = a0 + (a1 - a0) * (i / segs)
            pts.append([round(cx + r * math.cos(a), 3), round(cy + r * math.sin(a), 3)])
    return pts


def main():
    print("1. Unlocking all components & tracks...", flush=True)
    run_cli(["pcb", "lock", "--all", "--unlock"], check=False)
    run_cli(["pcb", "track-lock", "--all", "--unlock"], check=False)

    print("2. Deleting old pours...", flush=True)
    _, out, _ = run_cli(["pcb", "pour-list"])
    pours = json.loads(out).get("result", {}).get("pours", [])
    if pours:
        ids = ",".join(p["primitiveId"] for p in pours)
        run_cli(["pcb", "pour-delete", "--ids", ids])
        print(f"  deleted pours: {ids}", flush=True)

    print("3. Ripping up all old routing...", flush=True)
    run_cli(["pcb", "rip-up"])

    print("4. Deleting old free silkscreen strings...", flush=True)
    _, out, _ = run_cli(["pcb", "silk-list"])
    texts = json.loads(out).get("result", {}).get("texts", [])
    free_ids = [t["primitiveId"] for t in texts if t.get("kind") == "string"]
    print(f"  found {len(free_ids)} free silk strings", flush=True)
    for fid in free_ids:
        run_cli(["pcb", "silk-delete", "--id", fid], check=False)

    print("5. Setting 3930x3930 mil (99.82x99.82 mm) rounded outline...", flush=True)
    pts = rounded_rect_points(3930, 3930, 80, segs=10)
    run_cli(["pcb", "outline-set", "--points", json.dumps(pts)])

    run_cli(["pcb", "save"])
    _, out, _ = run_cli(["pcb", "track-list"])
    t_cnt = json.loads(out)["result"]["count"]
    _, out, _ = run_cli(["pcb", "via-list"])
    v_cnt = json.loads(out)["result"]["count"]
    _, out, _ = run_cli(["pcb", "pour-list"])
    p_cnt = json.loads(out)["result"]["count"]
    print(f"Remaining after cleanup: tracks={t_cnt}, vias={v_cnt}, pours={p_cnt}", flush=True)


if __name__ == "__main__":
    main()
