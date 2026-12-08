import json
import subprocess
import sys

WORK = r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work"
EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
PROJ = "55b4d46b5afa4e7f81e35e14e34f89f7"
DOC = "86cbf146df172191"

BUCK_REFS = {
    "U_BUCK", "L_BUCK", "D_OR", "R_FB1", "R_FB2", "R_EN", "R_RT", "R_COMP",
    "C_BUCK_IN1", "C_BUCK_IN2", "C_BUCK_IN3", "C_BUCK_OUT1", "C_BUCK_OUT2", "C_BUCK_OUT3",
    "C_BOOT", "C_COMP", "C_HF",
}
DEAD_NETS = {"BUCK_SW", "BUCK_BOOT", "BUCK_EN", "BUCK_RT", "BUCK_FB", "BUCK_COMP", "BUCK_COMP_RC"}
BUCK_THERMAL_COORDS = {(1115, 3340), (1115, 3380), (1165, 3340), (1165, 3380)}


def cli(args, check=True):
    r = subprocess.run([EXE] + args + ["--project", PROJ, "--doc", DOC], capture_output=True, text=True, encoding="utf-8")
    if check and r.returncode != 0:
        raise RuntimeError(f"CLI FAIL {args}: {r.stdout}\n{r.stderr}")
    return r.stdout


def main():
    subprocess.run([EXE, "doc", "open", DOC, "--project", PROJ], check=True)
    orig = json.load(open(rf"{WORK}\pcb_v4_routed.json", encoding="utf-8"))
    before_coords = {
        c["designator"]: (round(c["x"], 2), round(c["y"], 2), round(float(c.get("rotation") or 0) % 360, 1))
        for c in orig["components"] if c["designator"] not in BUCK_REFS
    }

    # 1. Unlock and delete any remaining Buck components
    cli(["pcb", "dump", "--include-copper", "--out", rf"{WORK}\pcb_v5_mid.json"])
    d = json.load(open(rf"{WORK}\pcb_v5_mid.json", encoding="utf-8"))
    buck_cids = [c["primitiveId"] for c in d["components"] if c["designator"] in BUCK_REFS]
    if buck_cids:
        print(f"1. Unlocking & deleting {len(buck_cids)} Buck components...", flush=True)
        cli(["pcb", "lock", "--ids", ",".join(buck_cids), "--unlock"], check=False)
        cli(["pcb", "delete", "--ids", ",".join(buck_cids)])
        cli(["pcb", "dump", "--include-copper", "--out", rf"{WORK}\pcb_v5_mid.json"])
        d = json.load(open(rf"{WORK}\pcb_v5_mid.json", encoding="utf-8"))
    else:
        print("1. Buck components already deleted.", flush=True)

    # 2. Collect copper to delete from fresh dump
    del_tracks = set()
    del_vias = set()
    for ln in d["copper"]["lines"]:
        net = ln.get("net") or ""
        if net in DEAD_NETS:
            del_tracks.add(ln["primitiveId"])
        elif net == "VM_24V" and ln["startY"] >= 2960 and ln["endY"] >= 2960 and ln["startX"] < 1600 and ln["endX"] < 1600:
            del_tracks.add(ln["primitiveId"])
        elif net == "+5V_MCU":
            del_tracks.add(ln["primitiveId"])
        elif net == "+5V" and max(ln["startX"], ln["endX"]) <= 1355 and min(ln["startY"], ln["endY"]) >= 3400:
            del_tracks.add(ln["primitiveId"])

    for v in d["copper"]["vias"]:
        net = v.get("net") or ""
        if net in DEAD_NETS or net == "+5V_MCU":
            del_vias.add(v["primitiveId"])
        elif net == "GND" and (round(v["x"]), round(v["y"])) in BUCK_THERMAL_COORDS:
            del_vias.add(v["primitiveId"])

    print(f"2. Unlocking & deleting {len(del_tracks)} tracks and {len(del_vias)} vias...", flush=True)
    tlist = sorted(del_tracks)
    for i in range(0, len(tlist), 100):
        chunk = ",".join(tlist[i:i + 100])
        cli(["pcb", "track-lock", "--ids", chunk, "--unlock"], check=False)
        cli(["pcb", "track-delete", "--ids", chunk], check=False)
    vlist = sorted(del_vias)
    if vlist:
        cli(["pcb", "track-lock", "--ids", ",".join(vlist), "--unlock"], check=False)
        cli(["pcb", "via-delete", "--ids", ",".join(vlist)], check=False)

    # 3. Sync schematic net changes (+5V_MCU -> +5V on H_B1.1, H_B2.1, C_5V_MCU.1)
    print("3. Running pcb import-changes --no-sync-designators...", flush=True)
    print(cli(["pcb", "import-changes", "--no-sync-designators"], check=False)[:400])

    # 4. Place J_5V_IN if not already present
    has_j5 = any(c["designator"] == "J_5V_IN" for c in d["components"])
    if not has_j5:
        print("4. Adding J_5V_IN (KF301-5.0-2P) @ (900, 3710) rot=180...", flush=True)
        add_res = cli([
            "pcb", "add-component",
            "--library", "0819f05c4eef4c71ace90d822a990e87",
            "--uuid", "41ddecaaf01b4c1aa92ec4bfe22149b7",
            "--x", "900", "--y", "3710", "--rotation", "180",
            "--designator", "J_5V_IN", "--unique-id", "gge170",
            "--nets", '{"1":"+5V","2":"GND"}',
        ])
        print("add-component:", add_res[:400])
        j_pid = json.loads(add_res)["result"]["primitiveId"]
        cli(["pcb", "lock", "--ids", j_pid])

    # 5. Dump and verify non-Buck components stayed fixed and +5V pads updated
    cli(["pcb", "dump", "--include-copper", "--out", rf"{WORK}\pcb_v5_pre5v.json"])
    d2 = json.load(open(rf"{WORK}\pcb_v5_pre5v.json", encoding="utf-8"))
    print(f"Component count: {len(d2['components'])} (expected 76)")
    moved = []
    for c in d2["components"]:
        ref = c["designator"]
        if ref in before_coords:
            cur = (round(c["x"], 2), round(c["y"], 2), round(float(c.get("rotation") or 0) % 360, 1))
            if cur != before_coords[ref]:
                moved.append((ref, before_coords[ref], cur))
    print("Moved existing components:", moved)
    for c in d2["components"]:
        if c["designator"] in ("J_5V_IN", "C_5V_MCU", "H_B1", "H_B2"):
            print(" ", c["designator"], "bbox:", c.get("bbox"), "pads:", [(p.get("padNumber"), p.get("net"), p["x"], p["y"]) for p in c["pads"][:3]])


if __name__ == "__main__":
    main()
