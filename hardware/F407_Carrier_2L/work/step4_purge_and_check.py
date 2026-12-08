import json
import subprocess
import sys

EXE = r"C:\Users\zy\.local\bin\easyeda.exe"
WIN = sys.argv[1]
PCB = "86cbf146df172191"
P1 = "3fbf7a910a2428c3"
P2 = "702a2bba3ea21740"
WORK = r"d:\Robot Cortorl\hardware\F407_Carrier_2L\work"


def run_cli(args, doc=None, check=True):
    cmd = [EXE] + args + ["--window", WIN]
    if doc:
        cmd += ["--doc", doc]
    res = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace")
    if check and res.returncode != 0:
        raise RuntimeError(f"CLI failed (rc={res.returncode}): {' '.join(cmd)}\nSTDOUT:{res.stdout}\nSTDERR:{res.stderr}")
    return res.returncode, res.stdout, res.stderr


def main():
    # 1. Unlock & delete leftover tracks
    _, out, _ = run_cli(["pcb", "track-list"], doc=PCB)
    lines = json.loads(out).get("result", {}).get("lines", [])
    if lines:
        ids = ",".join(t["primitiveId"] for t in lines)
        print("Unlocking tracks:", ids, flush=True)
        run_cli(["pcb", "track-lock", "--ids", ids, "--unlock"], doc=PCB)
        print("Deleting tracks:", ids, flush=True)
        run_cli(["pcb", "track-delete", "--ids", ids], doc=PCB)
    run_cli(["pcb", "save"], doc=PCB)
    run_cli(["doc", "reload"], doc=PCB)

    _, tout, _ = run_cli(["pcb", "track-list"], doc=PCB)
    _, vout, _ = run_cli(["pcb", "via-list"], doc=PCB)
    _, pout, _ = run_cli(["pcb", "pour-list"], doc=PCB)
    print(
        f"Clean counts: tracks={json.loads(tout)['result']['count']}, "
        f"vias={json.loads(vout)['result']['count']}, "
        f"pours={json.loads(pout)['result']['count']}",
        flush=True,
    )

    # 2. Dump fresh PCB state
    dump_path = rf"{WORK}\pcb_sync_clean.json"
    run_cli(["pcb", "dump", "--out", dump_path], doc=PCB)
    pcb = json.load(open(dump_path, encoding="utf-8"))
    comps = pcb.get("components", [])
    print(f"PCB components: {len(comps)}", flush=True)

    # 3. Collect live schematic pin -> net from sch read (P1 & P2)
    sch_nets = {}
    for name, doc in [("P1", P1), ("P2", P2)]:
        _, sout, _ = run_cli(["sch", "read"], doc=doc)
        sdata = json.loads(sout).get("result", {})
        for comp in sdata.get("components", []):
            ref = comp.get("designator")
            if not ref or comp.get("componentType") != "part":
                continue
            for pin in comp.get("pins", []):
                net = pin.get("net")
                num = str(pin.get("number"))
                if net:
                    sch_nets[f"{ref}:{num}"] = net

    pcb_nets = {}
    for c in comps:
        ref = c.get("designator", "")
        for p in c.get("pads", []):
            num = str(p.get("padNumber", ""))
            net = p.get("net", "")
            if net:
                pcb_nets[f"{ref}:{num}"] = net
        if ref in ("D_TVS", "D_OR", "C_DRV_A", "C_DRV_D", "J_UART", "J_CAN"):
            print(f"  PCB {ref}:", [(p.get("padNumber"), p.get("net"), p.get("shape")) for p in c.get("pads", [])])

    mismatches = [(k, v, pcb_nets.get(k)) for k, v in sorted(sch_nets.items()) if pcb_nets.get(k) != v]
    extra = [(k, v) for k, v in sorted(pcb_nets.items()) if k not in sch_nets]
    print(f"SYNC CHECK: SCH={len(sch_nets)}, PCB={len(pcb_nets)}, mismatches={len(mismatches)}, extra={len(extra)}")
    for m in mismatches[:30]:
        print("  MISMATCH:", m)
    for e in extra[:30]:
        print("  EXTRA:", e)


if __name__ == "__main__":
    main()
